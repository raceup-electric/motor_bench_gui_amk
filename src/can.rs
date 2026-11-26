use std::io;
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use crossbeam_channel::{Receiver, Sender};
use serde::Serialize;
use socketcan::{CanFrame, CanSocket, EmbeddedFrame, Frame, Socket};

use crate::bindings;
use crate::config;

const LOOP_PERIOD: Duration = Duration::from_millis(10);
const UI_PERIOD: Duration = Duration::from_millis(50);
const FRAME_TIMEOUT: Duration = Duration::from_millis(config::INVERTER_FRAME_TIMEOUT_MS);
const RECONNECT_INTERVAL: Duration = Duration::from_millis(config::CAN_RECONNECT_INTERVAL_MS);
const TORQUE_RAMP_UP_DURATION: Duration = Duration::from_millis(config::TORQUE_RAMP_UP_MS);
const TORQUE_RAMP_DOWN_DURATION: Duration = Duration::from_millis(config::TORQUE_RAMP_DOWN_MS);
const HIGH_TORQUE_ZERO_PAUSE_THRESHOLD: f32 = 15.0;

#[derive(Debug, Clone, Copy, Default, Serialize)]
pub struct ControlWord {
    pub inverter_on: bool,
    pub dc_on: bool,
    pub enable: bool,
    pub error_reset: bool,
}

#[derive(Debug, Clone, Copy, Default, Serialize)]
pub struct StatusWord {
    pub system_ready: bool,
    pub error: bool,
    pub warning: bool,
    pub hv_on_ack: bool,
    pub hv_on: bool,
    pub inverter_on_ack: bool,
    pub inverter_on: bool,
    pub derating: bool,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct FeedbackSnapshot {
    pub hv_requested: bool,
    pub rf_requested: bool,
    pub actual_velocity: i16,
    pub actual_torque: f32,
    pub id: i16,
    pub iq: i16,
    pub isd: i32,
    pub isq: i32,
    pub actual_power: i32,
    pub kt: f32,
    pub motor_temp: f32,
    pub inverter_temp: f32,
    pub igbt_temp: f32,
    pub voltage: u16,
    pub conv_peak_current: f32,
    pub nominal_torque: f32,
    pub error_code: u16,
    pub error_info1: u16,
    pub error_info2: u16,
    pub error_info3: u16,
    pub target_speed: i16,
    pub positive_torque: f32,
    pub status: StatusWord,
    pub control: ControlWord,
    pub status_text: &'static str,
    pub connected: bool,
    pub last_frame_age_ms: u128,
}

impl Default for FeedbackSnapshot {
    fn default() -> Self {
        Self {
            hv_requested: false,
            rf_requested: false,
            actual_velocity: 0,
            actual_torque: 0.0,
            id: 0,
            iq: 0,
            isd: 0,
            isq: 0,
            actual_power: 0,
            kt: 0.0,
            motor_temp: 0.0,
            inverter_temp: 0.0,
            igbt_temp: 0.0,
            voltage: 0,
            conv_peak_current: 0.0,
            nominal_torque: 0.0,
            error_code: 0,
            error_info1: 0,
            error_info2: 0,
            error_info3: 0,
            target_speed: 0,
            positive_torque: 0.0,
            status: StatusWord::default(),
            control: ControlWord::default(),
            status_text: "idle",
            connected: false,
            last_frame_age_ms: u128::MAX,
        }
    }
}

#[derive(Debug, Clone)]
pub enum WorkerCommand {
    SetHv(bool),
    SetRf(bool),
    SetControlBit(ControlBit, bool),
    ResetError,
    StopAll,
    CancelImpulse,
    SetTorque(f32),
    SetSpeed(i16),
    TriggerImpulse {
        torque: f32,
        speed: i16,
        duration: Duration,
    },
    TriggerSteppedImpulse {
        torque: f32,
        speed: i16,
        step_duration: Duration,
        steps: u32,
    },
}

#[derive(Debug, Clone, Copy)]
pub enum ControlBit {
    InverterOn,
    DcOn,
    Enable,
    ErrorReset,
}

#[derive(Debug, Clone)]
pub enum WorkerUpdate {
    Snapshot(FeedbackSnapshot),
    Error(String),
    ImpulseFinished,
}

#[derive(Debug, Clone, Copy)]
struct Demand {
    hv_requested: bool,
    rf_requested: bool,
    torque: f32,
    speed: i16,
}

impl Default for Demand {
    fn default() -> Self {
        Self {
            hv_requested: false,
            rf_requested: false,
            torque: 0.0,
            speed: 0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Impulse {
    torque: f32,
    speed: i16,
    until: Instant,
}

#[derive(Debug, Clone, Copy)]
struct SteppedImpulse {
    start_torque: f32,
    base_torque: f32,
    speed: i16,
    step_duration: Duration,
    steps: u32,
    started_at: Instant,
}

#[derive(Debug, Clone, Copy)]
struct TorqueRamp {
    start_torque: f32,
    end_torque: f32,
    started_at: Instant,
    duration: Duration,
    finish_action: RampFinishAction,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RampFinishAction {
    None,
    ShutdownDemand,
    NotifyImpulseFinished,
}

#[derive(Debug, Default)]
struct RuntimeFeedback {
    actual_velocity: i16,
    actual_torque: f32,
    id: i16,
    iq: i16,
    isd: i32,
    isq: i32,
    actual_power: i32,
    kt: f32,
    motor_temp: f32,
    inverter_temp: f32,
    igbt_temp: f32,
    voltage: u16,
    conv_peak_current: f32,
    nominal_torque: f32,
    error_code: u16,
    error_info1: u16,
    error_info2: u16,
    error_info3: u16,
    status: StatusWord,
    last_frame_at: Option<Instant>,
}

pub fn spawn_worker(
    can_interface: String,
    test_mode: bool,
    commands: Receiver<WorkerCommand>,
    updates: Sender<WorkerUpdate>,
) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        run_worker(can_interface, test_mode, commands, &updates);
    })
}

fn run_worker(
    can_interface: String,
    test_mode: bool,
    commands: Receiver<WorkerCommand>,
    updates: &Sender<WorkerUpdate>,
) {
    let mut socket = None;
    let mut feedback = RuntimeFeedback::default();
    let mut demand = Demand::default();
    let mut impulse = None;
    let mut stepped_impulse = None;
    let mut torque_ramp = None;
    let mut manual_control = ControlWord::default();
    let mut next_loop = Instant::now();
    let mut last_ui_push = Instant::now() - UI_PERIOD;
    let mut next_reconnect_at = Instant::now();
    let mut last_error = None;
    let mut error_reset_until = None;

    loop {
        while let Ok(command) = commands.try_recv() {
            match command {
                WorkerCommand::SetHv(enabled) => {
                    if test_mode {
                        demand.hv_requested = enabled;
                        manual_control.dc_on = enabled;
                    } else if enabled && !feedback.status.system_ready {
                        demand.hv_requested = false;
                        demand.rf_requested = false;
                        report_error_once(
                            updates,
                            &mut last_error,
                            "cannot enable HV before system ready".to_string(),
                        );
                    } else {
                        demand.hv_requested = enabled;
                    }
                    if !demand.hv_requested {
                        demand.rf_requested = false;
                        if test_mode {
                            manual_control.inverter_on = false;
                            manual_control.enable = false;
                        }
                    }
                }
                WorkerCommand::SetRf(enabled) => {
                    demand.rf_requested = enabled;
                    if test_mode {
                        manual_control.inverter_on = enabled;
                        manual_control.enable = enabled;
                    }
                }
                WorkerCommand::SetControlBit(bit, enabled) => {
                    if test_mode {
                        match bit {
                            ControlBit::InverterOn => manual_control.inverter_on = enabled,
                            ControlBit::DcOn => manual_control.dc_on = enabled,
                            ControlBit::Enable => manual_control.enable = enabled,
                            ControlBit::ErrorReset => manual_control.error_reset = enabled,
                        }
                    } else {
                        report_error_once(
                            updates,
                            &mut last_error,
                            "manual control bits require --test-mode".to_string(),
                        );
                    }
                }
                WorkerCommand::ResetError => {
                    error_reset_until = Some(Instant::now() + Duration::from_millis(180));
                }
                WorkerCommand::StopAll => {
                    let current_torque = commanded_torque(
                        Instant::now(),
                        demand,
                        impulse,
                        stepped_impulse,
                        torque_ramp,
                    );
                    demand.speed = 0;
                    demand.torque = 0.0;
                    impulse = None;
                    stepped_impulse = None;
                    error_reset_until = None;
                    if current_torque.abs() > f32::EPSILON {
                        torque_ramp = Some(TorqueRamp::new(
                            current_torque,
                            0.0,
                            TORQUE_RAMP_DOWN_DURATION,
                            RampFinishAction::ShutdownDemand,
                        ));
                    } else {
                        demand = Demand::default();
                        torque_ramp = None;
                    }
                    if test_mode {
                        manual_control = ControlWord::default();
                    }
                }
                WorkerCommand::CancelImpulse => {
                    let current_torque = commanded_torque(
                        Instant::now(),
                        demand,
                        impulse,
                        stepped_impulse,
                        torque_ramp,
                    );
                    demand.speed = 0;
                    demand.torque = 0.0;
                    impulse = None;
                    stepped_impulse = None;
                    torque_ramp = ramp_to_zero(current_torque, RampFinishAction::None);
                }
                WorkerCommand::SetTorque(torque) => {
                    if !test_mode && !feedback.status.inverter_on_ack {
                        report_error_once(
                            updates,
                            &mut last_error,
                            "cannot set torque before inverter on ack".to_string(),
                        );
                    } else {
                        torque_ramp = None;
                        demand.torque = clamp_command_torque(torque);
                    }
                }
                WorkerCommand::SetSpeed(speed) => {
                    if !test_mode && !feedback.status.inverter_on_ack {
                        report_error_once(
                            updates,
                            &mut last_error,
                            "cannot set target speed before inverter on ack".to_string(),
                        );
                    } else {
                        demand.speed = speed.max(0);
                    }
                }
                WorkerCommand::TriggerImpulse {
                    torque,
                    speed,
                    duration,
                } => {
                    if !feedback.status.system_ready {
                        report_error_once(
                            updates,
                            &mut last_error,
                            "cannot fire impulse before system ready".to_string(),
                        );
                    } else if !feedback.status.inverter_on_ack {
                        report_error_once(
                            updates,
                            &mut last_error,
                            "cannot fire impulse before inverter on ack".to_string(),
                        );
                    } else {
                        let target_torque = clamp_command_torque(torque);
                        demand.hv_requested = true;
                        demand.rf_requested = true;
                        stepped_impulse = None;
                        torque_ramp = Some(TorqueRamp::new(
                            commanded_torque(
                                Instant::now(),
                                demand,
                                impulse,
                                stepped_impulse,
                                torque_ramp,
                            ),
                            target_torque,
                            TORQUE_RAMP_UP_DURATION,
                            RampFinishAction::None,
                        ));
                        impulse = Some(Impulse {
                            torque: target_torque,
                            speed: speed.max(0),
                            until: Instant::now() + duration,
                        });
                    }
                }
                WorkerCommand::TriggerSteppedImpulse {
                    torque,
                    speed,
                    step_duration,
                    steps,
                } => {
                    if !feedback.status.system_ready {
                        report_error_once(
                            updates,
                            &mut last_error,
                            "cannot fire impulse before system ready".to_string(),
                        );
                    } else if !feedback.status.inverter_on_ack {
                        report_error_once(
                            updates,
                            &mut last_error,
                            "cannot fire impulse before inverter on ack".to_string(),
                        );
                    } else {
                        let base_torque = clamp_command_torque(torque);
                        demand.hv_requested = true;
                        demand.rf_requested = true;
                        impulse = None;
                        torque_ramp = None;
                        stepped_impulse = Some(SteppedImpulse::new(
                            commanded_torque(
                                Instant::now(),
                                demand,
                                impulse,
                                stepped_impulse,
                                torque_ramp,
                            ),
                            base_torque,
                            speed.max(0),
                            step_duration,
                            steps.max(1),
                        ));
                    }
                }
            }
        }

        if socket.is_none() && Instant::now() >= next_reconnect_at {
            match open_socket(&can_interface) {
                Ok(next_socket) => {
                    socket = Some(next_socket);
                    last_error = None;
                }
                Err(error) => {
                    report_error_once(
                        updates,
                        &mut last_error,
                        format!("open CAN interface {can_interface}: {error:#}"),
                    );
                    mark_feedback_disconnected(&mut feedback);
                    next_reconnect_at = Instant::now() + RECONNECT_INTERVAL;
                }
            }
        }

        if let Some(active) = impulse {
            if Instant::now() >= active.until {
                demand.speed = 0;
                demand.torque = 0.0;
                torque_ramp = ramp_to_zero(
                    commanded_torque(
                        Instant::now(),
                        demand,
                        impulse,
                        stepped_impulse,
                        torque_ramp,
                    ),
                    RampFinishAction::NotifyImpulseFinished,
                );
                impulse = None;
            }
        }

        if stepped_impulse.is_some_and(|active| active.finished(Instant::now())) {
            stepped_impulse = None;
            let _ = updates.send(WorkerUpdate::ImpulseFinished);
        }

        if torque_ramp.is_some_and(|ramp| ramp.finished(Instant::now())) {
            let finish_action =
                torque_ramp.map_or(RampFinishAction::None, |ramp| ramp.finish_action);
            torque_ramp = None;
            match finish_action {
                RampFinishAction::None => {}
                RampFinishAction::ShutdownDemand => {
                    demand = Demand::default();
                }
                RampFinishAction::NotifyImpulseFinished => {
                    let _ = updates.send(WorkerUpdate::ImpulseFinished);
                }
            }
        }

        if let Some(active_socket) = socket.as_ref() {
            if let Err(error) = read_feedback_frames(active_socket, &mut feedback) {
                report_error_once(
                    updates,
                    &mut last_error,
                    format!("read CAN frame: {error:#}"),
                );
                socket = None;
                mark_feedback_disconnected(&mut feedback);
                next_reconnect_at = Instant::now() + RECONNECT_INTERVAL;
            }
        }

        let connected = feedback
            .last_frame_at
            .is_some_and(|instant| instant.elapsed() <= FRAME_TIMEOUT);
        if !connected {
            mark_feedback_disconnected(&mut feedback);
        }

        let hv_ready = feedback.status.hv_on_ack || feedback.status.hv_on;
        let rf_allowed = demand.hv_requested && connected;
        let error_reset_active = error_reset_until.is_some_and(|until| Instant::now() < until);
        let control = if test_mode {
            let mut control = manual_control;
            control.error_reset |= error_reset_active;
            control
        } else {
            derive_control_word(demand, rf_allowed, error_reset_active)
        };
        let requested_speed = commanded_speed(Instant::now(), demand, impulse, stepped_impulse);
        let requested_torque = commanded_torque(
            Instant::now(),
            demand,
            impulse,
            stepped_impulse,
            torque_ramp,
        );
        let active_speed = if control.enable { requested_speed } else { 0 };
        let active_torque = if control.enable {
            requested_torque
        } else {
            0.0
        };

        if let Some(active_socket) = socket.as_ref() {
            if let Err(error) =
                send_motor_command(active_socket, control, active_speed, active_torque)
            {
                report_error_once(
                    updates,
                    &mut last_error,
                    format!("send inverter command: {error:#}"),
                );
                socket = None;
                mark_feedback_disconnected(&mut feedback);
                next_reconnect_at = Instant::now() + RECONNECT_INTERVAL;
            }
        }
        if last_ui_push.elapsed() >= UI_PERIOD {
            last_ui_push = Instant::now();

            let status_text = if !connected {
                "waiting for inverter"
            } else if feedback.status.error {
                "inverter error"
            } else if demand.rf_requested && !demand.hv_requested {
                "rf blocked: hv off"
            } else if demand.rf_requested && control.enable {
                "rf enabled"
            } else if demand.hv_requested && !hv_ready {
                "waiting for precharge"
            } else if demand.hv_requested && hv_ready {
                "dc high"
            } else if feedback.status.warning {
                "warning"
            } else {
                "idle"
            };

            let snapshot = FeedbackSnapshot {
                hv_requested: demand.hv_requested,
                rf_requested: demand.rf_requested,
                actual_velocity: feedback.actual_velocity,
                actual_torque: feedback.actual_torque,
                id: feedback.id,
                iq: feedback.iq,
                isd: feedback.isd,
                isq: feedback.isq,
                actual_power: feedback.actual_power,
                kt: feedback.kt,
                motor_temp: feedback.motor_temp,
                inverter_temp: feedback.inverter_temp,
                igbt_temp: feedback.igbt_temp,
                voltage: feedback.voltage,
                conv_peak_current: feedback.conv_peak_current,
                nominal_torque: feedback.nominal_torque,
                error_code: feedback.error_code,
                error_info1: feedback.error_info1,
                error_info2: feedback.error_info2,
                error_info3: feedback.error_info3,
                target_speed: active_speed,
                positive_torque: active_torque,
                status: feedback.status,
                control,
                status_text,
                connected,
                last_frame_age_ms: feedback
                    .last_frame_at
                    .map(|instant| instant.elapsed().as_millis())
                    .unwrap_or(u128::MAX),
            };

            if updates.send(WorkerUpdate::Snapshot(snapshot)).is_err() {
                break;
            }
        }

        next_loop += LOOP_PERIOD;
        let now = Instant::now();
        if next_loop > now {
            thread::sleep(next_loop - now);
        } else {
            next_loop = now;
        }
    }
}

fn derive_control_word(demand: Demand, rf_allowed: bool, error_reset_active: bool) -> ControlWord {
    let mut control = ControlWord::default();

    if demand.hv_requested {
        control.dc_on = true;
    }

    if demand.rf_requested && rf_allowed {
        control.inverter_on = true;
        control.enable = true;
    }

    control.error_reset = error_reset_active;

    control
}

impl TorqueRamp {
    fn new(
        start_torque: f32,
        end_torque: f32,
        duration: Duration,
        finish_action: RampFinishAction,
    ) -> Self {
        Self {
            start_torque: clamp_command_torque(start_torque),
            end_torque: clamp_command_torque(end_torque),
            started_at: Instant::now(),
            duration,
            finish_action,
        }
    }

    fn finished(&self, now: Instant) -> bool {
        now >= self.started_at + self.duration
    }

    fn torque_at(&self, now: Instant) -> f32 {
        if self.finished(now) {
            return self.end_torque;
        }

        let progress = now.duration_since(self.started_at).as_secs_f32()
            / self.duration.as_secs_f32().max(f32::EPSILON);
        self.start_torque + (self.end_torque - self.start_torque) * progress.clamp(0.0, 1.0)
    }
}

impl SteppedImpulse {
    fn new(
        start_torque: f32,
        base_torque: f32,
        speed: i16,
        step_duration: Duration,
        steps: u32,
    ) -> Self {
        let base_torque = clamp_command_torque(base_torque);
        Self {
            start_torque: clamp_command_torque(start_torque),
            base_torque,
            speed,
            step_duration,
            steps: effective_step_count(base_torque, steps.max(1)),
            started_at: Instant::now(),
        }
    }

    fn step_ramp_duration() -> Duration {
        Duration::from_millis((config::TORQUE_RAMP_UP_MS / 2).max(1))
    }

    fn step_torque(&self, step_index: u32) -> f32 {
        let direction = if self.base_torque < 0.0 { -1.0 } else { 1.0 };
        clamp_command_torque(self.base_torque + direction * step_index as f32)
    }

    fn needs_zero_pause_before(&self, step_index: u32) -> bool {
        step_index > 0 && self.step_torque(step_index).abs() >= HIGH_TORQUE_ZERO_PAUSE_THRESHOLD
    }

    fn final_ramp_starts_at(&self) -> Duration {
        let mut elapsed = TORQUE_RAMP_UP_DURATION;
        for step_index in 0..self.steps {
            elapsed += self.step_duration;
            if step_index + 1 < self.steps {
                let next_step = step_index + 1;
                if self.needs_zero_pause_before(next_step) {
                    elapsed += Self::step_ramp_duration();
                    elapsed += self.step_duration;
                    elapsed += Self::step_ramp_duration();
                } else {
                    elapsed += Self::step_ramp_duration();
                }
            }
        }
        elapsed
    }

    fn total_duration(&self) -> Duration {
        self.final_ramp_starts_at() + TORQUE_RAMP_DOWN_DURATION
    }

    fn finished(&self, now: Instant) -> bool {
        now >= self.started_at + self.total_duration()
    }

    fn speed_at(&self, now: Instant) -> i16 {
        let elapsed = now.saturating_duration_since(self.started_at);
        if elapsed < self.final_ramp_starts_at() {
            self.speed
        } else {
            0
        }
    }

    fn torque_at(&self, now: Instant) -> f32 {
        let elapsed = now.saturating_duration_since(self.started_at);

        if elapsed <= TORQUE_RAMP_UP_DURATION {
            return lerp_torque(
                self.start_torque,
                self.step_torque(0),
                elapsed,
                TORQUE_RAMP_UP_DURATION,
            );
        }

        let mut cursor = TORQUE_RAMP_UP_DURATION;
        for step_index in 0..self.steps {
            let torque = self.step_torque(step_index);
            let hold_end = cursor + self.step_duration;
            if elapsed <= hold_end {
                return torque;
            }
            cursor = hold_end;

            if step_index + 1 < self.steps {
                let next_step = step_index + 1;
                let next_torque = self.step_torque(next_step);
                let ramp_duration = Self::step_ramp_duration();

                if self.needs_zero_pause_before(next_step) {
                    let ramp_to_zero_end = cursor + ramp_duration;
                    if elapsed <= ramp_to_zero_end {
                        return lerp_torque(torque, 0.0, elapsed - cursor, ramp_duration);
                    }
                    cursor = ramp_to_zero_end;

                    let zero_hold_end = cursor + self.step_duration;
                    if elapsed <= zero_hold_end {
                        return 0.0;
                    }
                    cursor = zero_hold_end;

                    let ramp_up_end = cursor + ramp_duration;
                    if elapsed <= ramp_up_end {
                        return lerp_torque(0.0, next_torque, elapsed - cursor, ramp_duration);
                    }
                    cursor = ramp_up_end;
                } else {
                    let ramp_end = cursor + ramp_duration;
                    if elapsed <= ramp_end {
                        return lerp_torque(torque, next_torque, elapsed - cursor, ramp_duration);
                    }
                    cursor = ramp_end;
                }
            }
        }

        let last_torque = self.step_torque(self.steps - 1);
        let ramp_down_elapsed = elapsed.saturating_sub(cursor);
        if ramp_down_elapsed >= TORQUE_RAMP_DOWN_DURATION {
            0.0
        } else {
            lerp_torque(
                last_torque,
                0.0,
                ramp_down_elapsed,
                TORQUE_RAMP_DOWN_DURATION,
            )
        }
    }
}

fn ramp_to_zero(current_torque: f32, finish_action: RampFinishAction) -> Option<TorqueRamp> {
    if current_torque.abs() <= f32::EPSILON {
        None
    } else {
        Some(TorqueRamp::new(
            current_torque,
            0.0,
            TORQUE_RAMP_DOWN_DURATION,
            finish_action,
        ))
    }
}

fn commanded_torque(
    now: Instant,
    demand: Demand,
    impulse: Option<Impulse>,
    stepped_impulse: Option<SteppedImpulse>,
    torque_ramp: Option<TorqueRamp>,
) -> f32 {
    if let Some(ramp) = torque_ramp {
        ramp.torque_at(now)
    } else if let Some(active) = stepped_impulse {
        active.torque_at(now)
    } else if let Some(active) = impulse {
        active.torque
    } else {
        demand.torque
    }
}

fn commanded_speed(
    now: Instant,
    demand: Demand,
    impulse: Option<Impulse>,
    stepped_impulse: Option<SteppedImpulse>,
) -> i16 {
    if let Some(active) = stepped_impulse {
        active.speed_at(now)
    } else if let Some(active) = impulse {
        active.speed
    } else {
        demand.speed
    }
}

fn lerp_torque(start: f32, end: f32, elapsed: Duration, duration: Duration) -> f32 {
    if duration.is_zero() {
        return end;
    }

    let progress = (elapsed.as_secs_f32() / duration.as_secs_f32()).clamp(0.0, 1.0);
    start + (end - start) * progress
}

fn effective_step_count(base_torque: f32, requested_steps: u32) -> u32 {
    let base_torque = clamp_command_torque(base_torque).abs();
    let max_steps = (config::MAX_TORQUE_NM - base_torque).floor() as u32 + 1;
    requested_steps.max(1).min(max_steps.max(1))
}

fn read_feedback_frames(socket: &CanSocket, feedback: &mut RuntimeFeedback) -> Result<()> {
    loop {
        match socket.read_frame() {
            Ok(frame) => {
                let raw_id = frame.raw_id();
                match raw_id {
                    config::STATUSWORD_CAN_ID => decode_statusword(&frame, feedback),
                    config::STATUSWORD_ERRORS_CAN_ID => decode_statusword_errors(&frame, feedback),
                    config::ACTUAL_VALUES_CAN_ID => decode_actual_values(&frame, feedback),
                    config::ACTUAL_VALUES_2_CAN_ID => decode_actual_values_2(&frame, feedback),
                    config::MID_FREQ_CAN_ID => decode_mid_freq(&frame, feedback),
                    config::LOW_FREQ_CAN_ID => decode_low_freq(&frame, feedback),
                    config::LOG_CAN_ID => decode_log(&frame, feedback),
                    _ => continue,
                }
                feedback.last_frame_at = Some(Instant::now());
            }
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => break,
            Err(error) => return Err(error).context("read CAN frame"),
        }
    }

    Ok(())
}

fn open_socket(can_interface: &str) -> Result<CanSocket> {
    let socket = CanSocket::open(can_interface)
        .with_context(|| format!("open CAN interface {can_interface}"))?;
    socket
        .set_nonblocking(true)
        .with_context(|| format!("set {can_interface} nonblocking"))?;
    Ok(socket)
}

fn mark_feedback_disconnected(feedback: &mut RuntimeFeedback) {
    feedback.actual_velocity = 0;
    feedback.actual_torque = 0.0;
    feedback.id = 0;
    feedback.iq = 0;
    feedback.isd = 0;
    feedback.isq = 0;
    feedback.actual_power = 0;
    feedback.kt = 0.0;
    feedback.motor_temp = 0.0;
    feedback.inverter_temp = 0.0;
    feedback.igbt_temp = 0.0;
    feedback.voltage = 0;
    feedback.conv_peak_current = 0.0;
    feedback.nominal_torque = 0.0;
    feedback.error_code = 0;
    feedback.error_info1 = 0;
    feedback.error_info2 = 0;
    feedback.error_info3 = 0;
    feedback.status = StatusWord::default();
    feedback.last_frame_at = None;
}

fn report_error_once(
    updates: &Sender<WorkerUpdate>,
    last_error: &mut Option<String>,
    message: String,
) {
    if last_error.as_deref() == Some(message.as_str()) {
        return;
    }

    *last_error = Some(message.clone());
    let _ = updates.send(WorkerUpdate::Error(message));
}

fn send_motor_command(
    socket: &CanSocket,
    control: ControlWord,
    speed: i16,
    torque: f32,
) -> Result<()> {
    let control_payload = encode_control_word(control);
    let setpoint_payload = encode_setpoint_frame(speed, torque);
    write_frame(
        socket,
        config::CONTROL_WORD_CAN_ID,
        &control_payload[..config::CONTROL_WORD_CAN_DLC],
    )
    .context("send control word")?;
    write_frame(
        socket,
        config::SETPOINT_CAN_ID,
        &setpoint_payload[..config::SETPOINT_CAN_DLC],
    )
    .context("send setpoint")
}

fn write_frame(socket: &CanSocket, id: u32, payload: &[u8]) -> Result<()> {
    let frame = CanFrame::from_raw_id(id, payload).context("build CAN frame")?;
    socket.write_frame(&frame).context("write CAN frame")
}

fn encode_control_word(control: ControlWord) -> [u8; 8] {
    match config::CONTROLLED_INVERTER {
        config::InverterPosition::Fr => {
            let mut obj = bindings::can1_can_ControlWordFR_obj_t { payload: 0 };
            unsafe {
                bindings::can1_encode_ControlWordFR_set_inverter_on_fr(&mut obj, control.inverter_on as u8);
                bindings::can1_encode_ControlWordFR_set_dc_on_fr(&mut obj, control.dc_on as u8);
                bindings::can1_encode_ControlWordFR_set_enable_fr(&mut obj, control.enable as u8);
                bindings::can1_encode_ControlWordFR_set_error_reset_fr(&mut obj, control.error_reset as u8);
            }
            payload_from_u16(obj.payload)
        }
        config::InverterPosition::Fl => {
            let mut obj = bindings::can1_can_ControlWordFL_obj_t { payload: 0 };
            unsafe {
                bindings::can1_encode_ControlWordFL_set_inverter_on_fl(&mut obj, control.inverter_on as u8);
                bindings::can1_encode_ControlWordFL_set_dc_on_fl(&mut obj, control.dc_on as u8);
                bindings::can1_encode_ControlWordFL_set_enable_fl(&mut obj, control.enable as u8);
                bindings::can1_encode_ControlWordFL_set_error_reset_fl(&mut obj, control.error_reset as u8);
            }
            payload_from_u16(obj.payload)
        }
        config::InverterPosition::Rl => {
            let mut obj = bindings::can1_can_ControlWordRL_obj_t { payload: 0 };
            unsafe {
                bindings::can1_encode_ControlWordRL_set_inverter_on_rl(&mut obj, control.inverter_on as u8);
                bindings::can1_encode_ControlWordRL_set_dc_on_rl(&mut obj, control.dc_on as u8);
                bindings::can1_encode_ControlWordRL_set_enable_rl(&mut obj, control.enable as u8);
                bindings::can1_encode_ControlWordRL_set_error_reset_rl(&mut obj, control.error_reset as u8);
            }
            payload_from_u16(obj.payload)
        }
        config::InverterPosition::Rr => {
            let mut obj = bindings::can1_can_ControlWordRR_obj_t { payload: 0 };
            unsafe {
                bindings::can1_encode_ControlWordRR_set_inverter_on_rr(&mut obj, control.inverter_on as u8);
                bindings::can1_encode_ControlWordRR_set_dc_on_rr(&mut obj, control.dc_on as u8);
                bindings::can1_encode_ControlWordRR_set_enable_rr(&mut obj, control.enable as u8);
                bindings::can1_encode_ControlWordRR_set_error_reset_rr(&mut obj, control.error_reset as u8);
            }
            payload_from_u16(obj.payload)
        }
    }
}

fn encode_setpoint_frame(speed: i16, torque: f32) -> [u8; 8] {
    let (positive_torque, negative_torque) = split_command_torque(torque);
    let positive_torque = positive_torque / config::NOMINAL_TORQUE_NM * 100.0;
    let negative_torque = negative_torque / config::NOMINAL_TORQUE_NM * 100.0;
    match config::CONTROLLED_INVERTER {
        config::InverterPosition::Fr => {
            let mut obj = bindings::can1_can_SetpointsFR_obj_t { payload: 0 };
            unsafe {
                bindings::can1_encode_SetpointsFR_speed_setpoint_fr(&mut obj, speed);
                bindings::can1_encode_SetpointsFR_positive_torque_lim_fr(&mut obj, positive_torque);
                bindings::can1_encode_SetpointsFR_negative_torque_lim_fr(&mut obj, negative_torque);
            }
            obj.payload.to_le_bytes()
        }
        config::InverterPosition::Fl => {
            let mut obj = bindings::can1_can_SetpointsFL_obj_t { payload: 0 };
            unsafe {
                bindings::can1_encode_SetpointsFL_speed_setpoint_fl(&mut obj, speed);
                bindings::can1_encode_SetpointsFL_positive_torque_lim_fl(&mut obj, positive_torque);
                bindings::can1_encode_SetpointsFL_negative_torque_lim_fl(&mut obj, negative_torque);
            }
            obj.payload.to_le_bytes()
        }
        config::InverterPosition::Rl => {
            let mut obj = bindings::can1_can_SetpointsRL_obj_t { payload: 0 };
            unsafe {
                bindings::can1_encode_SetpointsRL_speed_setpoint_rl(&mut obj, speed);
                bindings::can1_encode_SetpointsRL_positive_torque_lim_rl(&mut obj, positive_torque);
                bindings::can1_encode_SetpointsRL_negative_torque_lim_rl(&mut obj, negative_torque);
            }
            obj.payload.to_le_bytes()
        }
        config::InverterPosition::Rr => {
            let mut obj = bindings::can1_can_SetpointsRR_obj_t { payload: 0 };
            unsafe {
                bindings::can1_encode_SetpointsRR_speed_setpoint_rr(&mut obj, speed);
                bindings::can1_encode_SetpointsRR_positive_torque_lim_rr(&mut obj, positive_torque);
                bindings::can1_encode_SetpointsRR_negative_torque_lim_rr(&mut obj, negative_torque);
            }
            obj.payload.to_le_bytes()
        }
    }
}

fn clamp_command_torque(torque: f32) -> f32 {
    torque.clamp(-config::MAX_TORQUE_NM, config::MAX_TORQUE_NM)
}

fn split_command_torque(torque: f32) -> (f32, f32) {
    let torque = clamp_command_torque(torque);
    if torque < 0.0 {
        (0.0, torque)
    } else {
        (torque, 0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn torque_setpoint_uses_percent_of_nominal_torque() {
        for (torque_nm, positive_percent, negative_percent) in [
            (5.0, 45.0, 0.0),
            (-5.0, 0.0, -45.0),
            (29.0, 261.3, 0.0),
            (-29.0, 0.0, -261.3),
        ]
        {
            let frame = encode_setpoint_frame(0, torque_nm);
            let positive = i16::from_le_bytes([frame[2], frame[3]]) as f32 * 0.1;
            let negative = i16::from_le_bytes([frame[4], frame[5]]) as f32 * 0.1;
            assert!((positive - positive_percent).abs() <= 0.1);
            assert!((negative - negative_percent).abs() <= 0.1);
        }
    }
}

fn decode_statusword(frame: &CanFrame, feedback: &mut RuntimeFeedback) {
    let payload = payload_from_frame(frame) as u16;
    match config::CONTROLLED_INVERTER {
        config::InverterPosition::Fr => {
            let mut obj = bindings::can1_can_StatusWordFR_obj_t { payload };
            unsafe { feedback.status = decode_statusword_fr(&mut obj); }
        }
        config::InverterPosition::Fl => {
            let mut obj = bindings::can1_can_StatusWordFL_obj_t { payload };
            unsafe { feedback.status = decode_statusword_fl(&mut obj); }
        }
        config::InverterPosition::Rl => {
            let mut obj = bindings::can1_can_StatusWordRL_obj_t { payload };
            unsafe { feedback.status = decode_statusword_rl(&mut obj); }
        }
        config::InverterPosition::Rr => {
            let mut obj = bindings::can1_can_StatusWordRR_obj_t { payload };
            unsafe { feedback.status = decode_statusword_rr(&mut obj); }
        }
    }
}

fn decode_statusword_errors(frame: &CanFrame, feedback: &mut RuntimeFeedback) {
    let payload = payload_from_frame(frame);
    match config::CONTROLLED_INVERTER {
        config::InverterPosition::Fr => {
            let mut obj = bindings::can1_can_ErrorsFR_obj_t { payload };
            unsafe { decode_statusword_errors_fr(&mut obj, feedback); }
        }
        config::InverterPosition::Fl => {
            let mut obj = bindings::can1_can_ErrorsFL_obj_t { payload };
            unsafe { decode_statusword_errors_fl(&mut obj, feedback); }
        }
        config::InverterPosition::Rl => {
            let mut obj = bindings::can1_can_ErrorsRL_obj_t { payload };
            unsafe { decode_statusword_errors_rl(&mut obj, feedback); }
        }
        config::InverterPosition::Rr => {
            let mut obj = bindings::can1_can_ErrorsRR_obj_t { payload };
            unsafe { decode_statusword_errors_rr(&mut obj, feedback); }
        }
    }
}

fn decode_actual_values(frame: &CanFrame, feedback: &mut RuntimeFeedback) {
    let payload = payload_from_frame(frame);
    match config::CONTROLLED_INVERTER {
        config::InverterPosition::Fr => {
            let mut obj = bindings::can1_can_ActualValuesFR_obj_t { payload };
            unsafe { decode_actual_values_fr(&mut obj, feedback); }
        }
        config::InverterPosition::Fl => {
            let mut obj = bindings::can1_can_ActualValuesFL_obj_t { payload };
            unsafe { decode_actual_values_fl(&mut obj, feedback); }
        }
        config::InverterPosition::Rl => {
            let mut obj = bindings::can1_can_ActualValuesRL_obj_t { payload };
            unsafe { decode_actual_values_rl(&mut obj, feedback); }
        }
        config::InverterPosition::Rr => {
            let mut obj = bindings::can1_can_ActualValuesRR_obj_t { payload };
            unsafe { decode_actual_values_rr(&mut obj, feedback); }
        }
    }
}

fn decode_actual_values_2(frame: &CanFrame, feedback: &mut RuntimeFeedback) {
    let payload = payload_from_frame(frame);
    match config::CONTROLLED_INVERTER {
        config::InverterPosition::Fr => {
            let mut obj = bindings::can1_can_ActualValues2FR_obj_t { payload };
            unsafe { decode_actual_values_2_fr(&mut obj, feedback); }
        }
        config::InverterPosition::Fl => {
            let mut obj = bindings::can1_can_ActualValues2FL_obj_t { payload };
            unsafe { decode_actual_values_2_fl(&mut obj, feedback); }
        }
        config::InverterPosition::Rl => {
            let mut obj = bindings::can1_can_ActualValues2RL_obj_t { payload };
            unsafe { decode_actual_values_2_rl(&mut obj, feedback); }
        }
        config::InverterPosition::Rr => {
            let mut obj = bindings::can1_can_ActualValues2RR_obj_t { payload };
            unsafe { decode_actual_values_2_rr(&mut obj, feedback); }
        }
    }
}

fn decode_mid_freq(frame: &CanFrame, feedback: &mut RuntimeFeedback) {
    let payload = payload_from_frame(frame);
    match config::CONTROLLED_INVERTER {
        config::InverterPosition::Fr => {
            let mut obj = bindings::can1_can_ActualValues3FR_obj_t { payload };
            unsafe { decode_actual_values_3_fr(&mut obj, feedback); }
        }
        config::InverterPosition::Fl => {
            let mut obj = bindings::can1_can_ActualValues3FL_obj_t { payload };
            unsafe { decode_actual_values_3_fl(&mut obj, feedback); }
        }
        config::InverterPosition::Rl => {
            let mut obj = bindings::can1_can_ActualValues3RL_obj_t { payload };
            unsafe { decode_actual_values_3_rl(&mut obj, feedback); }
        }
        config::InverterPosition::Rr => {
            let mut obj = bindings::can1_can_ActualValues3RR_obj_t { payload };
            unsafe { decode_actual_values_3_rr(&mut obj, feedback); }
        }
    }
}

fn decode_low_freq(frame: &CanFrame, feedback: &mut RuntimeFeedback) {
    let payload = payload_from_frame(frame);
    match config::CONTROLLED_INVERTER {
        config::InverterPosition::Fr => {
            let mut obj = bindings::can1_can_ActualValues4FR_obj_t { payload };
            unsafe { decode_actual_values_4_fr(&mut obj, feedback); }
        }
        config::InverterPosition::Fl => {
            let mut obj = bindings::can1_can_ActualValues4FL_obj_t { payload };
            unsafe { decode_actual_values_4_fl(&mut obj, feedback); }
        }
        config::InverterPosition::Rl => {
            let mut obj = bindings::can1_can_ActualValues4RL_obj_t { payload };
            unsafe { decode_actual_values_4_rl(&mut obj, feedback); }
        }
        config::InverterPosition::Rr => {
            let mut obj = bindings::can1_can_ActualValues4RR_obj_t { payload };
            unsafe { decode_actual_values_4_rr(&mut obj, feedback); }
        }
    }
}

fn decode_log(frame: &CanFrame, feedback: &mut RuntimeFeedback) {
    let payload = payload_from_frame(frame);
    match config::CONTROLLED_INVERTER {
        config::InverterPosition::Fr => {
            let mut obj = bindings::can1_can_ActualValues5FR_obj_t { payload };
            unsafe { decode_actual_values_5_fr(&mut obj, feedback); }
        }
        config::InverterPosition::Fl => {
            let mut obj = bindings::can1_can_ActualValues5FL_obj_t { payload };
            unsafe { decode_actual_values_5_fl(&mut obj, feedback); }
        }
        config::InverterPosition::Rl => {
            let mut obj = bindings::can1_can_ActualValues5RL_obj_t { payload };
            unsafe { decode_actual_values_5_rl(&mut obj, feedback); }
        }
        config::InverterPosition::Rr => {
            let mut obj = bindings::can1_can_ActualValues5RR_obj_t { payload };
            unsafe { decode_actual_values_5_rr(&mut obj, feedback); }
        }
    }
}

macro_rules! statusword_decoder {
    (
        $name:ident,
        $obj_ty:ty,
        $system_ready:path,
        $error:path,
        $warning:path,
        $quit_dc_on:path,
        $dc_on:path,
        $quit_inverter_on:path,
        $inverter_on:path,
        $derating:path
    ) => {
        unsafe fn $name(obj: &mut $obj_ty) -> StatusWord {
            unsafe {
                StatusWord {
                    system_ready: decode_bool($system_ready, obj),
                    error: decode_bool($error, obj),
                    warning: decode_bool($warning, obj),
                    hv_on_ack: decode_bool($quit_dc_on, obj),
                    hv_on: decode_bool($dc_on, obj),
                    inverter_on_ack: decode_bool($quit_inverter_on, obj),
                    inverter_on: decode_bool($inverter_on, obj),
                    derating: decode_bool($derating, obj),
                }
            }
        }
    };
}

statusword_decoder!(
    decode_statusword_fr,
    bindings::can1_can_StatusWordFR_obj_t,
    bindings::can1_decode_StatusWordFR_system_ready_fr,
    bindings::can1_decode_StatusWordFR_error_fr,
    bindings::can1_decode_StatusWordFR_warning_fr,
    bindings::can1_decode_StatusWordFR_quit_dc_on_fr,
    bindings::can1_decode_StatusWordFR_dc_on_fr,
    bindings::can1_decode_StatusWordFR_quit_inverter_on_fr,
    bindings::can1_decode_StatusWordFR_inverter_on_fr,
    bindings::can1_decode_StatusWordFR_derating_fr
);
statusword_decoder!(
    decode_statusword_fl,
    bindings::can1_can_StatusWordFL_obj_t,
    bindings::can1_decode_StatusWordFL_system_ready_fl,
    bindings::can1_decode_StatusWordFL_error_fl,
    bindings::can1_decode_StatusWordFL_warning_fl,
    bindings::can1_decode_StatusWordFL_quit_dc_on_fl,
    bindings::can1_decode_StatusWordFL_dc_on_fl,
    bindings::can1_decode_StatusWordFL_quit_inverter_on_fl,
    bindings::can1_decode_StatusWordFL_inverter_on_fl,
    bindings::can1_decode_StatusWordFL_derating_fl
);
statusword_decoder!(
    decode_statusword_rl,
    bindings::can1_can_StatusWordRL_obj_t,
    bindings::can1_decode_StatusWordRL_system_ready_rl,
    bindings::can1_decode_StatusWordRL_error_rl,
    bindings::can1_decode_StatusWordRL_warning_rl,
    bindings::can1_decode_StatusWordRL_quit_dc_on_rl,
    bindings::can1_decode_StatusWordRL_dc_on_rl,
    bindings::can1_decode_StatusWordRL_quit_inverter_on_rl,
    bindings::can1_decode_StatusWordRL_inverter_on_rl,
    bindings::can1_decode_StatusWordRL_derating_rl
);
statusword_decoder!(
    decode_statusword_rr,
    bindings::can1_can_StatusWordRR_obj_t,
    bindings::can1_decode_StatusWordRR_system_ready_rr,
    bindings::can1_decode_StatusWordRR_error_rr,
    bindings::can1_decode_StatusWordRR_warning_rr,
    bindings::can1_decode_StatusWordRR_quit_dc_on_rr,
    bindings::can1_decode_StatusWordRR_dc_on_rr,
    bindings::can1_decode_StatusWordRR_quit_inverter_on_rr,
    bindings::can1_decode_StatusWordRR_inverter_on_rr,
    bindings::can1_decode_StatusWordRR_derating_rr
);

macro_rules! statusword_errors_decoder {
    ($name:ident, $obj_ty:ty, $diagnostic:path, $info1:path, $info2:path, $info3:path) => {
        unsafe fn $name(obj: &mut $obj_ty, feedback: &mut RuntimeFeedback) {
            unsafe {
                feedback.error_code = decode_u16($diagnostic, obj);
                feedback.error_info1 = decode_u16($info1, obj);
                feedback.error_info2 = decode_u16($info2, obj);
                feedback.error_info3 = decode_u16($info3, obj);
            }
        }
    };
}

statusword_errors_decoder!(
    decode_statusword_errors_fr,
    bindings::can1_can_ErrorsFR_obj_t,
    bindings::can1_decode_ErrorsFR_diagnostic_number_fr,
    bindings::can1_decode_ErrorsFR_error_info_1_fr,
    bindings::can1_decode_ErrorsFR_error_info_2_fr,
    bindings::can1_decode_ErrorsFR_error_info_3_fr
);
statusword_errors_decoder!(
    decode_statusword_errors_fl,
    bindings::can1_can_ErrorsFL_obj_t,
    bindings::can1_decode_ErrorsFL_diagnostic_number_fl,
    bindings::can1_decode_ErrorsFL_error_info_1_fl,
    bindings::can1_decode_ErrorsFL_error_info_2_fl,
    bindings::can1_decode_ErrorsFL_error_info_3_fl
);
statusword_errors_decoder!(
    decode_statusword_errors_rl,
    bindings::can1_can_ErrorsRL_obj_t,
    bindings::can1_decode_ErrorsRL_diagnostic_number_rl,
    bindings::can1_decode_ErrorsRL_error_info_1_rl,
    bindings::can1_decode_ErrorsRL_error_info_2_rl,
    bindings::can1_decode_ErrorsRL_error_info_3_rl
);
statusword_errors_decoder!(
    decode_statusword_errors_rr,
    bindings::can1_can_ErrorsRR_obj_t,
    bindings::can1_decode_ErrorsRR_diagnostic_number_rr,
    bindings::can1_decode_ErrorsRR_error_info_1_rr,
    bindings::can1_decode_ErrorsRR_error_info_2_rr,
    bindings::can1_decode_ErrorsRR_error_info_3_rr
);

macro_rules! actual_values_decoder {
    ($name:ident, $obj_ty:ty, $speed:path, $torque:path, $iq:path, $id:path) => {
        unsafe fn $name(obj: &mut $obj_ty, feedback: &mut RuntimeFeedback) {
            unsafe {
                feedback.actual_velocity = decode_i16($speed, obj);
                feedback.actual_torque = decode_f32($torque, obj);
                feedback.iq = decode_i16($iq, obj);
                feedback.id = decode_i16($id, obj);
            }
        }
    };
}

actual_values_decoder!(
    decode_actual_values_fr,
    bindings::can1_can_ActualValuesFR_obj_t,
    bindings::can1_decode_ActualValuesFR_actual_speed_fr,
    bindings::can1_decode_ActualValuesFR_actual_torque_fr,
    bindings::can1_decode_ActualValuesFR_iq_torque_fr,
    bindings::can1_decode_ActualValuesFR_id_magn_fr
);
actual_values_decoder!(
    decode_actual_values_fl,
    bindings::can1_can_ActualValuesFL_obj_t,
    bindings::can1_decode_ActualValuesFL_actual_speed_fl,
    bindings::can1_decode_ActualValuesFL_actual_torque_fl,
    bindings::can1_decode_ActualValuesFL_iq_torque_fl,
    bindings::can1_decode_ActualValuesFL_id_magn_fl
);
actual_values_decoder!(
    decode_actual_values_rl,
    bindings::can1_can_ActualValuesRL_obj_t,
    bindings::can1_decode_ActualValuesRL_actual_speed_rl,
    bindings::can1_decode_ActualValuesRL_actual_torque_rl,
    bindings::can1_decode_ActualValuesRL_iq_torque_rl,
    bindings::can1_decode_ActualValuesRL_id_magn_rl
);
actual_values_decoder!(
    decode_actual_values_rr,
    bindings::can1_can_ActualValuesRR_obj_t,
    bindings::can1_decode_ActualValuesRR_actual_speed_rr,
    bindings::can1_decode_ActualValuesRR_actual_torque_rr,
    bindings::can1_decode_ActualValuesRR_iq_torque_rr,
    bindings::can1_decode_ActualValuesRR_id_magn_rr
);

macro_rules! actual_values_2_decoder {
    ($name:ident, $obj_ty:ty, $isq:path, $isd:path) => {
        unsafe fn $name(obj: &mut $obj_ty, feedback: &mut RuntimeFeedback) {
            unsafe {
                feedback.isq = decode_i32($isq, obj);
                feedback.isd = decode_i32($isd, obj);
            }
        }
    };
}

actual_values_2_decoder!(
    decode_actual_values_2_fr,
    bindings::can1_can_ActualValues2FR_obj_t,
    bindings::can1_decode_ActualValues2FR_isq_fr,
    bindings::can1_decode_ActualValues2FR_isd_fr
);
actual_values_2_decoder!(
    decode_actual_values_2_fl,
    bindings::can1_can_ActualValues2FL_obj_t,
    bindings::can1_decode_ActualValues2FL_isq_fl,
    bindings::can1_decode_ActualValues2FL_isd_fl
);
actual_values_2_decoder!(
    decode_actual_values_2_rl,
    bindings::can1_can_ActualValues2RL_obj_t,
    bindings::can1_decode_ActualValues2RL_isq_rl,
    bindings::can1_decode_ActualValues2RL_isd_rl
);
actual_values_2_decoder!(
    decode_actual_values_2_rr,
    bindings::can1_can_ActualValues2RR_obj_t,
    bindings::can1_decode_ActualValues2RR_isq_rr,
    bindings::can1_decode_ActualValues2RR_isd_rr
);

macro_rules! actual_values_3_decoder {
    ($name:ident, $obj_ty:ty, $power:path, $kt:path) => {
        unsafe fn $name(obj: &mut $obj_ty, feedback: &mut RuntimeFeedback) {
            unsafe {
                feedback.actual_power = decode_i32($power, obj);
                feedback.kt = decode_f32($kt, obj);
            }
        }
    };
}

actual_values_3_decoder!(
    decode_actual_values_3_fr,
    bindings::can1_can_ActualValues3FR_obj_t,
    bindings::can1_decode_ActualValues3FR_actual_power_fr,
    bindings::can1_decode_ActualValues3FR_kt_fr
);
actual_values_3_decoder!(
    decode_actual_values_3_fl,
    bindings::can1_can_ActualValues3FL_obj_t,
    bindings::can1_decode_ActualValues3FL_actual_power_fl,
    bindings::can1_decode_ActualValues3FL_kt_fl
);
actual_values_3_decoder!(
    decode_actual_values_3_rl,
    bindings::can1_can_ActualValues3RL_obj_t,
    bindings::can1_decode_ActualValues3RL_actual_power_rl,
    bindings::can1_decode_ActualValues3RL_kt_rl
);
actual_values_3_decoder!(
    decode_actual_values_3_rr,
    bindings::can1_can_ActualValues3RR_obj_t,
    bindings::can1_decode_ActualValues3RR_actual_power_rr,
    bindings::can1_decode_ActualValues3RR_kt_rr
);

macro_rules! actual_values_4_decoder {
    ($name:ident, $obj_ty:ty, $motor_temp:path, $inverter_temp:path, $igbt_temp:path, $voltage:path) => {
        unsafe fn $name(obj: &mut $obj_ty, feedback: &mut RuntimeFeedback) {
            unsafe {
                feedback.motor_temp = decode_f32($motor_temp, obj);
                feedback.inverter_temp = decode_f32($inverter_temp, obj);
                feedback.igbt_temp = decode_f32($igbt_temp, obj);
                feedback.voltage = decode_u16($voltage, obj);
            }
        }
    };
}

actual_values_4_decoder!(
    decode_actual_values_4_fr,
    bindings::can1_can_ActualValues4FR_obj_t,
    bindings::can1_decode_ActualValues4FR_motor_temp_fr,
    bindings::can1_decode_ActualValues4FR_inverter_temp_fr,
    bindings::can1_decode_ActualValues4FR_igbt_temp_fr,
    bindings::can1_decode_ActualValues4FR_dc_voltage_fr
);
actual_values_4_decoder!(
    decode_actual_values_4_fl,
    bindings::can1_can_ActualValues4FL_obj_t,
    bindings::can1_decode_ActualValues4FL_motor_temp_fl,
    bindings::can1_decode_ActualValues4FL_inverter_temp_fl,
    bindings::can1_decode_ActualValues4FL_igbt_temp_fl,
    bindings::can1_decode_ActualValues4FL_dc_voltage_fl
);
actual_values_4_decoder!(
    decode_actual_values_4_rl,
    bindings::can1_can_ActualValues4RL_obj_t,
    bindings::can1_decode_ActualValues4RL_motor_temp_rl,
    bindings::can1_decode_ActualValues4RL_inverter_temp_rl,
    bindings::can1_decode_ActualValues4RL_igbt_temp_rl,
    bindings::can1_decode_ActualValues4RL_dc_voltage_rl
);
actual_values_4_decoder!(
    decode_actual_values_4_rr,
    bindings::can1_can_ActualValues4RR_obj_t,
    bindings::can1_decode_ActualValues4RR_motor_temp_rr,
    bindings::can1_decode_ActualValues4RR_inverter_temp_rr,
    bindings::can1_decode_ActualValues4RR_igbt_temp_rr,
    bindings::can1_decode_ActualValues4RR_dc_voltage_rr
);

macro_rules! actual_values_5_decoder {
    ($name:ident, $obj_ty:ty, $converter_peak_current:path, $nominal_torque:path) => {
        unsafe fn $name(obj: &mut $obj_ty, feedback: &mut RuntimeFeedback) {
            unsafe {
                feedback.conv_peak_current = decode_f32($converter_peak_current, obj);
                feedback.nominal_torque = decode_f32($nominal_torque, obj);
            }
        }
    };
}

actual_values_5_decoder!(
    decode_actual_values_5_fr,
    bindings::can1_can_ActualValues5FR_obj_t,
    bindings::can1_decode_ActualValues5FR_converter_peak_current_fr,
    bindings::can1_decode_ActualValues5FR_nominal_torque_fr
);
actual_values_5_decoder!(
    decode_actual_values_5_fl,
    bindings::can1_can_ActualValues5FL_obj_t,
    bindings::can1_decode_ActualValues5FL_converter_peak_current_fl,
    bindings::can1_decode_ActualValues5FL_nominal_torque_fl
);
actual_values_5_decoder!(
    decode_actual_values_5_rl,
    bindings::can1_can_ActualValues5RL_obj_t,
    bindings::can1_decode_ActualValues5RL_converter_peak_current_rl,
    bindings::can1_decode_ActualValues5RL_nominal_torque_rl
);
actual_values_5_decoder!(
    decode_actual_values_5_rr,
    bindings::can1_can_ActualValues5RR_obj_t,
    bindings::can1_decode_ActualValues5RR_converter_peak_current_rr,
    bindings::can1_decode_ActualValues5RR_nominal_torque_rr
);

unsafe fn decode_i16<T>(decoder: unsafe extern "C" fn(*mut T, *mut i16), obj: &mut T) -> i16 {
    let mut value = 0_i16;
    unsafe {
        decoder(obj, &mut value);
    }
    value
}

unsafe fn decode_bool<T>(decoder: unsafe extern "C" fn(*mut T, *mut u8), obj: &mut T) -> bool {
    let mut value = 0_u8;
    unsafe {
        decoder(obj, &mut value);
    }
    value != 0
}

unsafe fn decode_u16<T>(decoder: unsafe extern "C" fn(*mut T, *mut u16), obj: &mut T) -> u16 {
    let mut value = 0_u16;
    unsafe {
        decoder(obj, &mut value);
    }
    value
}

unsafe fn decode_i32<T>(decoder: unsafe extern "C" fn(*mut T, *mut i32), obj: &mut T) -> i32 {
    let mut value = 0_i32;
    unsafe {
        decoder(obj, &mut value);
    }
    value
}

unsafe fn decode_f32<T>(decoder: unsafe extern "C" fn(*mut T, *mut f32), obj: &mut T) -> f32 {
    let mut value = 0_f32;
    unsafe {
        decoder(obj, &mut value);
    }
    value
}

fn payload_from_u16(payload: u16) -> [u8; 8] {
    let mut bytes = [0_u8; 8];
    bytes[..2].copy_from_slice(&payload.to_le_bytes());
    bytes
}

fn payload_from_frame(frame: &CanFrame) -> u64 {
    let mut bytes = [0_u8; 8];
    let data = frame.data();
    let len = data.len().min(bytes.len());
    bytes[..len].copy_from_slice(&data[..len]);
    u64::from_le_bytes(bytes)
}
