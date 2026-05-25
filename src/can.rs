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
const RECONNECT_INTERVAL: Duration =
    Duration::from_millis(config::CAN_RECONNECT_INTERVAL_MS);
const TORQUE_RAMP_UP_DURATION: Duration = Duration::from_millis(config::TORQUE_RAMP_UP_MS);
const TORQUE_RAMP_DOWN_DURATION: Duration = Duration::from_millis(config::TORQUE_RAMP_DOWN_MS);
const MAX_IMPULSE_TORQUE: f32 = 21.0;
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
    pub voltage: i16,
    pub current: i16,
    pub error_info: u16,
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
            voltage: 0,
            current: 0,
            error_info: 0,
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
    voltage: i16,
    current: i16,
    error_info: u16,
    status: StatusWord,
    last_frame_at: Option<Instant>,
}

pub fn spawn_worker(
    can_interface: String,
    commands: Receiver<WorkerCommand>,
    updates: Sender<WorkerUpdate>,
) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        run_worker(can_interface, commands, &updates);
    })
}

fn run_worker(
    can_interface: String,
    commands: Receiver<WorkerCommand>,
    updates: &Sender<WorkerUpdate>,
) {
    let mut socket = None;
    let mut feedback = RuntimeFeedback::default();
    let mut demand = Demand::default();
    let mut impulse = None;
    let mut stepped_impulse = None;
    let mut torque_ramp = None;
    let mut next_loop = Instant::now();
    let mut last_ui_push = Instant::now() - UI_PERIOD;
    let mut next_reconnect_at = Instant::now();
    let mut last_error = None;
    let mut error_reset_until = None;

    loop {
        while let Ok(command) = commands.try_recv() {
            match command {
                WorkerCommand::SetHv(enabled) => {
                    if enabled && !feedback.status.system_ready {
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
                    }
                }
                WorkerCommand::SetRf(enabled) => {
                    demand.rf_requested = enabled;
                }
                WorkerCommand::ResetError => {
                    error_reset_until = Some(Instant::now() + Duration::from_millis(180));
                }
                WorkerCommand::StopAll => {
                    let current_torque =
                        commanded_torque(Instant::now(), demand, impulse, stepped_impulse, torque_ramp);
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
                }
                WorkerCommand::CancelImpulse => {
                    let current_torque =
                        commanded_torque(Instant::now(), demand, impulse, stepped_impulse, torque_ramp);
                    demand.speed = 0;
                    demand.torque = 0.0;
                    impulse = None;
                    stepped_impulse = None;
                    torque_ramp = ramp_to_zero(current_torque, RampFinishAction::None);
                }
                WorkerCommand::SetTorque(torque) => {
                    if !feedback.status.inverter_on_ack {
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
                    if !feedback.status.inverter_on_ack {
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
                    commanded_torque(Instant::now(), demand, impulse, stepped_impulse, torque_ramp),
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
            let finish_action = torque_ramp.map_or(RampFinishAction::None, |ramp| ramp.finish_action);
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
                report_error_once(updates, &mut last_error, format!("read CAN frame: {error:#}"));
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
        let error_reset_active = error_reset_until
            .is_some_and(|until| Instant::now() < until);
        let control = derive_control_word(demand, rf_allowed, error_reset_active);
        let requested_speed = commanded_speed(Instant::now(), demand, impulse, stepped_impulse);
        let requested_torque =
            commanded_torque(Instant::now(), demand, impulse, stepped_impulse, torque_ramp);
        let active_speed = if control.enable { requested_speed } else { 0 };
        let active_torque = if control.enable { requested_torque } else { 0.0 };

        if let Some(active_socket) = socket.as_ref() {
            if let Err(error) = send_motor_command(active_socket, control, active_speed, active_torque)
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
                voltage: feedback.voltage,
                current: feedback.current,
                error_info: feedback.error_info,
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
        step_index > 0
            && self.step_torque(step_index).abs() >= HIGH_TORQUE_ZERO_PAUSE_THRESHOLD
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
            lerp_torque(last_torque, 0.0, ramp_down_elapsed, TORQUE_RAMP_DOWN_DURATION)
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
    let max_steps = (MAX_IMPULSE_TORQUE - base_torque).floor() as u32 + 1;
    requested_steps.max(1).min(max_steps.max(1))
}

fn read_feedback_frames(
    socket: &CanSocket,
    feedback: &mut RuntimeFeedback,
) -> Result<()> {
    loop {
        match socket.read_frame() {
            Ok(frame) => {
                let raw_id = frame.raw_id();
                if raw_id == config::FR_FEEDBACK_1_CAN_ID {
                    decode_feedback_1(&frame, feedback);
                    feedback.last_frame_at = Some(Instant::now());
                } else if raw_id == config::FR_FEEDBACK_2_CAN_ID {
                    decode_feedback_2(&frame, feedback);
                    feedback.last_frame_at = Some(Instant::now());
                }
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
    feedback.voltage = 0;
    feedback.current = 0;
    feedback.error_info = 0;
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
    let payload = encode_motor_frame(control, speed, torque);
    write_frame(socket, config::FR_COMMAND_CAN_ID, &payload).context("send inverter command")
}

fn write_frame(socket: &CanSocket, id: u32, payload: &[u8]) -> Result<()> {
    let frame = CanFrame::from_raw_id(id, payload).context("build CAN frame")?;
    socket.write_frame(&frame).context("write CAN frame")
}

fn encode_motor_frame(control: ControlWord, speed: i16, torque: f32) -> [u8; 8] {
    let mut obj = bindings::can_0x188_VCUInvFR_obj_t { payload: 0 };
    let (positive_torque, negative_torque) = split_command_torque(torque);
    unsafe {
        bindings::encode_can_0x188_AMK_bInverterOn(&mut obj, control.inverter_on as u8);
        bindings::encode_can_0x188_AMK_bDcOn(&mut obj, control.dc_on as u8);
        bindings::encode_can_0x188_AMK_bEnable(&mut obj, control.enable as u8);
        bindings::encode_can_0x188_AMK_bErrorReset(&mut obj, control.error_reset as u8);
        bindings::encode_can_0x188_TargetVel(&mut obj, speed);
        bindings::encode_can_0x188_PosTorq(&mut obj, positive_torque);
        bindings::encode_can_0x188_NegTorq(&mut obj, negative_torque);
    }
    obj.payload.to_le_bytes()
}

fn clamp_command_torque(torque: f32) -> f32 {
    torque.clamp(-MAX_IMPULSE_TORQUE, MAX_IMPULSE_TORQUE)
}

fn split_command_torque(torque: f32) -> (f64, f64) {
    let torque = clamp_command_torque(torque) as f64;
    if torque < 0.0 {
        (0.0, torque)
    } else {
        (torque, 0.0)
    }
}

fn decode_feedback_1(frame: &CanFrame, feedback: &mut RuntimeFeedback) {
    let payload = payload_from_frame(frame);
    let mut obj = bindings::can_0x287_InverterFR1_obj_t { payload };
    unsafe {
        feedback.actual_velocity =
            decode_i16(bindings::decode_can_0x287_ActualVelocity, &mut obj);
        feedback.current = decode_i16(bindings::decode_can_0x287_MagCurr, &mut obj);
        feedback.voltage = decode_i16(bindings::decode_can_0x287_Voltage, &mut obj);
        feedback.status = StatusWord {
            system_ready: decode_bool(bindings::decode_can_0x287_SystemReady, &mut obj),
            error: decode_bool(bindings::decode_can_0x287_Error, &mut obj),
            warning: decode_bool(bindings::decode_can_0x287_Warning, &mut obj),
            hv_on_ack: decode_bool(bindings::decode_can_0x287_HVOnAck, &mut obj),
            hv_on: decode_bool(bindings::decode_can_0x287_HVOn, &mut obj),
            inverter_on_ack: decode_bool(bindings::decode_can_0x287_InverterOnAck, &mut obj),
            inverter_on: decode_bool(bindings::decode_can_0x287_InverterOn, &mut obj),
            derating: decode_bool(bindings::decode_can_0x287_Derating, &mut obj),
        };
    }
}

fn decode_feedback_2(frame: &CanFrame, feedback: &mut RuntimeFeedback) {
    let payload = payload_from_frame(frame);
    let mut obj = bindings::can_0x289_InverterFR2_obj_t { payload };
    unsafe {
        feedback.error_info = decode_u16(bindings::decode_can_0x289_ErrorInfo, &mut obj);
    }
}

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

fn payload_from_frame(frame: &CanFrame) -> u64 {
    let mut bytes = [0_u8; 8];
    let data = frame.data();
    let len = data.len().min(bytes.len());
    bytes[..len].copy_from_slice(&data[..len]);
    u64::from_le_bytes(bytes)
}
