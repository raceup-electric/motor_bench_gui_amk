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
    SetTorque(f32),
    SetSpeed(i16),
    TriggerImpulse {
        torque: f32,
        speed: i16,
        duration: Duration,
    },
}

#[derive(Debug, Clone)]
pub enum WorkerUpdate {
    Snapshot(FeedbackSnapshot),
    Error(String),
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
                    demand = Demand::default();
                    impulse = None;
                    error_reset_until = None;
                }
                WorkerCommand::SetTorque(torque) => {
                    if !feedback.status.inverter_on_ack {
                        report_error_once(
                            updates,
                            &mut last_error,
                            "cannot set torque before inverter on ack".to_string(),
                        );
                    } else {
                        demand.torque = torque.max(0.0);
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
                        demand.hv_requested = true;
                        demand.rf_requested = true;
                        impulse = Some(Impulse {
                            torque: torque.max(0.0),
                            speed: speed.max(0),
                            until: Instant::now() + duration,
                        });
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
                demand.torque = 0.0;
                demand.speed = 0;
                impulse = None;
            } else {
                demand.torque = active.torque;
                demand.speed = active.speed;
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
        let rf_allowed =
            demand.hv_requested && connected && feedback.voltage >= config::RF_ENABLE_MIN_VOLTAGE;
        let error_reset_active = error_reset_until
            .is_some_and(|until| Instant::now() < until);
        let control = derive_control_word(demand, rf_allowed, error_reset_active);
        let active_speed = if control.enable { demand.speed } else { 0 };
        let active_torque = if control.enable { demand.torque } else { 0.0 };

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
            } else if demand.hv_requested && feedback.voltage < config::RF_ENABLE_MIN_VOLTAGE {
                "rf blocked: low voltage"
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
    unsafe {
        bindings::encode_can_0x188_AMK_bInverterOn(&mut obj, control.inverter_on as u8);
        bindings::encode_can_0x188_AMK_bDcOn(&mut obj, control.dc_on as u8);
        bindings::encode_can_0x188_AMK_bEnable(&mut obj, control.enable as u8);
        bindings::encode_can_0x188_AMK_bErrorReset(&mut obj, control.error_reset as u8);
        bindings::encode_can_0x188_TargetVel(&mut obj, speed);
        bindings::encode_can_0x188_PosTorq(&mut obj, torque as f64);
        bindings::encode_can_0x188_NegTorq(&mut obj, 0.0);
    }
    obj.payload.to_le_bytes()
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
