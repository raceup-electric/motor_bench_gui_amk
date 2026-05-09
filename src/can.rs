use std::io;
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use crossbeam_channel::{Receiver, Sender};
use serde::Serialize;
use socketcan::{CanFrame, CanSocket, EmbeddedFrame, Frame, Socket};

use crate::bindings;

const LOOP_PERIOD: Duration = Duration::from_millis(10);
const UI_PERIOD: Duration = Duration::from_millis(50);
const LEGACY_RF_ID: u32 = 0x130;
const LEGACY_RF_ACK_ID: u32 = 0x134;
const LEGACY_RF_DLC: usize = 7;

#[derive(Debug, Clone, Copy, PartialEq, Eq, clap::ValueEnum, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Motor {
    Fl,
    Fr,
    Rl,
    Rr,
}

impl Motor {
    pub fn label(self) -> &'static str {
        match self {
            Self::Fl => "Front Left",
            Self::Fr => "Front Right",
            Self::Rl => "Rear Left",
            Self::Rr => "Rear Right",
        }
    }

    fn send_id(self) -> u32 {
        match self {
            Self::Fl => bindings::CAN_ID_VCUINVFL,
            Self::Fr => bindings::CAN_ID_VCUINVFR,
            Self::Rl => bindings::CAN_ID_VCUINVRL,
            Self::Rr => bindings::CAN_ID_VCUINVRR,
        }
    }

    fn feedback_1_id(self) -> u32 {
        match self {
            Self::Fl => bindings::CAN_ID_INVERTERFL1,
            Self::Fr => bindings::CAN_ID_INVERTERFR1,
            Self::Rl => bindings::CAN_ID_INVERTERRL1,
            Self::Rr => bindings::CAN_ID_INVERTERRR1,
        }
    }

    fn feedback_2_id(self) -> u32 {
        match self {
            Self::Fl => bindings::CAN_ID_INVERTERFL2,
            Self::Fr => bindings::CAN_ID_INVERTERFR2,
            Self::Rl => bindings::CAN_ID_INVERTERRL2,
            Self::Rr => bindings::CAN_ID_INVERTERRR2,
        }
    }
}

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
    pub motor: Motor,
    pub actual_velocity: i16,
    pub voltage: i16,
    pub current: i16,
    pub target_speed: i16,
    pub positive_torque: f32,
    pub status: StatusWord,
    pub control: ControlWord,
    pub rf_ack: bool,
    pub legacy_rf_ack: bool,
    pub status_text: &'static str,
    pub connected: bool,
    pub last_frame_age_ms: u128,
}

impl Default for FeedbackSnapshot {
    fn default() -> Self {
        Self {
            motor: Motor::Rl,
            actual_velocity: 0,
            voltage: 0,
            current: 0,
            target_speed: 0,
            positive_torque: 0.0,
            status: StatusWord::default(),
            control: ControlWord::default(),
            rf_ack: false,
            legacy_rf_ack: false,
            status_text: "idle",
            connected: false,
            last_frame_age_ms: u128::MAX,
        }
    }
}

#[derive(Debug, Clone)]
pub enum WorkerCommand {
    AskHv,
    StartSwitching,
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
    switching_requested: bool,
    torque: f32,
    speed: i16,
}

impl Default for Demand {
    fn default() -> Self {
        Self {
            hv_requested: false,
            switching_requested: false,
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
    status: StatusWord,
    rf_ack: bool,
    legacy_rf_ack: bool,
    last_frame_at: Option<Instant>,
}

pub fn spawn_worker(
    can_interface: String,
    motor: Motor,
    commands: Receiver<WorkerCommand>,
    updates: Sender<WorkerUpdate>,
) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        if let Err(error) = run_worker(can_interface, motor, commands, &updates) {
            let _ = updates.send(WorkerUpdate::Error(format!("{error:#}")));
        }
    })
}

fn run_worker(
    can_interface: String,
    motor: Motor,
    commands: Receiver<WorkerCommand>,
    updates: &Sender<WorkerUpdate>,
) -> Result<()> {
    let socket = CanSocket::open(&can_interface)
        .with_context(|| format!("open CAN interface {can_interface}"))?;
    socket
        .set_nonblocking(true)
        .with_context(|| format!("set {can_interface} nonblocking"))?;

    let mut feedback = RuntimeFeedback::default();
    let mut demand = Demand::default();
    let mut impulse = None;
    let mut next_loop = Instant::now();
    let mut last_ui_push = Instant::now() - UI_PERIOD;

    loop {
        while let Ok(command) = commands.try_recv() {
            match command {
                WorkerCommand::AskHv => {
                    demand.hv_requested = true;
                    demand.switching_requested = false;
                }
                WorkerCommand::StartSwitching => {
                    demand.hv_requested = true;
                    demand.switching_requested = true;
                }
                WorkerCommand::StopAll => {
                    demand = Demand::default();
                    impulse = None;
                }
                WorkerCommand::SetTorque(torque) => {
                    demand.torque = torque.max(0.0);
                }
                WorkerCommand::SetSpeed(speed) => {
                    demand.speed = speed.max(0);
                }
                WorkerCommand::TriggerImpulse {
                    torque,
                    speed,
                    duration,
                } => {
                    demand.hv_requested = true;
                    demand.switching_requested = true;
                    impulse = Some(Impulse {
                        torque: torque.max(0.0),
                        speed: speed.max(0),
                        until: Instant::now() + duration,
                    });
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

        read_feedback_frames(&socket, motor, &mut feedback)?;
        let rf_ready = feedback.rf_ack || feedback.legacy_rf_ack;
        let hv_ready = feedback.status.hv_on_ack || feedback.status.hv_on;

        let control = derive_control_word(demand, rf_ready);
        let active_speed = if control.enable { demand.speed } else { 0 };
        let active_torque = if control.enable { demand.torque } else { 0.0 };

        send_motor_command(&socket, motor, control, active_speed, active_torque)?;
        send_rf_messages(&socket, demand.switching_requested)?;

        if last_ui_push.elapsed() >= UI_PERIOD {
            last_ui_push = Instant::now();

            let status_text = if feedback.status.error {
                "inverter error"
            } else if demand.switching_requested && control.enable {
                "switching enabled"
            } else if demand.switching_requested && !rf_ready {
                "waiting for rf ack"
            } else if (demand.hv_requested || demand.switching_requested) && !hv_ready {
                "waiting for precharge"
            } else if demand.hv_requested && hv_ready {
                "dc high"
            } else if feedback.status.warning {
                "warning"
            } else {
                "idle"
            };

            let snapshot = FeedbackSnapshot {
                motor,
                actual_velocity: feedback.actual_velocity,
                voltage: feedback.voltage,
                current: feedback.current,
                target_speed: active_speed,
                positive_torque: active_torque,
                status: feedback.status,
                control,
                rf_ack: feedback.rf_ack,
                legacy_rf_ack: feedback.legacy_rf_ack,
                status_text,
                connected: feedback.last_frame_at.is_some(),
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

    Ok(())
}

fn derive_control_word(demand: Demand, rf_ready: bool) -> ControlWord {
    let mut control = ControlWord::default();

    if demand.hv_requested || demand.switching_requested {
        control.dc_on = true;
    }

    if demand.switching_requested {
        control.inverter_on = true;
        control.enable = rf_ready;
    }

    control
}

fn read_feedback_frames(
    socket: &CanSocket,
    motor: Motor,
    feedback: &mut RuntimeFeedback,
) -> Result<()> {
    loop {
        match socket.read_frame() {
            Ok(frame) => {
                let raw_id = frame.raw_id();
                if raw_id == motor.feedback_1_id() {
                    decode_feedback_1(motor, &frame, feedback);
                    feedback.last_frame_at = Some(Instant::now());
                } else if raw_id == motor.feedback_2_id() {
                    feedback.last_frame_at = Some(Instant::now());
                } else if raw_id == bindings::CAN2_CAN_ID_RF_ACK {
                    feedback.rf_ack = decode_new_rf_ack(&frame);
                } else if raw_id == LEGACY_RF_ACK_ID {
                    feedback.legacy_rf_ack =
                        frame.data().first().copied().unwrap_or_default() & 0x1 != 0;
                }
            }
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => break,
            Err(error) => return Err(error).context("read CAN frame"),
        }
    }

    Ok(())
}

fn send_motor_command(
    socket: &CanSocket,
    motor: Motor,
    control: ControlWord,
    speed: i16,
    torque: f32,
) -> Result<()> {
    let payload = encode_motor_frame(motor, control, speed, torque);
    write_frame(socket, motor.send_id(), &payload).context("send inverter command")
}

fn send_rf_messages(socket: &CanSocket, rf_on: bool) -> Result<()> {
    let payload = encode_new_rf_frame(rf_on);
    write_frame(socket, bindings::CAN2_CAN_ID_RF, &payload).context("send new RF frame")?;

    let mut legacy = [0_u8; LEGACY_RF_DLC];
    legacy[0] = 0x01 | ((rf_on as u8) << 2);
    write_frame(socket, LEGACY_RF_ID, &legacy).context("send legacy RF frame")
}

fn write_frame(socket: &CanSocket, id: u32, payload: &[u8]) -> Result<()> {
    let frame = CanFrame::from_raw_id(id, payload).context("build CAN frame")?;
    socket.write_frame(&frame).context("write CAN frame")
}

fn encode_motor_frame(motor: Motor, control: ControlWord, speed: i16, torque: f32) -> [u8; 8] {
    match motor {
        Motor::Fl => {
            let mut obj = bindings::can_0x189_VCUInvFL_obj_t { payload: 0 };
            unsafe {
                bindings::encode_can_0x189_AMK_bInverterOn(&mut obj, control.inverter_on as u8);
                bindings::encode_can_0x189_AMK_bDcOn(&mut obj, control.dc_on as u8);
                bindings::encode_can_0x189_AMK_bEnable(&mut obj, control.enable as u8);
                bindings::encode_can_0x189_AMK_bErrorReset(&mut obj, control.error_reset as u8);
                bindings::encode_can_0x189_TargetVel(&mut obj, speed);
                bindings::encode_can_0x189_PosTorq(&mut obj, torque as f64);
                bindings::encode_can_0x189_NegTorq(&mut obj, 0.0);
            }
            obj.payload.to_le_bytes()
        }
        Motor::Fr => {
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
        Motor::Rl => {
            let mut obj = bindings::can_0x185_VCUInvRL_obj_t { payload: 0 };
            unsafe {
                bindings::encode_can_0x185_AMK_bInverterOn(&mut obj, control.inverter_on as u8);
                bindings::encode_can_0x185_AMK_bDcOn(&mut obj, control.dc_on as u8);
                bindings::encode_can_0x185_AMK_bEnable(&mut obj, control.enable as u8);
                bindings::encode_can_0x185_AMK_bErrorReset(&mut obj, control.error_reset as u8);
                bindings::encode_can_0x185_TargetVel(&mut obj, speed);
                bindings::encode_can_0x185_PosTorq(&mut obj, torque as f64);
                bindings::encode_can_0x185_NegTorq(&mut obj, 0.0);
            }
            obj.payload.to_le_bytes()
        }
        Motor::Rr => {
            let mut obj = bindings::can_0x184_VCUInvRR_obj_t { payload: 0 };
            unsafe {
                bindings::encode_can_0x184_AMK_bInverterOn(&mut obj, control.inverter_on as u8);
                bindings::encode_can_0x184_AMK_bDcOn(&mut obj, control.dc_on as u8);
                bindings::encode_can_0x184_AMK_bEnable(&mut obj, control.enable as u8);
                bindings::encode_can_0x184_AMK_bErrorReset(&mut obj, control.error_reset as u8);
                bindings::encode_can_0x184_TargetVel(&mut obj, speed);
                bindings::encode_can_0x184_PosTorq(&mut obj, torque as f64);
                bindings::encode_can_0x184_NegTorq(&mut obj, 0.0);
            }
            obj.payload.to_le_bytes()
        }
    }
}

fn decode_feedback_1(motor: Motor, frame: &CanFrame, feedback: &mut RuntimeFeedback) {
    let payload = payload_from_frame(frame);

    match motor {
        Motor::Fl => {
            let mut obj = bindings::can_0x288_InverterFL1_obj_t { payload };
            unsafe {
                feedback.actual_velocity =
                    decode_i16(bindings::decode_can_0x288_ActualVelocity, &mut obj);
                feedback.current = decode_i16(bindings::decode_can_0x288_MagCurr, &mut obj);
                feedback.voltage = decode_i16(bindings::decode_can_0x288_Voltage, &mut obj);
                feedback.status = StatusWord {
                    system_ready: decode_bool(bindings::decode_can_0x288_SystemReady, &mut obj),
                    error: decode_bool(bindings::decode_can_0x288_Error, &mut obj),
                    warning: decode_bool(bindings::decode_can_0x288_Warning, &mut obj),
                    hv_on_ack: decode_bool(bindings::decode_can_0x288_HVOnAck, &mut obj),
                    hv_on: decode_bool(bindings::decode_can_0x288_HVOn, &mut obj),
                    inverter_on_ack: decode_bool(
                        bindings::decode_can_0x288_InverterOnAck,
                        &mut obj,
                    ),
                    inverter_on: decode_bool(bindings::decode_can_0x288_InverterOn, &mut obj),
                    derating: decode_bool(bindings::decode_can_0x288_Derating, &mut obj),
                };
            }
        }
        Motor::Fr => {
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
                    inverter_on_ack: decode_bool(
                        bindings::decode_can_0x287_InverterOnAck,
                        &mut obj,
                    ),
                    inverter_on: decode_bool(bindings::decode_can_0x287_InverterOn, &mut obj),
                    derating: decode_bool(bindings::decode_can_0x287_Derating, &mut obj),
                };
            }
        }
        Motor::Rl => {
            let mut obj = bindings::can_0x284_InverterRL1_obj_t { payload };
            unsafe {
                feedback.actual_velocity =
                    decode_i16(bindings::decode_can_0x284_ActualVelocity, &mut obj);
                feedback.current = decode_i16(bindings::decode_can_0x284_MagCurr, &mut obj);
                feedback.voltage = decode_i16(bindings::decode_can_0x284_Voltage, &mut obj);
                feedback.status = StatusWord {
                    system_ready: decode_bool(bindings::decode_can_0x284_SystemReady, &mut obj),
                    error: decode_bool(bindings::decode_can_0x284_Error, &mut obj),
                    warning: decode_bool(bindings::decode_can_0x284_Warning, &mut obj),
                    hv_on_ack: decode_bool(bindings::decode_can_0x284_HVOnAck, &mut obj),
                    hv_on: decode_bool(bindings::decode_can_0x284_HVOn, &mut obj),
                    inverter_on_ack: decode_bool(
                        bindings::decode_can_0x284_InverterOnAck,
                        &mut obj,
                    ),
                    inverter_on: decode_bool(bindings::decode_can_0x284_InverterOn, &mut obj),
                    derating: decode_bool(bindings::decode_can_0x284_Derating, &mut obj),
                };
            }
        }
        Motor::Rr => {
            let mut obj = bindings::can_0x283_InverterRR1_obj_t { payload };
            unsafe {
                feedback.actual_velocity =
                    decode_i16(bindings::decode_can_0x283_ActualVelocity, &mut obj);
                feedback.current = decode_i16(bindings::decode_can_0x283_MagCurr, &mut obj);
                feedback.voltage = decode_i16(bindings::decode_can_0x283_Voltage, &mut obj);
                feedback.status = StatusWord {
                    system_ready: decode_bool(bindings::decode_can_0x283_SystemReady, &mut obj),
                    error: decode_bool(bindings::decode_can_0x283_Error, &mut obj),
                    warning: decode_bool(bindings::decode_can_0x283_Warning, &mut obj),
                    hv_on_ack: decode_bool(bindings::decode_can_0x283_HVOnAck, &mut obj),
                    hv_on: decode_bool(bindings::decode_can_0x283_HVOn, &mut obj),
                    inverter_on_ack: decode_bool(
                        bindings::decode_can_0x283_InverterOnAck,
                        &mut obj,
                    ),
                    inverter_on: decode_bool(bindings::decode_can_0x283_InverterOn, &mut obj),
                    derating: decode_bool(bindings::decode_can_0x283_Derating, &mut obj),
                };
            }
        }
    }
}

fn encode_new_rf_frame(rf_on: bool) -> [u8; 1] {
    let mut obj = bindings::can2_can_RF_obj_t { payload: 0 };
    unsafe {
        bindings::can2_encode_can2_can_RF_Status(&mut obj, rf_on as u8);
    }
    [obj.payload as u8]
}

fn decode_new_rf_ack(frame: &CanFrame) -> bool {
    let payload = payload_from_frame(frame);
    let mut obj = bindings::can2_can_RF_ack_obj_t { payload };
    unsafe { decode_bool(bindings::can2_decode_can2_can_RF_ack_Status, &mut obj) }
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

fn payload_from_frame(frame: &CanFrame) -> u64 {
    let mut bytes = [0_u8; 8];
    let data = frame.data();
    let len = data.len().min(bytes.len());
    bytes[..len].copy_from_slice(&data[..len]);
    u64::from_le_bytes(bytes)
}
