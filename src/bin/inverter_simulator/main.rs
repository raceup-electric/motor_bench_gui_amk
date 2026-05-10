#[path = "../../bindings.rs"]
mod bindings;
#[allow(dead_code)]
#[path = "../../config.rs"]
mod config;

use std::io;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use clap::Parser;
use crossbeam_channel::{Receiver, Sender};
use iced::widget::{button, checkbox, column, container, row, text, text_input};
use iced::{application, time, Element, Length, Settings, Subscription, Task, Theme};
use socketcan::{CanFrame, CanSocket, EmbeddedFrame, Frame, Socket};

const UI_PERIOD: Duration = Duration::from_millis(50);
const TX_PERIOD: Duration = Duration::from_millis(20);
const RECONNECT_INTERVAL: Duration =
    Duration::from_millis(config::CAN_RECONNECT_INTERVAL_MS);

#[derive(Parser, Debug, Clone)]
#[command(author, version, about = "GUI simulator for inverter FR1/FR2 CAN frames")]
struct Cli {
    #[arg(short, long)]
    can: Option<String>,
    #[arg(index = 1)]
    can_positional: Option<String>,
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let can_name = cli
        .can
        .or(cli.can_positional)
        .unwrap_or_else(|| "can0".to_string());

    application(
        |app: &App| format!("Inverter Simulator FR [{}]", app.can_interface),
        update,
        view,
    )
    .theme(|_| Theme::Dark)
    .subscription(subscription)
    .settings(Settings::default())
    .run_with(move || (App::new(can_name), Task::none()))
    .map_err(Into::into)
}

#[derive(Debug, Clone)]
struct SimState {
    send_enabled: bool,
    actual_velocity: i16,
    mag_current: i16,
    voltage: i16,
    system_ready: bool,
    error: bool,
    warning: bool,
    hv_on_ack: bool,
    hv_on: bool,
    inverter_on_ack: bool,
    inverter_on: bool,
    derating: bool,
    temp_motor: f64,
    temp_inv: f64,
    temp_igbt: f64,
    error_info: u16,
}

impl Default for SimState {
    fn default() -> Self {
        Self {
            send_enabled: true,
            actual_velocity: 0,
            mag_current: 0,
            voltage: 0,
            system_ready: false,
            error: false,
            warning: false,
            hv_on_ack: false,
            hv_on: false,
            inverter_on_ack: false,
            inverter_on: false,
            derating: false,
            temp_motor: 25.0,
            temp_inv: 25.0,
            temp_igbt: 25.0,
            error_info: 0,
        }
    }
}

#[derive(Debug, Clone, Default)]
struct CommandSnapshot {
    dc_on: bool,
    inverter_on: bool,
    enable: bool,
    error_reset: bool,
    target_velocity: i16,
    positive_torque: f64,
    negative_torque: f64,
}

#[derive(Debug, Clone)]
enum WorkerCommand {
    SetState(SimState),
}

#[derive(Debug, Clone)]
enum WorkerUpdate {
    Command(CommandSnapshot),
    Status(String),
    Error(String),
}

struct App {
    can_interface: String,
    worker_tx: Sender<WorkerCommand>,
    worker_rx: Receiver<WorkerUpdate>,
    sim: SimState,
    last_command: CommandSnapshot,
    status_text: String,
    error_text: Option<String>,
    actual_velocity_input: String,
    mag_current_input: String,
    voltage_input: String,
    temp_motor_input: String,
    temp_inv_input: String,
    temp_igbt_input: String,
    error_info_input: String,
}

#[derive(Debug, Clone)]
enum Message {
    Tick,
    SendEnabled(bool),
    ActualVelocityChanged(String),
    MagCurrentChanged(String),
    VoltageChanged(String),
    SystemReadyChanged(bool),
    ErrorChanged(bool),
    WarningChanged(bool),
    HvOnAckChanged(bool),
    HvOnChanged(bool),
    InverterOnAckChanged(bool),
    InverterOnChanged(bool),
    DeratingChanged(bool),
    TempMotorChanged(String),
    TempInvChanged(String),
    TempIgbtChanged(String),
    ErrorInfoChanged(String),
    PresetOff,
    PresetHv,
    PresetRf,
}

impl App {
    fn new(can_interface: String) -> Self {
        let (worker_tx, command_rx) = crossbeam_channel::unbounded();
        let (update_tx, worker_rx) = crossbeam_channel::unbounded();
        let worker_can_interface = can_interface.clone();
        std::thread::spawn(move || run_worker(worker_can_interface, command_rx, update_tx));

        let sim = SimState::default();

        Self {
            can_interface,
            worker_tx,
            worker_rx,
            sim: sim.clone(),
            last_command: CommandSnapshot::default(),
            status_text: "starting".to_string(),
            error_text: None,
            actual_velocity_input: sim.actual_velocity.to_string(),
            mag_current_input: sim.mag_current.to_string(),
            voltage_input: sim.voltage.to_string(),
            temp_motor_input: format!("{:.1}", sim.temp_motor),
            temp_inv_input: format!("{:.1}", sim.temp_inv),
            temp_igbt_input: format!("{:.1}", sim.temp_igbt),
            error_info_input: sim.error_info.to_string(),
        }
    }

    fn sync_worker(&mut self) {
        let _ = self.worker_tx.send(WorkerCommand::SetState(self.sim.clone()));
    }

    fn drain_updates(&mut self) {
        while let Ok(update) = self.worker_rx.try_recv() {
            match update {
                WorkerUpdate::Command(command) => self.last_command = command,
                WorkerUpdate::Status(status) => {
                    self.status_text = status;
                    self.error_text = None;
                }
                WorkerUpdate::Error(message) => self.error_text = Some(message),
            }
        }
    }
}

fn update(app: &mut App, message: Message) -> Task<Message> {
    match message {
        Message::Tick => app.drain_updates(),
        Message::SendEnabled(value) => {
            app.sim.send_enabled = value;
            app.sync_worker();
        }
        Message::ActualVelocityChanged(value) => {
            app.actual_velocity_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.actual_velocity = parsed;
                app.sync_worker();
            }
        }
        Message::MagCurrentChanged(value) => {
            app.mag_current_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.mag_current = parsed;
                app.sync_worker();
            }
        }
        Message::VoltageChanged(value) => {
            app.voltage_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.voltage = parsed;
                app.sync_worker();
            }
        }
        Message::SystemReadyChanged(value) => {
            app.sim.system_ready = value;
            app.sync_worker();
        }
        Message::ErrorChanged(value) => {
            app.sim.error = value;
            app.sync_worker();
        }
        Message::WarningChanged(value) => {
            app.sim.warning = value;
            app.sync_worker();
        }
        Message::HvOnAckChanged(value) => {
            app.sim.hv_on_ack = value;
            app.sync_worker();
        }
        Message::HvOnChanged(value) => {
            app.sim.hv_on = value;
            app.sync_worker();
        }
        Message::InverterOnAckChanged(value) => {
            app.sim.inverter_on_ack = value;
            app.sync_worker();
        }
        Message::InverterOnChanged(value) => {
            app.sim.inverter_on = value;
            app.sync_worker();
        }
        Message::DeratingChanged(value) => {
            app.sim.derating = value;
            app.sync_worker();
        }
        Message::TempMotorChanged(value) => {
            app.temp_motor_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.temp_motor = parsed;
                app.sync_worker();
            }
        }
        Message::TempInvChanged(value) => {
            app.temp_inv_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.temp_inv = parsed;
                app.sync_worker();
            }
        }
        Message::TempIgbtChanged(value) => {
            app.temp_igbt_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.temp_igbt = parsed;
                app.sync_worker();
            }
        }
        Message::ErrorInfoChanged(value) => {
            app.error_info_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.error_info = parsed;
                app.sync_worker();
            }
        }
        Message::PresetOff => {
            app.sim = SimState::default();
            app.sim.system_ready = true;
            refresh_inputs(app);
            app.sync_worker();
        }
        Message::PresetHv => {
            app.sim.send_enabled = true;
            app.sim.voltage = 600;
            app.sim.system_ready = true;
            app.sim.error = false;
            app.sim.warning = false;
            app.sim.hv_on_ack = true;
            app.sim.hv_on = true;
            app.sim.inverter_on_ack = false;
            app.sim.inverter_on = false;
            app.sim.derating = false;
            app.sim.error_info = 0;
            refresh_inputs(app);
            app.sync_worker();
        }
        Message::PresetRf => {
            app.sim.send_enabled = true;
            app.sim.voltage = 600;
            app.sim.system_ready = true;
            app.sim.error = false;
            app.sim.warning = false;
            app.sim.hv_on_ack = true;
            app.sim.hv_on = true;
            app.sim.inverter_on_ack = true;
            app.sim.inverter_on = true;
            app.sim.derating = false;
            app.sim.error_info = 0;
            refresh_inputs(app);
            app.sync_worker();
        }
    }

    Task::none()
}

fn subscription(_app: &App) -> Subscription<Message> {
    time::every(UI_PERIOD).map(|_| Message::Tick)
}

fn view(app: &App) -> Element<'_, Message> {
    let controls = column![
        row![
            checkbox("Send FR1/FR2 frames", app.sim.send_enabled).on_toggle(Message::SendEnabled),
            button("Preset Off").on_press(Message::PresetOff),
            button("Preset HV").on_press(Message::PresetHv),
            button("Preset RF").on_press(Message::PresetRf),
        ]
        .spacing(12),
        text(format!("Worker status: {}", app.status_text)),
    ]
    .spacing(12);

    let fr1_numeric = column![
        text("Inverter FR1").size(20),
        labeled_input("Actual Velocity", &app.actual_velocity_input, Message::ActualVelocityChanged),
        labeled_input("Mag Current", &app.mag_current_input, Message::MagCurrentChanged),
        labeled_input("Voltage", &app.voltage_input, Message::VoltageChanged),
    ]
    .spacing(10)
    .width(Length::Fill);

    let fr1_flags = column![
        text("FR1 Flags").size(20),
        checkbox("System Ready", app.sim.system_ready).on_toggle(Message::SystemReadyChanged),
        checkbox("Error", app.sim.error).on_toggle(Message::ErrorChanged),
        checkbox("Warning", app.sim.warning).on_toggle(Message::WarningChanged),
        checkbox("HV On Ack", app.sim.hv_on_ack).on_toggle(Message::HvOnAckChanged),
        checkbox("HV On", app.sim.hv_on).on_toggle(Message::HvOnChanged),
        checkbox("Inverter On Ack", app.sim.inverter_on_ack).on_toggle(Message::InverterOnAckChanged),
        checkbox("Inverter On", app.sim.inverter_on).on_toggle(Message::InverterOnChanged),
        checkbox("Derating", app.sim.derating).on_toggle(Message::DeratingChanged),
    ]
    .spacing(8)
    .width(Length::Fill);

    let fr2 = column![
        text("Inverter FR2").size(20),
        labeled_input("Temp Motor", &app.temp_motor_input, Message::TempMotorChanged),
        labeled_input("Temp Inv", &app.temp_inv_input, Message::TempInvChanged),
        labeled_input("Temp IGBT", &app.temp_igbt_input, Message::TempIgbtChanged),
        labeled_input("Error Info", &app.error_info_input, Message::ErrorInfoChanged),
    ]
    .spacing(10)
    .width(Length::Fill);

    let command_panel = column![
        text("Last Received Command 0x188").size(20),
        text(format!("DC On: {}", yes_no(app.last_command.dc_on))),
        text(format!("Inverter On: {}", yes_no(app.last_command.inverter_on))),
        text(format!("Enable: {}", yes_no(app.last_command.enable))),
        text(format!("Error Reset: {}", yes_no(app.last_command.error_reset))),
        text(format!("Target Velocity: {}", app.last_command.target_velocity)),
        text(format!("Positive Torque: {:.2}", app.last_command.positive_torque)),
        text(format!("Negative Torque: {:.2}", app.last_command.negative_torque)),
    ]
    .spacing(8)
    .width(Length::Fill);

    let error = match &app.error_text {
        Some(message) => text(message.clone()),
        None => text(""),
    };

    let content = column![
        controls,
        row![container(fr1_numeric).padding(12), container(fr1_flags).padding(12)]
            .spacing(12),
        row![container(fr2).padding(12), container(command_panel).padding(12)]
            .spacing(12),
        error,
    ]
    .spacing(16)
    .padding(20)
    .max_width(1400);

    container(content)
        .width(Length::Fill)
        .height(Length::Fill)
        .center_x(Length::Fill)
        .into()
}

fn labeled_input<'a>(
    label: &'a str,
    value: &'a str,
    on_input: fn(String) -> Message,
) -> Element<'a, Message> {
    column![text(label), text_input(label, value).on_input(on_input)]
        .spacing(4)
        .into()
}

fn yes_no(value: bool) -> &'static str {
    if value { "on" } else { "off" }
}

fn refresh_inputs(app: &mut App) {
    app.actual_velocity_input = app.sim.actual_velocity.to_string();
    app.mag_current_input = app.sim.mag_current.to_string();
    app.voltage_input = app.sim.voltage.to_string();
    app.temp_motor_input = format!("{:.1}", app.sim.temp_motor);
    app.temp_inv_input = format!("{:.1}", app.sim.temp_inv);
    app.temp_igbt_input = format!("{:.1}", app.sim.temp_igbt);
    app.error_info_input = app.sim.error_info.to_string();
}

fn run_worker(
    can_interface: String,
    commands: Receiver<WorkerCommand>,
    updates: Sender<WorkerUpdate>,
) {
    let mut state = SimState::default();
    let mut socket = None;
    let mut next_reconnect = Instant::now();
    let mut next_tx = Instant::now();
    let mut last_error = None;
    let mut last_command = CommandSnapshot::default();

    loop {
        while let Ok(command) = commands.try_recv() {
            match command {
                WorkerCommand::SetState(next) => state = next,
            }
        }

        if socket.is_none() && Instant::now() >= next_reconnect {
            match open_socket(&can_interface) {
                Ok(next_socket) => {
                    socket = Some(next_socket);
                    last_error = None;
                    let _ = updates.send(WorkerUpdate::Status("connected".to_string()));
                }
                Err(error) => {
                    report_error_once(
                        &updates,
                        &mut last_error,
                        format!("open CAN interface {can_interface}: {error:#}"),
                    );
                    next_reconnect = Instant::now() + RECONNECT_INTERVAL;
                }
            }
        }

        let mut socket_failed = false;

        if let Some(active_socket) = socket.as_ref() {
            if state.send_enabled && Instant::now() >= next_tx {
                if let Err(error) = send_feedback_frames(active_socket, &state) {
                    report_error_once(&updates, &mut last_error, format!("send frames: {error:#}"));
                    socket_failed = true;
                }
                next_tx = Instant::now() + TX_PERIOD;
            }

            if !socket_failed {
                if let Err(error) =
                    read_command_frames(active_socket, &mut last_command, &updates)
                {
                    report_error_once(
                        &updates,
                        &mut last_error,
                        format!("read command frame: {error:#}"),
                    );
                    socket_failed = true;
                }
            }
        }

        if socket_failed {
            socket = None;
            next_reconnect = Instant::now() + RECONNECT_INTERVAL;
        }

        std::thread::sleep(Duration::from_millis(10));
    }
}

fn open_socket(can_interface: &str) -> Result<CanSocket> {
    let socket = CanSocket::open(can_interface)
        .with_context(|| format!("open CAN interface {can_interface}"))?;
    socket
        .set_nonblocking(true)
        .with_context(|| format!("set {can_interface} nonblocking"))?;
    Ok(socket)
}

fn send_feedback_frames(socket: &CanSocket, state: &SimState) -> Result<()> {
    let mut fr1 = bindings::can_0x287_InverterFR1_obj_t { payload: 0 };
    let mut fr2 = bindings::can_0x289_InverterFR2_obj_t { payload: 0 };

    unsafe {
        bindings::encode_can_0x287_ActualVelocity(&mut fr1, state.actual_velocity);
        bindings::encode_can_0x287_MagCurr(&mut fr1, state.mag_current);
        bindings::encode_can_0x287_Voltage(&mut fr1, state.voltage);
        bindings::encode_can_0x287_SystemReady(&mut fr1, state.system_ready as u8);
        bindings::encode_can_0x287_Error(&mut fr1, state.error as u8);
        bindings::encode_can_0x287_Warning(&mut fr1, state.warning as u8);
        bindings::encode_can_0x287_HVOnAck(&mut fr1, state.hv_on_ack as u8);
        bindings::encode_can_0x287_HVOn(&mut fr1, state.hv_on as u8);
        bindings::encode_can_0x287_InverterOnAck(&mut fr1, state.inverter_on_ack as u8);
        bindings::encode_can_0x287_InverterOn(&mut fr1, state.inverter_on as u8);
        bindings::encode_can_0x287_Derating(&mut fr1, state.derating as u8);

        bindings::encode_can_0x289_TempMotor(&mut fr2, state.temp_motor);
        bindings::encode_can_0x289_TempInv(&mut fr2, state.temp_inv);
        bindings::encode_can_0x289_TempIGBT(&mut fr2, state.temp_igbt);
        bindings::encode_can_0x289_ErrorInfo(&mut fr2, state.error_info);
    }

    write_frame(socket, config::FR_FEEDBACK_1_CAN_ID, &fr1.payload.to_le_bytes())?;
    write_frame(socket, config::FR_FEEDBACK_2_CAN_ID, &fr2.payload.to_le_bytes())
}

fn read_command_frames(
    socket: &CanSocket,
    last_command: &mut CommandSnapshot,
    updates: &Sender<WorkerUpdate>,
) -> Result<()> {
    loop {
        match socket.read_frame() {
            Ok(frame) => {
                if frame.raw_id() == config::FR_COMMAND_CAN_ID {
                    let payload = payload_from_frame(&frame);
                    let mut obj = bindings::can_0x188_VCUInvFR_obj_t { payload };
                    unsafe {
                        last_command.dc_on =
                            decode_bool(bindings::decode_can_0x188_AMK_bDcOn, &mut obj);
                        last_command.inverter_on =
                            decode_bool(bindings::decode_can_0x188_AMK_bInverterOn, &mut obj);
                        last_command.enable =
                            decode_bool(bindings::decode_can_0x188_AMK_bEnable, &mut obj);
                        last_command.error_reset =
                            decode_bool(bindings::decode_can_0x188_AMK_bErrorReset, &mut obj);
                        last_command.target_velocity =
                            decode_i16(bindings::decode_can_0x188_TargetVel, &mut obj);
                        last_command.positive_torque =
                            decode_f64(bindings::decode_can_0x188_PosTorq, &mut obj);
                        last_command.negative_torque =
                            decode_f64(bindings::decode_can_0x188_NegTorq, &mut obj);
                    }
                    let _ = updates.send(WorkerUpdate::Command(last_command.clone()));
                }
            }
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => break,
            Err(error) => return Err(error).context("read CAN frame"),
        }
    }

    Ok(())
}

fn write_frame(socket: &CanSocket, id: u32, payload: &[u8]) -> Result<()> {
    let frame = CanFrame::from_raw_id(id, payload).context("build CAN frame")?;
    socket.write_frame(&frame).context("write CAN frame")
}

fn payload_from_frame(frame: &CanFrame) -> u64 {
    let mut bytes = [0_u8; 8];
    let data = frame.data();
    let len = data.len().min(bytes.len());
    bytes[..len].copy_from_slice(&data[..len]);
    u64::from_le_bytes(bytes)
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

unsafe fn decode_f64<T>(decoder: unsafe extern "C" fn(*mut T, *mut f64), obj: &mut T) -> f64 {
    let mut value = 0_f64;
    unsafe {
        decoder(obj, &mut value);
    }
    value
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
