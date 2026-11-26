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
const RECONNECT_INTERVAL: Duration = Duration::from_millis(config::CAN_RECONNECT_INTERVAL_MS);

#[derive(Parser, Debug, Clone)]
#[command(
    author,
    version,
    about = "GUI simulator for experimental inverter CAN frames"
)]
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
        |app: &App| {
            format!(
                "Inverter Simulator {} [{}]",
                config::CONTROLLED_INVERTER.label(),
                app.can_interface
            )
        },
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
    actual_torque: f32,
    id: i16,
    iq: i16,
    isd: i32,
    isq: i32,
    actual_power: i32,
    kt: f32,
    voltage: i16,
    system_ready: bool,
    error: bool,
    warning: bool,
    hv_on_ack: bool,
    hv_on: bool,
    inverter_on_ack: bool,
    inverter_on: bool,
    derating: bool,
    temp_motor: f32,
    temp_inv: f32,
    temp_igbt: f32,
    conv_peak_current: f32,
    nominal_torque: f32,
    error_code: u16,
    error_info1: u16,
    error_info2: u16,
    error_info3: u16,
}

impl Default for SimState {
    fn default() -> Self {
        Self {
            send_enabled: true,
            actual_velocity: 0,
            actual_torque: 0.0,
            id: 0,
            iq: 0,
            isd: 0,
            isq: 0,
            actual_power: 0,
            kt: 0.0,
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
            conv_peak_current: 0.0,
            nominal_torque: 0.0,
            error_code: 0,
            error_info1: 0,
            error_info2: 0,
            error_info3: 0,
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
    positive_torque: f32,
    negative_torque: f32,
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
    actual_torque_input: String,
    id_input: String,
    iq_input: String,
    isd_input: String,
    isq_input: String,
    actual_power_input: String,
    kt_input: String,
    voltage_input: String,
    temp_motor_input: String,
    temp_inv_input: String,
    temp_igbt_input: String,
    conv_peak_current_input: String,
    nominal_torque_input: String,
    error_code_input: String,
    error_info1_input: String,
    error_info2_input: String,
    error_info3_input: String,
}

#[derive(Debug, Clone)]
enum Message {
    Tick,
    SendEnabled(bool),
    ActualVelocityChanged(String),
    ActualTorqueChanged(String),
    IdChanged(String),
    IqChanged(String),
    IsdChanged(String),
    IsqChanged(String),
    ActualPowerChanged(String),
    KtChanged(String),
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
    ConvPeakCurrentChanged(String),
    NominalTorqueChanged(String),
    ErrorCodeChanged(String),
    ErrorInfo1Changed(String),
    ErrorInfo2Changed(String),
    ErrorInfo3Changed(String),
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
            actual_torque_input: sim.actual_torque.to_string(),
            id_input: sim.id.to_string(),
            iq_input: sim.iq.to_string(),
            isd_input: sim.isd.to_string(),
            isq_input: sim.isq.to_string(),
            actual_power_input: sim.actual_power.to_string(),
            kt_input: sim.kt.to_string(),
            voltage_input: sim.voltage.to_string(),
            temp_motor_input: sim.temp_motor.to_string(),
            temp_inv_input: sim.temp_inv.to_string(),
            temp_igbt_input: sim.temp_igbt.to_string(),
            conv_peak_current_input: sim.conv_peak_current.to_string(),
            nominal_torque_input: sim.nominal_torque.to_string(),
            error_code_input: sim.error_code.to_string(),
            error_info1_input: sim.error_info1.to_string(),
            error_info2_input: sim.error_info2.to_string(),
            error_info3_input: sim.error_info3.to_string(),
        }
    }

    fn sync_worker(&mut self) {
        let _ = self
            .worker_tx
            .send(WorkerCommand::SetState(self.sim.clone()));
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
        Message::ActualTorqueChanged(value) => {
            app.actual_torque_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.actual_torque = parsed;
                app.sync_worker();
            }
        }
        Message::IdChanged(value) => {
            app.id_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.id = parsed;
                app.sync_worker();
            }
        }
        Message::IqChanged(value) => {
            app.iq_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.iq = parsed;
                app.sync_worker();
            }
        }
        Message::IsdChanged(value) => {
            app.isd_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.isd = parsed;
                app.sync_worker();
            }
        }
        Message::IsqChanged(value) => {
            app.isq_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.isq = parsed;
                app.sync_worker();
            }
        }
        Message::ActualPowerChanged(value) => {
            app.actual_power_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.actual_power = parsed;
                app.sync_worker();
            }
        }
        Message::KtChanged(value) => {
            app.kt_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.kt = parsed;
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
        Message::ConvPeakCurrentChanged(value) => {
            app.conv_peak_current_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.conv_peak_current = parsed;
                app.sync_worker();
            }
        }
        Message::NominalTorqueChanged(value) => {
            app.nominal_torque_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.nominal_torque = parsed;
                app.sync_worker();
            }
        }
        Message::ErrorCodeChanged(value) => {
            app.error_code_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.error_code = parsed;
                app.sync_worker();
            }
        }
        Message::ErrorInfo1Changed(value) => {
            app.error_info1_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.error_info1 = parsed;
                app.sync_worker();
            }
        }
        Message::ErrorInfo2Changed(value) => {
            app.error_info2_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.error_info2 = parsed;
                app.sync_worker();
            }
        }
        Message::ErrorInfo3Changed(value) => {
            app.error_info3_input = value.clone();
            if let Ok(parsed) = value.parse() {
                app.sim.error_info3 = parsed;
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
            app.sim.error_code = 0;
            app.sim.error_info1 = 0;
            app.sim.error_info2 = 0;
            app.sim.error_info3 = 0;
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
            app.sim.error_code = 0;
            app.sim.error_info1 = 0;
            app.sim.error_info2 = 0;
            app.sim.error_info3 = 0;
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
            checkbox("Send feedback frames", app.sim.send_enabled).on_toggle(Message::SendEnabled),
            button("Preset Off").on_press(Message::PresetOff),
            button("Preset HV").on_press(Message::PresetHv),
            button("Preset RF").on_press(Message::PresetRf),
        ]
        .spacing(12),
        text(format!("Worker status: {}", app.status_text)),
    ]
    .spacing(12);

    let actual_values = column![
        text("Actual Values").size(20),
        labeled_input(
            "Actual Velocity",
            &app.actual_velocity_input,
            Message::ActualVelocityChanged
        ),
        labeled_input(
            "Actual Torque",
            &app.actual_torque_input,
            Message::ActualTorqueChanged
        ),
        labeled_input("Id", &app.id_input, Message::IdChanged),
        labeled_input("Iq", &app.iq_input, Message::IqChanged),
    ]
    .spacing(10)
    .width(Length::Fill);

    let actual_values_2 = column![
        text("Actual Values 2 / Mid").size(20),
        labeled_input("Isd", &app.isd_input, Message::IsdChanged),
        labeled_input("Isq", &app.isq_input, Message::IsqChanged),
        labeled_input(
            "Actual Power",
            &app.actual_power_input,
            Message::ActualPowerChanged
        ),
        labeled_input("Kt", &app.kt_input, Message::KtChanged),
    ]
    .spacing(10)
    .width(Length::Fill);

    let status_flags = column![
        text("Status Word").size(20),
        checkbox("System Ready", app.sim.system_ready).on_toggle(Message::SystemReadyChanged),
        checkbox("Error", app.sim.error).on_toggle(Message::ErrorChanged),
        checkbox("Warning", app.sim.warning).on_toggle(Message::WarningChanged),
        checkbox("HV On Ack", app.sim.hv_on_ack).on_toggle(Message::HvOnAckChanged),
        checkbox("HV On", app.sim.hv_on).on_toggle(Message::HvOnChanged),
        checkbox("Inverter On Ack", app.sim.inverter_on_ack)
            .on_toggle(Message::InverterOnAckChanged),
        checkbox("Inverter On", app.sim.inverter_on).on_toggle(Message::InverterOnChanged),
        checkbox("Derating", app.sim.derating).on_toggle(Message::DeratingChanged),
    ]
    .spacing(8)
    .width(Length::Fill);

    let low_log = column![
        text("Low Freq / Log").size(20),
        labeled_input(
            "Temp Motor",
            &app.temp_motor_input,
            Message::TempMotorChanged
        ),
        labeled_input("Temp Inv", &app.temp_inv_input, Message::TempInvChanged),
        labeled_input("Temp IGBT", &app.temp_igbt_input, Message::TempIgbtChanged),
        labeled_input("Voltage", &app.voltage_input, Message::VoltageChanged),
        labeled_input(
            "Conv Peak Current",
            &app.conv_peak_current_input,
            Message::ConvPeakCurrentChanged
        ),
        labeled_input(
            "Nominal Torque",
            &app.nominal_torque_input,
            Message::NominalTorqueChanged
        ),
    ]
    .spacing(10)
    .width(Length::Fill);

    let errors = column![
        text("Errors").size(20),
        labeled_input("Error", &app.error_code_input, Message::ErrorCodeChanged),
        labeled_input("Info 1", &app.error_info1_input, Message::ErrorInfo1Changed),
        labeled_input("Info 2", &app.error_info2_input, Message::ErrorInfo2Changed),
        labeled_input("Info 3", &app.error_info3_input, Message::ErrorInfo3Changed),
    ]
    .spacing(10)
    .width(Length::Fill);

    let command_panel = column![
        text("Last Received Command").size(20),
        text(format!("DC On: {}", yes_no(app.last_command.dc_on))),
        text(format!(
            "Inverter On: {}",
            yes_no(app.last_command.inverter_on)
        )),
        text(format!("Enable: {}", yes_no(app.last_command.enable))),
        text(format!(
            "Error Reset: {}",
            yes_no(app.last_command.error_reset)
        )),
        text(format!(
            "Target Velocity: {}",
            app.last_command.target_velocity
        )),
        text(format!(
            "Positive Torque: {} %",
            app.last_command.positive_torque
        )),
        text(format!(
            "Negative Torque: {} %",
            app.last_command.negative_torque
        )),
    ]
    .spacing(8)
    .width(Length::Fill);

    let error = match &app.error_text {
        Some(message) => text(message.clone()),
        None => text(""),
    };

    let content = column![
        controls,
        row![
            container(actual_values).padding(12),
            container(actual_values_2).padding(12)
        ]
        .spacing(12),
        row![
            container(status_flags).padding(12),
            container(low_log).padding(12)
        ]
        .spacing(12),
        row![
            container(errors).padding(12),
            container(command_panel).padding(12)
        ]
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
    if value {
        "on"
    } else {
        "off"
    }
}

fn refresh_inputs(app: &mut App) {
    app.actual_velocity_input = app.sim.actual_velocity.to_string();
    app.actual_torque_input = app.sim.actual_torque.to_string();
    app.id_input = app.sim.id.to_string();
    app.iq_input = app.sim.iq.to_string();
    app.isd_input = app.sim.isd.to_string();
    app.isq_input = app.sim.isq.to_string();
    app.actual_power_input = app.sim.actual_power.to_string();
    app.kt_input = app.sim.kt.to_string();
    app.voltage_input = app.sim.voltage.to_string();
    app.temp_motor_input = app.sim.temp_motor.to_string();
    app.temp_inv_input = app.sim.temp_inv.to_string();
    app.temp_igbt_input = app.sim.temp_igbt.to_string();
    app.conv_peak_current_input = app.sim.conv_peak_current.to_string();
    app.nominal_torque_input = app.sim.nominal_torque.to_string();
    app.error_code_input = app.sim.error_code.to_string();
    app.error_info1_input = app.sim.error_info1.to_string();
    app.error_info2_input = app.sim.error_info2.to_string();
    app.error_info3_input = app.sim.error_info3.to_string();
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
                if let Err(error) = read_command_frames(active_socket, &mut last_command, &updates)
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
    let mut status = bindings::can1_can_StatusWordFL_obj_t { payload: 0 };
    let mut status_errors = bindings::can1_can_ErrorsFL_obj_t { payload: 0 };
    let mut actual = bindings::can1_can_ActualValuesFL_obj_t { payload: 0 };
    let mut actual2 = bindings::can1_can_ActualValues2FL_obj_t { payload: 0 };
    let mut mid = bindings::can1_can_ActualValues3FL_obj_t { payload: 0 };
    let mut low = bindings::can1_can_ActualValues4FL_obj_t { payload: 0 };
    let mut log = bindings::can1_can_ActualValues5FL_obj_t { payload: 0 };

    unsafe {
        bindings::can1_encode_ErrorsFL_diagnostic_number_fl(
            &mut status_errors,
            state.error_code,
        );
        bindings::can1_encode_ErrorsFL_error_info_1_fl(
            &mut status_errors,
            state.error_info1,
        );
        bindings::can1_encode_ErrorsFL_error_info_2_fl(
            &mut status_errors,
            state.error_info2,
        );
        bindings::can1_encode_ErrorsFL_error_info_3_fl(
            &mut status_errors,
            state.error_info3,
        );
        bindings::can1_encode_StatusWordFL_system_ready_fl(
            &mut status,
            state.system_ready as u8,
        );
        bindings::can1_encode_StatusWordFL_error_fl(
            &mut status,
            state.error as u8,
        );
        bindings::can1_encode_StatusWordFL_warning_fl(
            &mut status,
            state.warning as u8,
        );
        bindings::can1_encode_StatusWordFL_quit_dc_on_fl(
            &mut status,
            state.hv_on_ack as u8,
        );
        bindings::can1_encode_StatusWordFL_dc_on_fl(
            &mut status,
            state.hv_on as u8,
        );
        bindings::can1_encode_StatusWordFL_quit_inverter_on_fl(
            &mut status,
            state.inverter_on_ack as u8,
        );
        bindings::can1_encode_StatusWordFL_inverter_on_fl(
            &mut status,
            state.inverter_on as u8,
        );
        bindings::can1_encode_StatusWordFL_derating_fl(
            &mut status,
            state.derating as u8,
        );

        bindings::can1_encode_ActualValuesFL_actual_speed_fl(
            &mut actual,
            state.actual_velocity,
        );
        bindings::can1_encode_ActualValuesFL_actual_torque_fl(
            &mut actual,
            state.actual_torque,
        );
        bindings::can1_encode_ActualValuesFL_id_magn_fl(
            &mut actual,
            state.id,
        );
        bindings::can1_encode_ActualValuesFL_iq_torque_fl(
            &mut actual,
            state.iq,
        );
        bindings::can1_encode_ActualValues2FL_isd_fl(
            &mut actual2,
            state.isd,
        );
        bindings::can1_encode_ActualValues2FL_isq_fl(
            &mut actual2,
            state.isq,
        );
        bindings::can1_encode_ActualValues3FL_actual_power_fl(
            &mut mid,
            state.actual_power,
        );
        bindings::can1_encode_ActualValues3FL_kt_fl(&mut mid, state.kt);
        bindings::can1_encode_ActualValues4FL_motor_temp_fl(
            &mut low,
            state.temp_motor,
        );
        bindings::can1_encode_ActualValues4FL_inverter_temp_fl(
            &mut low,
            state.temp_inv,
        );
        bindings::can1_encode_ActualValues4FL_igbt_temp_fl(
            &mut low,
            state.temp_igbt,
        );
        bindings::can1_encode_ActualValues4FL_dc_voltage_fl(
            &mut low,
            state.voltage.max(0) as u16,
        );
        bindings::can1_encode_ActualValues5FL_converter_peak_current_fl(
            &mut log,
            state.conv_peak_current,
        );
        bindings::can1_encode_ActualValues5FL_nominal_torque_fl(
            &mut log,
            state.nominal_torque,
        );
    }

    write_frame(
        socket,
        config::STATUSWORD_CAN_ID,
        &status.payload.to_le_bytes()[..config::STATUSWORD_CAN_DLC],
    )?;
    write_frame(
        socket,
        config::STATUSWORD_ERRORS_CAN_ID,
        &status_errors.payload.to_le_bytes()[..config::STATUSWORD_ERRORS_CAN_DLC],
    )?;
    write_frame(
        socket,
        config::ACTUAL_VALUES_CAN_ID,
        &actual.payload.to_le_bytes()[..config::ACTUAL_VALUES_CAN_DLC],
    )?;
    write_frame(
        socket,
        config::ACTUAL_VALUES_2_CAN_ID,
        &actual2.payload.to_le_bytes()[..config::ACTUAL_VALUES_2_CAN_DLC],
    )?;
    write_frame(
        socket,
        config::MID_FREQ_CAN_ID,
        &mid.payload.to_le_bytes()[..config::MID_FREQ_CAN_DLC],
    )?;
    write_frame(
        socket,
        config::LOW_FREQ_CAN_ID,
        &low.payload.to_le_bytes()[..config::LOW_FREQ_CAN_DLC],
    )?;
    write_frame(
        socket,
        config::LOG_CAN_ID,
        &log.payload.to_le_bytes()[..config::LOG_CAN_DLC],
    )
}

fn read_command_frames(
    socket: &CanSocket,
    last_command: &mut CommandSnapshot,
    updates: &Sender<WorkerUpdate>,
) -> Result<()> {
    loop {
        match socket.read_frame() {
            Ok(frame) => {
                if frame.raw_id() == config::CONTROL_WORD_CAN_ID {
                    let payload = payload_from_frame(&frame);
                    let mut obj = bindings::can1_can_ControlWordFL_obj_t {
                        payload: payload as u16,
                    };
                    unsafe {
                        last_command.dc_on =
                            decode_bool(bindings::can1_decode_ControlWordFL_set_dc_on_fl, &mut obj);
                        last_command.inverter_on =
                            decode_bool(bindings::can1_decode_ControlWordFL_set_inverter_on_fl, &mut obj);
                        last_command.enable =
                            decode_bool(bindings::can1_decode_ControlWordFL_set_enable_fl, &mut obj);
                        last_command.error_reset =
                            decode_bool(bindings::can1_decode_ControlWordFL_set_error_reset_fl, &mut obj);
                    }
                    let _ = updates.send(WorkerUpdate::Command(last_command.clone()));
                } else if frame.raw_id() == config::SETPOINT_CAN_ID {
                    let payload = payload_from_frame(&frame);
                    let mut obj = bindings::can1_can_SetpointsFL_obj_t { payload };
                    unsafe {
                        last_command.target_velocity = decode_i16(
                            bindings::can1_decode_SetpointsFL_speed_setpoint_fl,
                            &mut obj,
                        );
                        last_command.positive_torque = decode_f32(
                            bindings::can1_decode_SetpointsFL_positive_torque_lim_fl,
                            &mut obj,
                        );
                        last_command.negative_torque = decode_f32(
                            bindings::can1_decode_SetpointsFL_negative_torque_lim_fl,
                            &mut obj,
                        );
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

unsafe fn decode_f32<T>(decoder: unsafe extern "C" fn(*mut T, *mut f32), obj: &mut T) -> f32 {
    let mut value = 0_f32;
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
