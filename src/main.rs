mod bindings;
mod can;

use std::net::SocketAddr;
use std::sync::{Arc, RwLock};
use std::time::Duration;

use anyhow::{Context, Result};
use axum::extract::ws::{Message as WsMessage, WebSocket, WebSocketUpgrade};
use axum::extract::State;
use axum::http::StatusCode;
use axum::response::{Html, IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use clap::Parser;
use crossbeam_channel::Sender;
use serde::{Deserialize, Serialize};
use tokio::net::TcpListener;
use tokio::sync::broadcast;

use crate::can::{FeedbackSnapshot, Motor, WorkerCommand, WorkerUpdate};

const INDEX_HTML: &str = include_str!("../static/index.html");

#[derive(Parser, Debug, Clone)]
#[command(author, version, about)]
struct Cli {
    #[arg(short, long, value_enum, default_value_t = Motor::Rl)]
    motor: Motor,
    #[arg(short, long)]
    can: Option<String>,
    #[arg(long, default_value = "127.0.0.1")]
    host: String,
    #[arg(long, default_value_t = 8080)]
    port: u16,
    #[arg(index = 1)]
    can_positional: Option<String>,
}

#[derive(Clone)]
struct AppState {
    command_tx: Sender<WorkerCommand>,
    latest: Arc<RwLock<WebSnapshot>>,
    events_tx: broadcast::Sender<ServerEvent>,
}

#[derive(Debug, Clone, Serialize)]
struct WebSnapshot {
    motor: Motor,
    motor_label: String,
    can_interface: String,
    actual_velocity: i16,
    voltage: i16,
    current: i16,
    target_speed: i16,
    positive_torque: f32,
    status: crate::can::StatusWord,
    control: crate::can::ControlWord,
    rf_ack: bool,
    legacy_rf_ack: bool,
    status_text: String,
    connected: bool,
    last_frame_age_ms: u128,
    last_error: Option<String>,
}

impl WebSnapshot {
    fn initial(motor: Motor, can_interface: String) -> Self {
        Self {
            motor,
            motor_label: motor.label().to_string(),
            can_interface,
            actual_velocity: 0,
            voltage: 0,
            current: 0,
            target_speed: 0,
            positive_torque: 0.0,
            status: crate::can::StatusWord::default(),
            control: crate::can::ControlWord::default(),
            rf_ack: false,
            legacy_rf_ack: false,
            status_text: "idle".to_string(),
            connected: false,
            last_frame_age_ms: u128::MAX,
            last_error: None,
        }
    }

    fn update_from_feedback(&mut self, feedback: FeedbackSnapshot) {
        self.motor = feedback.motor;
        self.motor_label = feedback.motor.label().to_string();
        self.actual_velocity = feedback.actual_velocity;
        self.voltage = feedback.voltage;
        self.current = feedback.current;
        self.target_speed = feedback.target_speed;
        self.positive_torque = feedback.positive_torque;
        self.status = feedback.status;
        self.control = feedback.control;
        self.rf_ack = feedback.rf_ack;
        self.legacy_rf_ack = feedback.legacy_rf_ack;
        self.status_text = feedback.status_text.to_string();
        self.connected = feedback.connected;
        self.last_frame_age_ms = feedback.last_frame_age_ms;
    }
}

#[derive(Debug, Clone, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum ServerEvent {
    Snapshot { data: WebSnapshot },
    Error { message: String },
}

#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum CommandRequest {
    AskHv,
    StartSwitching,
    StopAll,
    SetTorque { value: f32 },
    SetSpeed { value: i16 },
    TriggerImpulse { torque: f32, speed: i16, seconds: f32 },
}

#[derive(Debug, Serialize)]
struct CommandResponse {
    ok: bool,
}

#[tokio::main]
async fn main() -> Result<()> {
    let cli = Cli::parse();
    let can_name = cli
        .can
        .or(cli.can_positional)
        .unwrap_or_else(|| "can0".to_string());

    let (command_tx, command_rx) = crossbeam_channel::unbounded();
    let (update_tx, update_rx) = crossbeam_channel::unbounded();
    let _worker = can::spawn_worker(can_name.clone(), cli.motor, command_rx, update_tx);

    let latest = Arc::new(RwLock::new(WebSnapshot::initial(
        cli.motor,
        can_name.clone(),
    )));
    let (events_tx, _) = broadcast::channel(512);

    bridge_worker_updates(update_rx, latest.clone(), events_tx.clone(), can_name.clone());

    let app_state = AppState {
        command_tx,
        latest,
        events_tx,
    };

    let app = Router::new()
        .route("/", get(index))
        .route("/api/state", get(api_state))
        .route("/api/command", post(api_command))
        .route("/ws", get(ws_handler))
        .with_state(app_state);

    let addr: SocketAddr = format!("{}:{}", cli.host, cli.port)
        .parse()
        .with_context(|| format!("invalid bind address {}:{}", cli.host, cli.port))?;

    let listener = TcpListener::bind(addr)
        .await
        .with_context(|| format!("bind server on {addr}"))?;

    println!("web ui: http://{addr}");
    println!("motor: {:?} | can: {}", cli.motor, can_name);

    axum::serve(listener, app).await.context("run web server")
}

fn bridge_worker_updates(
    update_rx: crossbeam_channel::Receiver<WorkerUpdate>,
    latest: Arc<RwLock<WebSnapshot>>,
    events_tx: broadcast::Sender<ServerEvent>,
    can_name: String,
) {
    tokio::task::spawn_blocking(move || {
        while let Ok(update) = update_rx.recv() {
            match update {
                WorkerUpdate::Snapshot(snapshot) => {
                    let mut next = latest
                        .read()
                        .expect("latest snapshot poisoned")
                        .clone();
                    next.can_interface = can_name.clone();
                    next.update_from_feedback(snapshot);
                    {
                        let mut guard = latest.write().expect("latest snapshot poisoned");
                        *guard = next.clone();
                    }
                    let _ = events_tx.send(ServerEvent::Snapshot { data: next });
                }
                WorkerUpdate::Error(message) => {
                    {
                        let mut guard = latest.write().expect("latest snapshot poisoned");
                        guard.last_error = Some(message.clone());
                    }
                    let _ = events_tx.send(ServerEvent::Error { message });
                }
            }
        }
    });
}

async fn index() -> Html<&'static str> {
    Html(INDEX_HTML)
}

async fn api_state(State(state): State<AppState>) -> Json<WebSnapshot> {
    let snapshot = state
        .latest
        .read()
        .expect("latest snapshot poisoned")
        .clone();
    Json(snapshot)
}

async fn api_command(
    State(state): State<AppState>,
    Json(request): Json<CommandRequest>,
) -> Response {
    let command = match request {
        CommandRequest::AskHv => WorkerCommand::AskHv,
        CommandRequest::StartSwitching => WorkerCommand::StartSwitching,
        CommandRequest::StopAll => WorkerCommand::StopAll,
        CommandRequest::SetTorque { value } => WorkerCommand::SetTorque(value),
        CommandRequest::SetSpeed { value } => WorkerCommand::SetSpeed(value),
        CommandRequest::TriggerImpulse {
            torque,
            speed,
            seconds,
        } => WorkerCommand::TriggerImpulse {
            torque,
            speed,
            duration: Duration::from_secs_f32(seconds.max(0.05)),
        },
    };

    match state.command_tx.send(command) {
        Ok(()) => (StatusCode::OK, Json(CommandResponse { ok: true })).into_response(),
        Err(_error) => (
            StatusCode::INTERNAL_SERVER_ERROR,
            Json(CommandResponse { ok: false }),
        )
            .into_response(),
    }
}

async fn ws_handler(ws: WebSocketUpgrade, State(state): State<AppState>) -> impl IntoResponse {
    ws.on_upgrade(move |socket| websocket_session(socket, state))
}

async fn websocket_session(mut socket: WebSocket, state: AppState) {
    let snapshot = state
        .latest
        .read()
        .expect("latest snapshot poisoned")
        .clone();
    let initial = ServerEvent::Snapshot { data: snapshot };

    if send_ws_event(&mut socket, &initial).await.is_err() {
        return;
    }

    let mut rx = state.events_tx.subscribe();

    while let Ok(event) = rx.recv().await {
        if send_ws_event(&mut socket, &event).await.is_err() {
            break;
        }
    }
}

async fn send_ws_event(socket: &mut WebSocket, event: &ServerEvent) -> Result<()> {
    let text = serde_json::to_string(event).context("serialize websocket event")?;
    socket
        .send(WsMessage::Text(text))
        .await
        .context("send websocket event")
}
