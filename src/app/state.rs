use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender};
use iced::widget::canvas::Cache;

use crate::can::{FeedbackSnapshot, WorkerCommand, WorkerUpdate};
use crate::chart::{ChartSample, ChartViewport};

pub struct App {
    pub can_interface: String,
    pub command_tx: Sender<WorkerCommand>,
    pub update_rx: Receiver<WorkerUpdate>,
    pub snapshot: FeedbackSnapshot,
    pub samples: Vec<ChartSample>,
    pub chart_cache: Cache,
    pub chart_viewport: ChartViewport,
    pub started_at: Instant,
    pub hv_enabled: bool,
    pub rf_enabled: bool,
    pub torque_value: f32,
    pub speed_value: i16,
    pub impulse_torque: String,
    pub impulse_speed: String,
    pub impulse_seconds: String,
    pub error_text: Option<String>,
    pub reset_flash_until: Option<Instant>,
    pub impulse_flash_until: Option<Instant>,
    pub r_down: bool,
    pub f_down: bool,
    pub rf_chord_used: bool,
}

#[derive(Debug, Clone)]
pub enum Message {
    Tick,
    KeyPressed(KeyShortcut),
    KeyReleased(KeyShortcut),
    HvToggled(bool),
    RfToggled(bool),
    ResetErrors,
    StopAll,
    TorqueChanged(f32),
    SpeedChanged(i16),
    ImpulseTorqueChanged(String),
    ImpulseSpeedChanged(String),
    ImpulseSecondsChanged(String),
    FireImpulse,
    ResetChart,
    Chart(crate::chart::Message),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KeyShortcut {
    H,
    R,
    F,
    Enter,
    Space,
}

impl App {
    pub fn new(can_interface: String) -> Self {
        let (command_tx, command_rx) = crossbeam_channel::unbounded();
        let (update_tx, update_rx) = crossbeam_channel::unbounded();
        let _worker = crate::can::spawn_worker(can_interface.clone(), command_rx, update_tx);

        Self {
            can_interface,
            command_tx,
            update_rx,
            snapshot: FeedbackSnapshot::default(),
            samples: Vec::new(),
            chart_cache: Cache::new(),
            chart_viewport: ChartViewport::default(),
            started_at: Instant::now(),
            hv_enabled: false,
            rf_enabled: false,
            torque_value: 0.0,
            speed_value: 0,
            impulse_torque: "2.0".to_string(),
            impulse_speed: "100".to_string(),
            impulse_seconds: "3.0".to_string(),
            error_text: None,
            reset_flash_until: None,
            impulse_flash_until: None,
            r_down: false,
            f_down: false,
            rf_chord_used: false,
        }
    }

    pub fn send_command(&mut self, command: WorkerCommand) {
        if let Err(error) = self.command_tx.send(command) {
            self.error_text = Some(format!("worker channel error: {error}"));
        }
    }

    pub fn drain_updates(&mut self) {
        let mut changed = false;

        while let Ok(update) = self.update_rx.try_recv() {
            match update {
                WorkerUpdate::Snapshot(snapshot) => {
                    self.snapshot = snapshot;
                    self.hv_enabled = snapshot.hv_requested;
                    self.rf_enabled = snapshot.rf_requested;
                    self.error_text = None;
                    self.samples.push(ChartSample {
                        seconds: self.started_at.elapsed().as_secs_f32(),
                        velocity: snapshot.actual_velocity as f32,
                        voltage: snapshot.voltage as f32,
                        current: snapshot.current as f32,
                    });
                    if self.samples.len() > 5_000 {
                        self.samples.drain(0..self.samples.len() - 5_000);
                    }
                    changed = true;
                }
                WorkerUpdate::Error(message) => {
                    self.error_text = Some(message);
                    changed = true;
                }
            }
        }

        if changed {
            self.chart_cache.clear();
        }
    }

    pub fn stop_all(&mut self) {
        self.hv_enabled = false;
        self.rf_enabled = false;
        self.torque_value = 0.0;
        self.speed_value = 0;
        self.send_command(WorkerCommand::StopAll);
    }

    pub fn set_hv_requested(&mut self, enabled: bool) {
        if enabled && !self.snapshot.status.system_ready {
            self.hv_enabled = false;
            self.rf_enabled = false;
            self.error_text = Some("cannot enable HV before system ready".to_string());
            return;
        }

        self.hv_enabled = enabled;
        if !enabled {
            self.rf_enabled = false;
            self.send_command(WorkerCommand::SetRf(false));
        }
        self.send_command(WorkerCommand::SetHv(enabled));
    }

    pub fn inverter_ack_ready(&self) -> bool {
        self.snapshot.status.inverter_on_ack
    }

    pub fn start_impulse(&mut self, torque: f32, speed: i16, seconds: f32) {
        self.torque_value = 0.0;
        self.speed_value = 0;
        self.send_command(WorkerCommand::SetTorque(0.0));
        self.send_command(WorkerCommand::SetSpeed(0));
        self.impulse_flash_until =
            Some(Instant::now() + Duration::from_secs_f32(seconds.max(0.05)));
        self.send_command(WorkerCommand::TriggerImpulse {
            torque,
            speed,
            duration: Duration::from_secs_f32(seconds.max(0.05)),
        });
    }
}
