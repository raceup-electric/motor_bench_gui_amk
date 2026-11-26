use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender};
use iced::widget::canvas::Cache;

use crate::can::{ControlBit, FeedbackSnapshot, WorkerCommand, WorkerUpdate};
use crate::chart::{ChartSample, ChartViewport};
use crate::config;

const HIGH_TORQUE_ZERO_PAUSE_THRESHOLD: f32 = 15.0;

pub struct App {
    pub can_interface: String,
    pub test_mode: bool,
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
    pub impulse_steps: String,
    pub auto_increment_impulse_torque: bool,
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
    ControlBitToggled(ControlBit, bool),
    ResetErrors,
    StopAll,
    TorqueChanged(f32),
    SpeedChanged(i16),
    ImpulseTorqueChanged(String),
    ImpulseSpeedChanged(String),
    ImpulseSecondsChanged(String),
    ImpulseStepsChanged(String),
    AutoIncrementImpulseToggled(bool),
    FireImpulse,
    FireSteppedImpulse,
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
    pub fn new(can_interface: String, test_mode: bool) -> Self {
        let (command_tx, command_rx) = crossbeam_channel::unbounded();
        let (update_tx, update_rx) = crossbeam_channel::unbounded();
        let _worker =
            crate::can::spawn_worker(can_interface.clone(), test_mode, command_rx, update_tx);

        Self {
            can_interface,
            test_mode,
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
            impulse_speed: "1000".to_string(),
            impulse_seconds: "3.5".to_string(),
            impulse_steps: "3".to_string(),
            auto_increment_impulse_torque: false,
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
                        values: [
                            snapshot.actual_velocity as f32,
                            snapshot.actual_torque as f32,
                            snapshot.id as f32,
                            snapshot.iq as f32,
                            snapshot.isd as f32,
                            snapshot.isq as f32,
                            snapshot.actual_power as f32,
                            snapshot.kt as f32,
                            snapshot.motor_temp as f32,
                            snapshot.inverter_temp as f32,
                            snapshot.igbt_temp as f32,
                            snapshot.voltage as f32,
                            snapshot.conv_peak_current as f32,
                            snapshot.nominal_torque as f32,
                            snapshot.error_code as f32,
                            snapshot.error_info1 as f32,
                            snapshot.error_info2 as f32,
                            snapshot.error_info3 as f32,
                            snapshot.target_speed as f32,
                            snapshot.positive_torque,
                        ],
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
                WorkerUpdate::ImpulseFinished => {
                    if self.auto_increment_impulse_torque {
                        self.advance_impulse_torque();
                    }
                    self.impulse_flash_until = None;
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
        self.impulse_flash_until = None;
        self.send_command(WorkerCommand::StopAll);
    }

    pub fn set_hv_requested(&mut self, enabled: bool) {
        if enabled && !self.test_mode && !self.snapshot.status.system_ready {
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

    pub fn impulse_active(&self) -> bool {
        self.impulse_flash_until
            .is_some_and(|until| Instant::now() < until)
    }

    pub fn start_impulse(&mut self, torque: f32, speed: i16, seconds: f32) {
        self.torque_value = 0.0;
        self.speed_value = 0;
        self.impulse_flash_until = Some(
            Instant::now()
                + Duration::from_secs_f32(seconds.max(0.05))
                + Duration::from_millis(config::TORQUE_RAMP_DOWN_MS),
        );
        self.send_command(WorkerCommand::TriggerImpulse {
            torque,
            speed,
            duration: Duration::from_secs_f32(seconds.max(0.05)),
        });
    }

    pub fn start_stepped_impulse(&mut self, torque: f32, speed: i16, seconds: f32, steps: u32) {
        self.torque_value = 0.0;
        self.speed_value = 0;

        let hold_duration = Duration::from_secs_f32(seconds.max(0.05));
        let mut active_duration =
            Duration::from_millis(config::TORQUE_RAMP_UP_MS + config::TORQUE_RAMP_DOWN_MS);
        let middle_ramp = Duration::from_millis((config::TORQUE_RAMP_UP_MS / 2).max(1));
        let base_torque = clamp_impulse_torque(torque);
        let direction = if base_torque < 0.0 { -1.0 } else { 1.0 };
        let steps = effective_step_count(base_torque, steps);

        for step_index in 0..steps {
            active_duration += hold_duration;
            if step_index + 1 < steps {
                let next_torque =
                    clamp_impulse_torque(base_torque + direction * (step_index + 1) as f32);
                if next_torque.abs() >= HIGH_TORQUE_ZERO_PAUSE_THRESHOLD {
                    active_duration += middle_ramp;
                    active_duration += hold_duration;
                    active_duration += middle_ramp;
                } else {
                    active_duration += middle_ramp;
                }
            }
        }

        self.impulse_flash_until = Some(Instant::now() + active_duration);
        self.send_command(WorkerCommand::TriggerSteppedImpulse {
            torque,
            speed,
            step_duration: hold_duration,
            steps,
        });
    }

    pub fn cancel_impulse(&mut self) {
        self.torque_value = 0.0;
        self.speed_value = 0;
        self.impulse_flash_until = None;
        self.send_command(WorkerCommand::CancelImpulse);
    }

    fn advance_impulse_torque(&mut self) {
        let current = self
            .impulse_torque
            .parse::<f32>()
            .ok()
            .map(|value| value.round() as i32)
            .unwrap_or(0);
        let next = if (1..config::MAX_TORQUE_NM as i32).contains(&current) {
            current + 1
        } else if current == config::MAX_TORQUE_NM as i32 {
            1
        } else {
            1
        };
        self.impulse_torque = next.to_string();
    }
}

fn effective_step_count(base_torque: f32, requested_steps: u32) -> u32 {
    let base_torque = clamp_impulse_torque(base_torque).abs();
    let max_steps = (config::MAX_TORQUE_NM - base_torque).floor() as u32 + 1;
    requested_steps.max(1).min(max_steps.max(1))
}

fn clamp_impulse_torque(torque: f32) -> f32 {
    torque.clamp(-config::MAX_TORQUE_NM, config::MAX_TORQUE_NM)
}
