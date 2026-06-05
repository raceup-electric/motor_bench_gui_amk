use std::time::{Duration, Instant};

use iced::{event, keyboard, time, Event, Subscription, Task};

use super::state::{App, KeyShortcut, Message};

pub fn update(app: &mut App, message: Message) -> Task<Message> {
    match message {
        Message::Tick => app.drain_updates(),
        Message::KeyPressed(KeyShortcut::H) => {
            let enabled = !app.hv_enabled;
            app.set_hv_requested(enabled);
        }
        Message::KeyPressed(KeyShortcut::R) => {
            app.r_down = true;
            if app.f_down && !app.rf_chord_used {
                app.rf_chord_used = true;
                let enabled = !app.rf_enabled;
                return update(app, Message::RfToggled(enabled));
            }
        }
        Message::KeyPressed(KeyShortcut::F) => {
            app.f_down = true;
            if app.r_down && !app.rf_chord_used {
                app.rf_chord_used = true;
                let enabled = !app.rf_enabled;
                return update(app, Message::RfToggled(enabled));
            }
        }
        Message::KeyPressed(KeyShortcut::Enter) => return update(app, Message::FireImpulse),
        Message::KeyPressed(KeyShortcut::Space) => return update(app, Message::StopAll),
        Message::KeyReleased(KeyShortcut::R) => {
            app.r_down = false;
            if !app.rf_chord_used {
                return update(app, Message::ResetErrors);
            }
            if !app.f_down {
                app.rf_chord_used = false;
            }
        }
        Message::KeyReleased(KeyShortcut::F) | Message::KeyReleased(KeyShortcut::Enter) => {
            app.f_down = false;
            if !app.r_down {
                app.rf_chord_used = false;
            }
        }
        Message::KeyReleased(KeyShortcut::H) | Message::KeyReleased(KeyShortcut::Space) => {}
        Message::HvToggled(enabled) => app.set_hv_requested(enabled),
        Message::RfToggled(enabled) => {
            if enabled && !app.test_mode && !app.hv_enabled {
                app.error_text = Some("cannot enable R before H".to_string());
            } else {
                app.rf_enabled = enabled;
                app.send_command(crate::can::WorkerCommand::SetRf(enabled));
            }
        }
        Message::ControlBitToggled(bit, enabled) => {
            app.send_command(crate::can::WorkerCommand::SetControlBit(bit, enabled));
        }
        Message::ResetErrors => {
            app.reset_flash_until = Some(Instant::now() + Duration::from_millis(700));
            app.send_command(crate::can::WorkerCommand::ResetError);
        }
        Message::StopAll => app.stop_all(),
        Message::TorqueChanged(value) => {
            if !app.test_mode && !app.inverter_ack_ready() {
                app.error_text = Some("cannot set torque before inverter on ack".to_string());
            } else {
                app.torque_value = value;
                app.send_command(crate::can::WorkerCommand::SetTorque(value));
            }
        }
        Message::SpeedChanged(value) => {
            if !app.test_mode && !app.inverter_ack_ready() {
                app.error_text = Some("cannot set target speed before inverter on ack".to_string());
            } else {
                app.speed_value = value;
                app.send_command(crate::can::WorkerCommand::SetSpeed(value));
            }
        }
        Message::ImpulseTorqueChanged(value) => {
            app.impulse_torque = sanitize_signed_decimal_input(&value);
        }
        Message::ImpulseSpeedChanged(value) => {
            app.impulse_speed = sanitize_integer_input(&value);
        }
        Message::ImpulseSecondsChanged(value) => {
            app.impulse_seconds = sanitize_decimal_input(&value);
        }
        Message::ImpulseStepsChanged(value) => {
            app.impulse_steps = sanitize_integer_input(&value);
        }
        Message::AutoIncrementImpulseToggled(enabled) => {
            app.auto_increment_impulse_torque = enabled;
        }
        Message::FireImpulse => {
            if app.impulse_active() {
                app.cancel_impulse();
                return Task::none();
            }

            let torque = app.impulse_torque.parse::<f32>();
            let speed = app.impulse_speed.parse::<i16>();
            let seconds = app.impulse_seconds.parse::<f32>();

            match (torque, speed, seconds) {
                (Ok(torque), Ok(speed), Ok(seconds)) => {
                    if !app.snapshot.status.system_ready {
                        app.error_text = Some("cannot fire impulse before system ready".to_string());
                        return Task::none();
                    }
                    if !app.inverter_ack_ready() {
                        app.error_text =
                            Some("cannot fire impulse before inverter on ack".to_string());
                        return Task::none();
                    }
                    app.start_impulse(torque, speed, seconds);
                }
                _ => app.error_text = Some("invalid impulse values".to_string()),
            }
        }
        Message::FireSteppedImpulse => {
            if app.impulse_active() {
                app.cancel_impulse();
                return Task::none();
            }

            let torque = app.impulse_torque.parse::<f32>();
            let speed = app.impulse_speed.parse::<i16>();
            let seconds = app.impulse_seconds.parse::<f32>();
            let steps = app.impulse_steps.parse::<u32>();

            match (torque, speed, seconds, steps) {
                (Ok(torque), Ok(speed), Ok(seconds), Ok(steps)) if steps > 0 => {
                    if !app.snapshot.status.system_ready {
                        app.error_text = Some("cannot fire impulse before system ready".to_string());
                        return Task::none();
                    }
                    if !app.inverter_ack_ready() {
                        app.error_text =
                            Some("cannot fire impulse before inverter on ack".to_string());
                        return Task::none();
                    }
                    app.start_stepped_impulse(torque, speed, seconds, steps);
                }
                _ => app.error_text = Some("invalid stepped impulse values".to_string()),
            }
        }
        Message::ResetChart => {
            app.chart_viewport = crate::chart::ChartViewport::default();
            app.chart_cache.clear();
        }
        Message::Chart(message) => {
            match message {
                crate::chart::Message::Zoom {
                    _cursor_x: _,
                    delta_lines,
                } => {
                    let factor = if delta_lines > 0.0 { 0.85 } else { 1.15 };
                    app.chart_viewport.window_seconds =
                        (app.chart_viewport.window_seconds * factor).clamp(2.0, 120.0);
                }
                crate::chart::Message::Pan { delta_pixels, width } => {
                    let window = app.chart_viewport.window_seconds;
                    let width = width.max(1.0);
                    let delta_seconds = (delta_pixels / width) * window;
                    app.chart_viewport.offset_seconds =
                        (app.chart_viewport.offset_seconds - delta_seconds).max(0.0);
                }
            }
            app.chart_cache.clear();
        }
    }

    Task::none()
}

pub fn subscription(_app: &App) -> Subscription<Message> {
    Subscription::batch([
        time::every(Duration::from_millis(50)).map(|_| Message::Tick),
        event::listen_raw(handle_event),
    ])
}

fn handle_event(
    event: Event,
    _status: event::Status,
    _window: iced::window::Id,
) -> Option<Message> {
    match event {
        Event::Keyboard(keyboard::Event::KeyPressed { key, modifiers, .. }) => {
            handle_key_press(key, modifiers)
        }
        Event::Keyboard(keyboard::Event::KeyReleased { key, modifiers, .. }) => {
            handle_key_release(key, modifiers)
        }
        _ => None,
    }
}

fn handle_key_press(key: keyboard::Key, modifiers: keyboard::Modifiers) -> Option<Message> {
    if modifiers.control() || modifiers.alt() || modifiers.command() {
        return None;
    }

    match key.as_ref() {
        keyboard::Key::Character("H") | keyboard::Key::Character("h") => {
            Some(Message::KeyPressed(KeyShortcut::H))
        }
        keyboard::Key::Character("R") | keyboard::Key::Character("r") => {
            Some(Message::KeyPressed(KeyShortcut::R))
        }
        keyboard::Key::Character("F") | keyboard::Key::Character("f") => {
            Some(Message::KeyPressed(KeyShortcut::F))
        }
        keyboard::Key::Named(keyboard::key::Named::Enter) => {
            Some(Message::KeyPressed(KeyShortcut::Enter))
        }
        keyboard::Key::Named(keyboard::key::Named::Space) => {
            Some(Message::KeyPressed(KeyShortcut::Space))
        }
        _ => None,
    }
}

fn handle_key_release(key: keyboard::Key, modifiers: keyboard::Modifiers) -> Option<Message> {
    if modifiers.control() || modifiers.alt() || modifiers.command() {
        return None;
    }

    match key.as_ref() {
        keyboard::Key::Character("H") | keyboard::Key::Character("h") => {
            Some(Message::KeyReleased(KeyShortcut::H))
        }
        keyboard::Key::Character("R") | keyboard::Key::Character("r") => {
            Some(Message::KeyReleased(KeyShortcut::R))
        }
        keyboard::Key::Character("F") | keyboard::Key::Character("f") => {
            Some(Message::KeyReleased(KeyShortcut::F))
        }
        keyboard::Key::Named(keyboard::key::Named::Enter) => {
            Some(Message::KeyReleased(KeyShortcut::Enter))
        }
        keyboard::Key::Named(keyboard::key::Named::Space) => {
            Some(Message::KeyReleased(KeyShortcut::Space))
        }
        _ => None,
    }
}

fn sanitize_decimal_input(input: &str) -> String {
    let mut out = String::new();
    let mut seen_dot = false;

    for ch in input.chars() {
        if ch.is_ascii_digit() {
            out.push(ch);
        } else if ch == '.' && !seen_dot {
            out.push(ch);
            seen_dot = true;
        }
    }

    out
}

fn sanitize_signed_decimal_input(input: &str) -> String {
    let mut out = String::new();
    let mut seen_dot = false;
    let mut seen_sign = false;

    for ch in input.chars() {
        if ch == '-' && !seen_sign && out.is_empty() {
            out.push(ch);
            seen_sign = true;
        } else if ch.is_ascii_digit() {
            out.push(ch);
        } else if ch == '.' && !seen_dot {
            out.push(ch);
            seen_dot = true;
        }
    }

    out
}

fn sanitize_integer_input(input: &str) -> String {
    input.chars().filter(|ch| ch.is_ascii_digit()).collect()
}
