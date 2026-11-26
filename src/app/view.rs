use iced::border;
use iced::widget::{
    button, checkbox, column, container, row, scrollable, slider, text, text_input,
};
use iced::{Background, Color, Element, Length};

use crate::can::ControlBit;
use crate::chart::TelemetryChart;

use super::state::{App, Message};

pub fn view(app: &App) -> Element<'_, Message> {
    let flash_phase = (app.started_at.elapsed().as_millis() / 250).is_multiple_of(2);
    let reset_flashing = app
        .reset_flash_until
        .is_some_and(|until| std::time::Instant::now() < until);
    let impulse_flashing = app
        .impulse_flash_until
        .is_some_and(|until| std::time::Instant::now() < until);
    let impulse_button_label = if app.impulse_active() { "Stop" } else { "Fire" };
    let stepped_impulse_button_label = if app.impulse_active() {
        "Stop"
    } else {
        "Step Fire"
    };

    let mode_label = if app.test_mode { "TEST MODE" } else { "RUN MODE" };
    let actions = row![
        text(mode_label),
        checkbox("HV", app.hv_enabled).on_toggle(Message::HvToggled),
        checkbox("RF", app.rf_enabled).on_toggle(Message::RfToggled),
        button("Reset Errors [r]")
            .on_press(Message::ResetErrors)
            .style(move |_theme, status| flashing_button_style(
                status,
                reset_flashing && flash_phase,
                Color::from_rgb8(0xD2, 0x8A, 0x1F),
            )),
        button("STOP").on_press(Message::StopAll),
    ]
    .spacing(12);

    let telemetry = column![
        text("Live Telemetry").size(22),
        text(format!("Status: {}", app.snapshot.status_text)).size(18),
        text(format!(
            "Velocity: {} | Torque: {} % | Voltage: {}",
            app.snapshot.actual_velocity, app.snapshot.actual_torque, app.snapshot.voltage
        ))
        .size(18),
        text(format!(
            "Id/Iq: {}/{} | Isd/Isq: {}/{}",
            app.snapshot.id, app.snapshot.iq, app.snapshot.isd, app.snapshot.isq
        ))
        .size(18),
        text(format!(
            "Power: {} | Kt: {} | Peak Curr: {} | Nom Torque: {}",
            app.snapshot.actual_power,
            app.snapshot.kt,
            app.snapshot.conv_peak_current,
            app.snapshot.nominal_torque
        ))
        .size(18),
        text(format!(
            "Temps M/Inv/IGBT: {}/{}/{}",
            app.snapshot.motor_temp, app.snapshot.inverter_temp, app.snapshot.igbt_temp
        ))
        .size(18),
        text(format!(
            "Error: {} | Info: {}, {}, {}",
            app.snapshot.error_code,
            app.snapshot.error_info1,
            app.snapshot.error_info2,
            app.snapshot.error_info3
        ))
        .size(18),
        text(format!(
            "Link: {} | Age: {} ms",
            if app.snapshot.connected {
                "live"
            } else {
                "offline"
            },
            app.snapshot.last_frame_age_ms.min(9999)
        ))
        .size(18),
    ]
    .spacing(10);

    let control_word = if app.test_mode {
        column![
            text("Control Word").size(18),
            checkbox("Inverter On", app.snapshot.control.inverter_on)
                .on_toggle(|enabled| Message::ControlBitToggled(ControlBit::InverterOn, enabled)),
            checkbox("DC On", app.snapshot.control.dc_on)
                .on_toggle(|enabled| Message::ControlBitToggled(ControlBit::DcOn, enabled)),
            checkbox("Enable", app.snapshot.control.enable)
                .on_toggle(|enabled| Message::ControlBitToggled(ControlBit::Enable, enabled)),
            checkbox("Error Reset", app.snapshot.control.error_reset)
                .on_toggle(|enabled| Message::ControlBitToggled(ControlBit::ErrorReset, enabled)),
        ]
    } else {
        column![
            text("Control Word").size(18),
            flag_lamp("Inverter On", app.snapshot.control.inverter_on),
            flag_lamp("DC On", app.snapshot.control.dc_on),
            flag_lamp("Enable", app.snapshot.control.enable),
            flag_lamp("Error Reset", app.snapshot.control.error_reset),
        ]
    }
    .spacing(6)
    .width(Length::Fill);

    let status_word = column![
        text("Status Word").size(18),
        flag_lamp("System Ready", app.snapshot.status.system_ready),
        flag_lamp("Error", app.snapshot.status.error),
        flag_lamp("Warning", app.snapshot.status.warning),
        flag_lamp("HV On Ack", app.snapshot.status.hv_on_ack),
        flag_lamp("HV On", app.snapshot.status.hv_on),
        flag_lamp("Inv On Ack", app.snapshot.status.inverter_on_ack),
        flag_lamp("Inv On", app.snapshot.status.inverter_on),
        flag_lamp("Derating", app.snapshot.status.derating),
    ]
    .spacing(6)
    .width(Length::Fill);

    let torque_controls = column![
        text(format!("Torque: {:.1} Nm", app.torque_value)),
        slider(
            -crate::config::MAX_TORQUE_NM..=crate::config::MAX_TORQUE_NM,
            app.torque_value,
            Message::TorqueChanged,
        )
        .step(0.1_f32)
        .width(280),
    ]
    .spacing(8)
    .width(Length::Shrink);

    let speed_controls = column![
        text(format!("Target Speed: {}", app.speed_value)),
        slider(0_i16..=20000_i16, app.speed_value, Message::SpeedChanged)
            .step(50_i16)
            .width(280),
    ]
    .spacing(8)
    .width(Length::Shrink);

    let right_panel = column![
        container(telemetry).padding(12),
        container(torque_controls).padding(12),
        container(speed_controls).padding(12),
    ]
    .spacing(12)
    .width(Length::Fill);

    let impulse = column![
        text("Impulse"),
        column![
            column![
                text("Torque: signed torque request (Nm)"),
                text_input("torque", &app.impulse_torque).on_input(Message::ImpulseTorqueChanged),
            ]
            .spacing(6),
            column![
                text("Speed: target speed during impulse"),
                text_input("speed", &app.impulse_speed).on_input(Message::ImpulseSpeedChanged),
            ]
            .spacing(6),
            column![
                text("Seconds: impulse duration"),
                text_input("seconds", &app.impulse_seconds)
                    .on_input(Message::ImpulseSecondsChanged),
            ]
            .spacing(6),
            column![
                text("Steps: number of torque levels"),
                text_input("steps", &app.impulse_steps).on_input(Message::ImpulseStepsChanged),
            ]
            .spacing(6),
            checkbox(
                "Auto +1 torque after fire",
                app.auto_increment_impulse_torque
            )
            .on_toggle(Message::AutoIncrementImpulseToggled),
            row![
                button(impulse_button_label)
                    .on_press(Message::FireImpulse)
                    .style(move |_theme, status| flashing_button_style(
                        status,
                        impulse_flashing && flash_phase,
                        Color::from_rgb8(0x2E, 0xD6, 0x7A),
                    )),
                button(stepped_impulse_button_label)
                    .on_press(Message::FireSteppedImpulse)
                    .style(move |_theme, status| flashing_button_style(
                        status,
                        impulse_flashing && flash_phase,
                        Color::from_rgb8(0x1F, 0x9C, 0xD2),
                    )),
            ]
            .spacing(10),
        ]
        .spacing(10),
    ]
    .spacing(8)
    .width(280);

    let chart = column![
        row![button("Reset View").on_press(Message::ResetChart)].spacing(12),
        TelemetryChart::new(&app.chart_cache, &app.samples, app.chart_viewport)
            .view()
            .map(Message::Chart),
    ]
    .spacing(12);

    let error = match &app.error_text {
        Some(message) => text(message.clone()),
        None => text(""),
    };

    let dashboard = row![
        container(control_word).width(Length::Fill).padding(12),
        container(status_word).width(Length::Fill).padding(12),
    ]
    .spacing(12);

    let control_band = row![
        container(impulse).padding(12).width(Length::Shrink),
        right_panel,
    ]
    .spacing(12)
    .align_y(iced::alignment::Vertical::Top);

    let content = column![actions, control_band, dashboard, chart, error]
        .spacing(18)
        .padding(20)
        .max_width(1200);

    scrollable(
        container(content)
            .width(Length::Fill)
            .center_x(Length::Fill),
    )
    .height(Length::Fill)
    .into()
}

fn flag_lamp<'a>(label: &'a str, active: bool) -> Element<'a, Message> {
    let dot = container(text("")).width(12).height(12).style(move |_| {
        let color = if active {
            Color::from_rgb8(0x2E, 0xD6, 0x7A)
        } else {
            Color::from_rgb8(0x67, 0x71, 0x7A)
        };

        container::Style {
            background: Some(Background::Color(color)),
            border: border::rounded(999).width(1).color(color),
            ..Default::default()
        }
    });

    row![dot, text(label)]
        .spacing(8)
        .align_y(iced::alignment::Vertical::Center)
        .into()
}

fn flashing_button_style(status: button::Status, flashing: bool, accent: Color) -> button::Style {
    let background = if flashing {
        accent
    } else {
        match status {
            button::Status::Hovered => Color::from_rgb8(0x39, 0x46, 0x52),
            button::Status::Pressed => Color::from_rgb8(0x1F, 0x2A, 0x33),
            button::Status::Disabled => Color::from_rgb8(0x22, 0x28, 0x2D),
            button::Status::Active => Color::from_rgb8(0x2B, 0x36, 0x40),
        }
    };

    button::Style {
        background: Some(Background::Color(background)),
        text_color: Color::WHITE,
        border: border::rounded(10).width(1).color(background),
        ..Default::default()
    }
}
