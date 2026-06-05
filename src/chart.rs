use iced::widget::canvas::{self, Cache, Frame, Geometry, Path, Program, Stroke, Text};
use iced::{mouse, Color, Element, Length, Pixels, Point, Rectangle, Renderer, Size, Theme};

#[derive(Debug, Clone, Copy)]
pub struct ChartSample {
    pub seconds: f32,
    pub values: [f32; SERIES_COUNT],
}

pub const SERIES_COUNT: usize = 20;

const SERIES: [(&str, [u8; 3]); SERIES_COUNT] = [
    ("Actual Velocity", [0x2E, 0xCC, 0x71]),
    ("Actual Torque", [0xF3, 0x9C, 0x12]),
    ("Id", [0x4D, 0xB6, 0xFF]),
    ("Iq", [0xE5, 0x5B, 0x5B]),
    ("Isd", [0xB8, 0x8C, 0xFF]),
    ("Isq", [0x5C, 0xD6, 0xC0]),
    ("Actual Power", [0xFF, 0xD1, 0x66]),
    ("Kt", [0x8E, 0xD1, 0x6A]),
    ("Motor Temp", [0xFF, 0x7A, 0x45]),
    ("Inverter Temp", [0xD7, 0x5F, 0xA3]),
    ("IGBT Temp", [0x6A, 0x9D, 0xFF]),
    ("Voltage", [0xF4, 0xD3, 0x5E]),
    ("Conv Peak Current", [0xA7, 0xE0, 0xE0]),
    ("Nominal Torque", [0xC6, 0xD9, 0x5C]),
    ("Error", [0xFF, 0x5C, 0x7A]),
    ("Info 1", [0xAA, 0xB2, 0xBD]),
    ("Info 2", [0xC0, 0xA0, 0x7A]),
    ("Info 3", [0x8A, 0xC7, 0x88]),
    ("Target Speed", [0x7D, 0xB8, 0xFF]),
    ("Command Torque", [0xFF, 0x99, 0xCC]),
];

#[derive(Debug, Clone, Copy)]
pub struct ChartViewport {
    pub window_seconds: f32,
    pub offset_seconds: f32,
}

impl Default for ChartViewport {
    fn default() -> Self {
        Self {
            window_seconds: 20.0,
            offset_seconds: 0.0,
        }
    }
}

#[derive(Debug, Default)]
pub struct ChartInteraction {
    drag_origin: Option<Point>,
    start_offset: f32,
}

#[derive(Debug, Clone)]
pub enum Message {
    Zoom { _cursor_x: f32, delta_lines: f32 },
    Pan { delta_pixels: f32, width: f32 },
}

pub struct TelemetryChart<'a> {
    cache: &'a Cache,
    samples: &'a [ChartSample],
    viewport: ChartViewport,
}

impl<'a> TelemetryChart<'a> {
    pub fn new(cache: &'a Cache, samples: &'a [ChartSample], viewport: ChartViewport) -> Self {
        Self {
            cache,
            samples,
            viewport,
        }
    }

    pub fn view(self) -> Element<'a, Message> {
        iced::widget::canvas(self)
            .width(Length::Fill)
            .height(Length::Fixed(1300.0))
            .into()
    }
}

impl Program<Message> for TelemetryChart<'_> {
    type State = ChartInteraction;

    fn draw(
        &self,
        _state: &Self::State,
        renderer: &Renderer,
        _theme: &Theme,
        bounds: Rectangle,
        _cursor: mouse::Cursor,
    ) -> Vec<Geometry> {
        let geometry = self.cache.draw(renderer, bounds.size(), |frame| {
            draw_chart(frame, bounds.size(), self.samples, self.viewport);
        });

        vec![geometry]
    }

    fn update(
        &self,
        state: &mut Self::State,
        event: canvas::Event,
        bounds: Rectangle,
        cursor: mouse::Cursor,
    ) -> (canvas::event::Status, Option<Message>) {
        match event {
            canvas::Event::Mouse(mouse::Event::WheelScrolled { delta }) => {
                if let Some(position) = cursor.position_in(bounds) {
                    let lines = match delta {
                        mouse::ScrollDelta::Lines { y, .. } => y,
                        mouse::ScrollDelta::Pixels { y, .. } => y / 40.0,
                    };
                    return (
                        canvas::event::Status::Captured,
                        Some(Message::Zoom {
                            _cursor_x: position.x,
                            delta_lines: lines,
                        }),
                    );
                }
            }
            canvas::Event::Mouse(mouse::Event::ButtonPressed(mouse::Button::Left)) => {
                if let Some(position) = cursor.position_in(bounds) {
                    state.drag_origin = Some(position);
                    state.start_offset = self.viewport.offset_seconds;
                    return (canvas::event::Status::Captured, None);
                }
            }
            canvas::Event::Mouse(mouse::Event::CursorMoved { .. }) => {
                if let (Some(origin), Some(position)) =
                    (state.drag_origin, cursor.position_in(bounds))
                {
                    return (
                        canvas::event::Status::Captured,
                        Some(Message::Pan {
                            delta_pixels: position.x - origin.x,
                            width: bounds.width,
                        }),
                    );
                }
            }
            canvas::Event::Mouse(mouse::Event::ButtonReleased(mouse::Button::Left))
            | canvas::Event::Mouse(mouse::Event::CursorLeft) => {
                state.drag_origin = None;
                return (canvas::event::Status::Captured, None);
            }
            _ => {}
        }

        (canvas::event::Status::Ignored, None)
    }

    fn mouse_interaction(
        &self,
        state: &Self::State,
        bounds: Rectangle,
        cursor: mouse::Cursor,
    ) -> mouse::Interaction {
        if state.drag_origin.is_some() {
            mouse::Interaction::Grabbing
        } else if cursor.is_over(bounds) {
            mouse::Interaction::Crosshair
        } else {
            mouse::Interaction::default()
        }
    }
}

fn draw_chart(frame: &mut Frame, size: Size, samples: &[ChartSample], viewport: ChartViewport) {
    let background = Path::rectangle(Point::ORIGIN, size);
    frame.fill(&background, Color::from_rgb8(0x10, 0x14, 0x1A));

    let margin = 16.0;
    let header = 24.0;
    let plot_height = (size.height - header - margin * 2.0) / SERIES_COUNT as f32;
    let plot_width = size.width - margin * 2.0;

    let latest = samples.last().map(|sample| sample.seconds).unwrap_or(0.0);
    let end = (latest - viewport.offset_seconds).max(0.0);
    let start = (end - viewport.window_seconds).max(0.0);

    frame.fill_text(Text {
        content: "Live Telemetry".to_string(),
        position: Point::new(margin, 18.0),
        color: Color::WHITE,
        size: Pixels(18.0),
        ..Text::default()
    });

    for (index, (label, color)) in SERIES.iter().enumerate() {
        let top = header + margin + index as f32 * plot_height;
        let plot_rect = Rectangle {
            x: margin,
            y: top,
            width: plot_width,
            height: plot_height - 12.0,
        };
        let [r, g, b] = *color;
        draw_plot(
            frame,
            plot_rect,
            samples,
            start,
            end,
            label,
            Color::from_rgb8(r, g, b),
            index,
        );
    }
}

fn draw_plot(
    frame: &mut Frame,
    rect: Rectangle,
    samples: &[ChartSample],
    start: f32,
    end: f32,
    label: &str,
    color: Color,
    channel: usize,
) {
    let bg = Path::rectangle(
        Point::new(rect.x, rect.y),
        Size::new(rect.width, rect.height),
    );
    frame.fill(&bg, Color::from_rgba8(0xFF, 0xFF, 0xFF, 0.03));
    frame.stroke(
        &bg,
        Stroke::default()
            .with_color(Color::from_rgba8(0xFF, 0xFF, 0xFF, 0.10))
            .with_width(1.0),
    );

    frame.fill_text(Text {
        content: label.to_string(),
        position: Point::new(rect.x + 8.0, rect.y + 16.0),
        color,
        size: Pixels(14.0),
        ..Text::default()
    });

    let visible: Vec<_> = samples
        .iter()
        .copied()
        .filter(|sample| sample.seconds >= start && sample.seconds <= end)
        .collect();

    if visible.len() < 2 {
        frame.fill_text(Text {
            content: "waiting for samples".to_string(),
            position: Point::new(rect.x + 8.0, rect.y + rect.height / 2.0),
            color: Color::from_rgb8(0x9A, 0xA4, 0xB2),
            size: Pixels(13.0),
            ..Text::default()
        });
        return;
    }

    let values = visible.iter().map(|sample| sample.values[channel]);
    let (real_min, real_max) = values.fold((f32::MAX, f32::MIN), |(min, max), value| {
        (min.min(value), max.max(value))
    });
    let mut extent = real_min.abs().max(real_max.abs());
    if extent < f32::EPSILON {
        extent = 1.0;
    } else {
        extent *= 1.15;
    }
    let min = -extent;
    let max = extent;

    for step in 0..=4 {
        let y = rect.y + rect.height * (step as f32 / 4.0);
        let grid = Path::line(Point::new(rect.x, y), Point::new(rect.x + rect.width, y));
        frame.stroke(
            &grid,
            Stroke::default()
                .with_color(Color::from_rgba8(0xFF, 0xFF, 0xFF, 0.06))
                .with_width(1.0),
        );
    }

    let path = Path::new(|builder| {
        for (index, sample) in visible.iter().enumerate() {
            let value = sample.values[channel];
            let x = rect.x + ((sample.seconds - start) / (end - start).max(0.1)) * rect.width;
            let y = rect.y + rect.height - ((value - min) / (max - min).max(0.1)) * rect.height;
            let point = Point::new(x, y);
            if index == 0 {
                builder.move_to(point);
            } else {
                builder.line_to(point);
            }
        }
    });

    frame.stroke(&path, Stroke::default().with_color(color).with_width(2.0));

    frame.fill_text(Text {
        content: format!("{real_max:.1}"),
        position: Point::new(rect.x + rect.width - 48.0, rect.y + 14.0),
        color: Color::from_rgb8(0xC3, 0xCC, 0xD8),
        size: Pixels(12.0),
        ..Text::default()
    });
    frame.fill_text(Text {
        content: format!("{real_min:.1}"),
        position: Point::new(rect.x + rect.width - 48.0, rect.y + rect.height - 4.0),
        color: Color::from_rgb8(0xC3, 0xCC, 0xD8),
        size: Pixels(12.0),
        ..Text::default()
    });
    frame.fill_text(Text {
        content: format!("{start:.1}s .. {end:.1}s"),
        position: Point::new(rect.x + 8.0, rect.y + rect.height - 4.0),
        color: Color::from_rgb8(0x8E, 0x99, 0xA8),
        size: Pixels(12.0),
        ..Text::default()
    });
}
