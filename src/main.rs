mod app;
mod bindings;
mod can;
mod chart;
mod config;

use anyhow::Result;
use clap::Parser;
use iced::{application, Settings, Task, Theme};

#[derive(Parser, Debug, Clone)]
#[command(author, version, about)]
struct Cli {
    #[arg(short, long)]
    can: Option<String>,
    #[arg(long)]
    test_mode: bool,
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
        |app: &app::App| {
            let suffix = if app.test_mode { " TEST" } else { "" };
            format!("Inverter Standalone FR [{}]{}", app.can_interface, suffix)
        },
        app::update,
        app::view,
    )
    .theme(|_| Theme::Dark)
    .subscription(app::subscription)
    .settings(Settings::default())
    .run_with(move || (app::App::new(can_name, cli.test_mode), Task::none()))
    .map_err(Into::into)
}
