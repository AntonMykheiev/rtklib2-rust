//! The desktop program of rtklib2 for u-blox receivers.

#![forbid(unsafe_code)]

mod app;
mod config_model;
mod history;
mod live_spp;
mod message;
mod panels;
mod recorder;
mod session;

/// Title of the main window.
const WINDOW_TITLE: &str = "rtklib2 GUI";

fn main() -> eframe::Result {
    eframe::run_native(
        WINDOW_TITLE,
        eframe::NativeOptions::default(),
        Box::new(|creation_context| Ok(Box::new(app::App::new(creation_context.egui_ctx.clone())))),
    )
}
