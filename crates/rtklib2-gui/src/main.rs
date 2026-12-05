//! The desktop program of rtklib2 for u-blox receivers.

#![forbid(unsafe_code)]

mod app;

/// Title of the main window.
const WINDOW_TITLE: &str = "rtklib2 GUI";

fn main() -> eframe::Result {
    eframe::run_native(
        WINDOW_TITLE,
        eframe::NativeOptions::default(),
        Box::new(|_creation_context| Ok(Box::new(app::App))),
    )
}
