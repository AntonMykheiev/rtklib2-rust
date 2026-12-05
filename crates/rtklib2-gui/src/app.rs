//! The application state and the main window.

/// Text of the status bar while no receiver is connected.
const STATUS_NOT_CONNECTED: &str = "Not connected";

/// The state of the program.
pub(crate) struct App;

impl eframe::App for App {
    fn ui(&mut self, ui: &mut eframe::egui::Ui, _frame: &mut eframe::Frame) {
        eframe::egui::Panel::bottom("status_bar").show(ui, |ui| {
            ui.label(STATUS_NOT_CONNECTED);
        });
    }
}
