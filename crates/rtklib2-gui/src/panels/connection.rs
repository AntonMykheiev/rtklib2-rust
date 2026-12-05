//! The connection panel: port, baud rate, connect and recording.

use std::path::PathBuf;

use eframe::egui;
use rtklib2_stream::serial::{SerialSettings, available_ports};

use crate::recorder::default_file_name_now;

/// Part of a port path that marks a u-blox USB port on macOS.
const MACOS_USB_MARK: &str = "usbmodem";

/// Part of a port path that marks a u-blox USB port on Linux.
const LINUX_USB_MARK: &str = "ttyACM";

/// Width of the text fields.
const FIELD_WIDTH: f32 = 220.0;

/// What the user asked for in the panel.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Action {
    /// Open this port.
    Connect {
        /// Path of the port.
        path: String,
        /// Baud rate.
        baud_rate: u32,
    },
    /// Close the port.
    Disconnect,
    /// Record to this file.
    StartRecording(PathBuf),
    /// Stop the recording.
    StopRecording,
    /// The input is wrong; the text is for the status bar.
    Invalid(String),
}

/// What the panel needs to know about the connection.
pub(crate) struct ConnectionView {
    /// A connection thread exists.
    pub(crate) connected: bool,
    /// The file that is recorded now.
    pub(crate) recording: Option<PathBuf>,
    /// Bytes written to the recording file.
    pub(crate) recorded_bytes: u64,
}

/// The index of the port that is pre-selected: the first path that contains
/// `usbmodem` (macOS) or `ttyACM` (Linux).
pub(crate) fn preferred_port(ports: &[String]) -> Option<usize> {
    ports
        .iter()
        .position(|port| port.contains(MACOS_USB_MARK) || port.contains(LINUX_USB_MARK))
}

/// Checks the text of the baud rate field.
pub(crate) fn parse_baud_rate(text: &str) -> Result<u32, String> {
    match text.trim().parse::<u32>() {
        Ok(rate) if rate > 0 => Ok(rate),
        _ => Err(format!("Wrong baud rate: \"{}\"", text.trim())),
    }
}

/// The text of the recording file field after a refresh. A field that still holds the
/// name that the program made (`auto`) gets the `fresh` name; a field that the user
/// edited keeps its text.
pub(crate) fn refreshed_record_path(current: &str, auto: &str, fresh: &str) -> String {
    if current == auto {
        fresh.to_owned()
    } else {
        current.to_owned()
    }
}

/// The state of the connection panel.
pub(crate) struct ConnectionPanel {
    ports: Vec<String>,
    path: String,
    baud_text: String,
    record_path: String,
    /// The last default name that the program put in `record_path`.
    auto_record_path: String,
    /// Text of the last failure of the port list.
    pub(crate) list_error: Option<String>,
}

impl ConnectionPanel {
    /// A panel with the port list read now.
    pub(crate) fn new() -> ConnectionPanel {
        let auto_record_path = default_file_name_now();
        let mut panel = ConnectionPanel {
            ports: Vec::new(),
            path: String::new(),
            baud_text: SerialSettings::default().baud_rate.to_string(),
            record_path: auto_record_path.clone(),
            auto_record_path,
            list_error: None,
        };
        panel.refresh();
        panel
    }

    /// Reads the port list again. The path field is only set when it is empty.
    pub(crate) fn refresh(&mut self) {
        match available_ports() {
            Ok(ports) => {
                self.ports = ports;
                self.list_error = None;
            }
            Err(error) => {
                self.ports.clear();
                self.list_error = Some(format!("Cannot list the ports: {error}"));
            }
        }
        if self.path.is_empty()
            && let Some(index) = preferred_port(&self.ports)
        {
            self.path = self.ports[index].clone();
        }
    }

    /// Makes a new default name for the next recording, unless the user edited the
    /// field.
    pub(crate) fn refresh_record_path(&mut self) {
        let fresh = default_file_name_now();
        self.record_path = refreshed_record_path(&self.record_path, &self.auto_record_path, &fresh);
        self.auto_record_path = fresh;
    }

    /// Draws the panel and returns what the user asked for.
    pub(crate) fn show(&mut self, ui: &mut egui::Ui, view: &ConnectionView) -> Option<Action> {
        let mut action = None;
        ui.heading("Connection");
        ui.add_enabled_ui(!view.connected, |ui| {
            ui.label("Port");
            egui::ComboBox::from_id_salt("port_list")
                .selected_text(if self.path.is_empty() {
                    "(pick a port)"
                } else {
                    self.path.as_str()
                })
                .width(FIELD_WIDTH)
                .show_ui(ui, |ui| {
                    for port in &self.ports {
                        ui.selectable_value(&mut self.path, port.clone(), port);
                    }
                });
            ui.add(egui::TextEdit::singleline(&mut self.path).desired_width(FIELD_WIDTH));
            if ui.button("Refresh").clicked() {
                self.refresh();
            }
            ui.label("Baud rate (UART adapters only)");
            ui.add(egui::TextEdit::singleline(&mut self.baud_text).desired_width(FIELD_WIDTH));
        });
        if view.connected {
            if ui.button("Disconnect").clicked() {
                action = Some(Action::Disconnect);
            }
        } else if ui.button("Connect").clicked() {
            action = Some(match parse_baud_rate(&self.baud_text) {
                Ok(baud_rate) if !self.path.trim().is_empty() => Action::Connect {
                    path: self.path.trim().to_owned(),
                    baud_rate,
                },
                Ok(_) => Action::Invalid("No port is selected".to_owned()),
                Err(text) => Action::Invalid(text),
            });
        }
        ui.separator();
        ui.heading("Recording");
        match &view.recording {
            Some(path) => {
                ui.label(format!("File: {}", path.display()));
                ui.label(format!("{} bytes written", view.recorded_bytes));
                if ui.button("Stop recording").clicked() {
                    action = Some(Action::StopRecording);
                }
            }
            None => {
                ui.label("File");
                ui.add_enabled(
                    view.connected,
                    egui::TextEdit::singleline(&mut self.record_path).desired_width(FIELD_WIDTH),
                );
                let start = ui.add_enabled(view.connected, egui::Button::new("Record"));
                if start.clicked() {
                    self.refresh_record_path();
                    let text = self.record_path.trim();
                    action = Some(if text.is_empty() {
                        Action::Invalid("No recording file name".to_owned())
                    } else {
                        Action::StartRecording(PathBuf::from(text))
                    });
                }
            }
        }
        action
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ports(list: &[&str]) -> Vec<String> {
        list.iter().map(|p| (*p).to_owned()).collect()
    }

    #[test]
    fn usb_ports_are_preferred() {
        let list = ports(&[
            "/dev/cu.Bluetooth-Incoming-Port",
            "/dev/cu.usbmodem21301",
            "/dev/ttyACM0",
        ]);
        assert_eq!(preferred_port(&list), Some(1));
        assert_eq!(
            preferred_port(&ports(&["/dev/ttyS0", "/dev/ttyACM1"])),
            Some(1)
        );
        assert_eq!(preferred_port(&ports(&["COM3"])), None);
        assert_eq!(preferred_port(&[]), None);
    }

    #[test]
    fn record_path_is_refreshed_only_when_not_edited() {
        assert_eq!(
            refreshed_record_path("ubx_a.ubx", "ubx_a.ubx", "ubx_b.ubx"),
            "ubx_b.ubx"
        );
        assert_eq!(
            refreshed_record_path("mine.ubx", "ubx_a.ubx", "ubx_b.ubx"),
            "mine.ubx"
        );
        assert_eq!(refreshed_record_path("", "ubx_a.ubx", "ubx_b.ubx"), "");
    }

    #[test]
    fn baud_field_starts_with_the_library_default() {
        // `new` lists the ports but opens none.
        let panel = ConnectionPanel::new();
        let default = SerialSettings::default().baud_rate;
        assert_eq!(panel.baud_text, default.to_string());
        assert_eq!(parse_baud_rate(&panel.baud_text), Ok(default));
    }

    #[test]
    fn baud_rate_text() {
        assert_eq!(parse_baud_rate("38400"), Ok(38_400));
        assert_eq!(parse_baud_rate(" 115200 "), Ok(115_200));
        assert!(parse_baud_rate("0").is_err());
        assert!(parse_baud_rate("-1").is_err());
        assert!(parse_baud_rate("fast").is_err());
        assert!(parse_baud_rate("").is_err());
    }
}
