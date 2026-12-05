//! The application state and the main window.
//!
//! `App::logic` drains the events of the I/O thread and updates the state; `App::ui`
//! draws from the state and sends commands. Neither of them blocks.

use std::path::PathBuf;
use std::sync::mpsc::TryRecvError;
use std::time::{Duration, Instant};

use eframe::egui;

use crate::message::{Decoded, MessageCounts, version_text};
use crate::panels::connection::{Action, ConnectionPanel, ConnectionView};
use crate::panels::messages;
use crate::session::{Command, Event, SessionHandle, StreamStats};

/// Text of the status bar while no receiver is connected.
const STATUS_NOT_CONNECTED: &str = "Not connected";

/// How often the window is painted again while a port is open, so that "since last"
/// moves also when no data comes.
const IDLE_REPAINT: Duration = Duration::from_millis(250);

/// What the window shows. It has no thread and no port, so tests drive it.
pub(crate) struct Model {
    /// A connection thread exists.
    pub(crate) connected: bool,
    /// Text of the status bar.
    pub(crate) status: String,
    /// Module, firmware and protocol version, after the answer to the poll.
    pub(crate) version: Option<String>,
    /// Counts of the messages.
    pub(crate) counts: MessageCounts,
    /// The last counters of the stream.
    pub(crate) stats: Option<StreamStats>,
    /// The file that is recorded now.
    pub(crate) recording: Option<PathBuf>,
    /// Bytes written to the recording file.
    pub(crate) recorded_bytes: u64,
}

impl Model {
    /// The state before the first connection.
    pub(crate) fn new() -> Model {
        Model {
            connected: false,
            status: STATUS_NOT_CONNECTED.to_owned(),
            version: None,
            counts: MessageCounts::default(),
            stats: None,
            recording: None,
            recorded_bytes: 0,
        }
    }

    /// Clears the data of the last connection and shows that a port is opening.
    pub(crate) fn begin_connect(&mut self, path: &str) {
        *self = Model::new();
        self.connected = true;
        self.status = format!("Opening {path} ...");
    }

    /// The connection thread ended without a last event.
    pub(crate) fn thread_ended(&mut self) {
        self.connected = false;
        self.recording = None;
        self.status = "Disconnected: the connection thread ended".to_owned();
    }

    /// Takes one event of the I/O thread. Returns `true` when it was the last one.
    pub(crate) fn apply(&mut self, event: Event) -> bool {
        match event {
            Event::Opened => self.status = "Connected".to_owned(),
            Event::Message(decoded, at) => {
                let (class, id) = decoded.class_id();
                self.counts.record(class, id, at);
                match decoded {
                    Decoded::MonVer(ver) => self.version = Some(version_text(&ver)),
                    Decoded::AckNak(nak) => {
                        self.status = format!(
                            "The receiver rejected message 0x{:02x} 0x{:02x}",
                            nak.class, nak.id
                        );
                    }
                    Decoded::AckAck(_) | Decoded::Other { .. } => (),
                }
            }
            Event::Stats(stats) => {
                self.recorded_bytes = stats.recorded_bytes;
                self.stats = Some(stats);
            }
            Event::RecordingStarted(path) => {
                self.status = format!("Recording to {}", path.display());
                self.recording = Some(path);
                self.recorded_bytes = 0;
            }
            Event::RecordingStopped { path, bytes } => {
                self.status = format!("Recording stopped: {} holds {bytes} bytes", path.display());
                self.recording = None;
                self.recorded_bytes = bytes;
            }
            Event::RecordingFailed(text) => {
                self.status = text;
                self.recording = None;
            }
            Event::Disconnected(text) => {
                self.status = text;
                self.connected = false;
                self.recording = None;
                return true;
            }
        }
        false
    }
}

/// The state of the program.
pub(crate) struct App {
    ctx: egui::Context,
    connection: ConnectionPanel,
    session: Option<SessionHandle>,
    model: Model,
}

impl App {
    /// A program with no connection. `ctx` is cloned into the I/O thread.
    pub(crate) fn new(ctx: egui::Context) -> App {
        App {
            ctx,
            connection: ConnectionPanel::new(),
            session: None,
            model: Model::new(),
        }
    }

    fn connect(&mut self, path: String, baud_rate: u32) {
        let ctx = self.ctx.clone();
        match SessionHandle::spawn(
            path.clone(),
            baud_rate,
            Box::new(move || ctx.request_repaint()),
        ) {
            Ok(handle) => {
                self.model.begin_connect(&path);
                self.session = Some(handle);
            }
            Err(error) => {
                self.model.status = format!("Cannot start the connection thread: {error}");
            }
        }
    }

    fn send(&mut self, command: Command) {
        if let Some(session) = &self.session
            && !session.send(command)
        {
            self.model.status = "The connection thread has ended".to_owned();
        }
    }

    fn do_action(&mut self, action: Action) {
        match action {
            Action::Connect { path, baud_rate } => self.connect(path, baud_rate),
            Action::Disconnect => self.send(Command::Disconnect),
            Action::StartRecording(path) => self.send(Command::StartRecording(path)),
            Action::StopRecording => {
                self.send(Command::StopRecording);
                self.connection.refresh_record_path();
            }
            Action::Invalid(text) => self.model.status = text,
        }
    }
}

impl eframe::App for App {
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let mut ended = false;
        if let Some(session) = &self.session {
            loop {
                match session.try_recv() {
                    Ok(event) => ended |= self.model.apply(event),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => {
                        if self.model.connected {
                            self.model.thread_ended();
                        }
                        ended = true;
                        break;
                    }
                }
            }
            ctx.request_repaint_after(IDLE_REPAINT);
        }
        if ended {
            self.session = None;
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let mut action = None;
        egui::Panel::bottom("status_bar").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(&self.model.status);
                if let Some(version) = &self.model.version {
                    ui.separator();
                    ui.label(version);
                }
                if let Some(error) = &self.connection.list_error {
                    ui.separator();
                    ui.label(error);
                }
            });
        });
        let view = ConnectionView {
            connected: self.model.connected,
            recording: self.model.recording.clone(),
            recorded_bytes: self.model.recorded_bytes,
        };
        egui::Panel::left("connection").show(ui, |ui| {
            action = self.connection.show(ui, &view);
        });
        egui::CentralPanel::default().show(ui, |ui| {
            messages::show(
                ui,
                &self.model.counts,
                self.model.stats.as_ref(),
                Instant::now(),
            );
        });
        if let Some(action) = action {
            self.do_action(action);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::StreamStats;
    use rtklib2_formats::ubx::ack::AckNak;
    use rtklib2_formats::ubx::{Frame, Message, ReaderStats};

    fn ver_decoded() -> Decoded {
        // 40 fixed bytes and two extensions of 30 bytes (UBX-22008968 R01, 3.14.15).
        let mut payload = vec![0u8; 100];
        payload[40..54].copy_from_slice(b"FWVER=HPG 1.32");
        payload[70..81].copy_from_slice(b"MOD=ZED-F9P");
        let frame = Frame::new(
            rtklib2_formats::ubx::mon::MonVer::CLASS,
            rtklib2_formats::ubx::mon::MonVer::ID,
            payload,
        )
        .unwrap();
        Decoded::from_frame(&frame)
    }

    #[test]
    fn events_update_the_model() {
        let mut model = Model::new();
        assert_eq!(model.status, STATUS_NOT_CONNECTED);
        model.begin_connect("/dev/x");
        assert!(model.connected);
        assert!(!model.apply(Event::Opened));
        assert_eq!(model.status, "Connected");
        let now = Instant::now();
        model.apply(Event::Message(ver_decoded(), now));
        assert_eq!(model.version.as_deref(), Some("ZED-F9P, HPG 1.32"));
        assert_eq!(model.counts.total(), 1);
        model.apply(Event::Message(
            Decoded::AckNak(AckNak { class: 6, id: 0x8a }),
            now,
        ));
        assert_eq!(model.status, "The receiver rejected message 0x06 0x8a");
        assert_eq!(model.counts.total(), 2);
        model.apply(Event::RecordingStarted(PathBuf::from("a.ubx")));
        assert_eq!(model.recording, Some(PathBuf::from("a.ubx")));
        model.apply(Event::Stats(StreamStats {
            bytes_read: 10,
            reader: ReaderStats::default(),
            dropped_events: 0,
            recorded_bytes: 7,
        }));
        assert_eq!(model.recorded_bytes, 7);
        model.apply(Event::RecordingStopped {
            path: PathBuf::from("a.ubx"),
            bytes: 9,
        });
        assert_eq!(model.recording, None);
        assert_eq!(model.recorded_bytes, 9);
        assert!(model.apply(Event::Disconnected("Disconnected: gone".to_owned())));
        assert!(!model.connected);
        assert_eq!(model.status, "Disconnected: gone");
    }

    #[test]
    fn recording_failure_shows_in_the_status() {
        let mut model = Model::new();
        model.apply(Event::RecordingStarted(PathBuf::from("a.ubx")));
        model.apply(Event::RecordingFailed(
            "Cannot write a.ubx: full".to_owned(),
        ));
        assert_eq!(model.recording, None);
        assert_eq!(model.status, "Cannot write a.ubx: full");
    }

    #[test]
    fn thread_end_without_event_is_shown() {
        let mut model = Model::new();
        model.begin_connect("/dev/x");
        model.thread_ended();
        assert!(!model.connected);
        assert!(model.status.starts_with("Disconnected"));
    }
}
