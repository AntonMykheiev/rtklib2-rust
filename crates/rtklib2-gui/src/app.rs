//! The application state and the main window.
//!
//! `App::logic` drains the events of the I/O thread and updates the state; `App::ui`
//! draws from the state and sends commands. Neither of them blocks.

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::mpsc::TryRecvError;
use std::time::{Duration, Instant};

use eframe::egui;
use rtklib2_formats::ubx::Frame;
use rtklib2_formats::ubx::cfg::{AckOutcome, DEFAULT_ACK_TIMEOUT};

use crate::message::{Decoded, LiveData, MessageCounts, version_text};
use crate::panels::connection::{Action, ConnectionPanel, ConnectionView};
use crate::panels::{fix, messages, signals, sky};
use crate::session::{
    AckReport, Command, Event, SessionHandle, StreamStats, gui_messages_frame,
    raw_measurements_frame,
};

/// Text of the status bar while no receiver is connected.
const STATUS_NOT_CONNECTED: &str = "Not connected";

/// What the status bar calls the write of the messages of the panels.
const PURPOSE_GUI_MESSAGES: &str = "GUI messages in RAM";

/// What the status bar calls the write of the raw measurements.
const PURPOSE_RAW_MEASUREMENTS: &str = "Raw measurements in RAM";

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
    /// The newest messages that the fix, sky and signal panels show.
    pub(crate) live: LiveData,
    /// What each queued CFG frame is for, in the order of the send queue. Every CFG
    /// frame of the program gets one answer, so each `Event::Ack` takes the first.
    queued_writes: VecDeque<&'static str>,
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
            live: LiveData::default(),
            queued_writes: VecDeque::new(),
        }
    }

    /// Notes that a CFG frame was queued, for this purpose.
    pub(crate) fn expect_ack(&mut self, purpose: &'static str) {
        self.queued_writes.push_back(purpose);
    }

    /// The status text of the answer to a CFG frame. The text does not claim more than
    /// is known: after "no answer" the receiver may still have processed the frame.
    fn ack_status(&mut self, report: AckReport) -> String {
        let what = self.queued_writes.pop_front().map_or_else(
            || format!("Message 0x{:02x} 0x{:02x}", report.class, report.id),
            str::to_owned,
        );
        match report.outcome {
            AckOutcome::Acked => format!("{what}: acknowledged by the receiver"),
            AckOutcome::Rejected => format!("{what}: rejected by the receiver"),
            AckOutcome::NoAnswer => format!(
                "{what}: no answer from the receiver within {} s",
                DEFAULT_ACK_TIMEOUT.as_secs()
            ),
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
                let Some(decoded) = self.live.take(decoded, at) else {
                    return false;
                };
                match decoded {
                    Decoded::MonVer(ver) => self.version = Some(version_text(&ver)),
                    Decoded::AckNak(nak) => {
                        self.status = format!(
                            "The receiver rejected message 0x{:02x} 0x{:02x}",
                            nak.class, nak.id
                        );
                    }
                    _ => (),
                }
            }
            Event::Ack(report) => self.status = self.ack_status(report),
            Event::SendFailed(text) => self.status = format!("Cannot send a frame: {text}"),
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

/// The two switches of the left panel (decision 3 of RR-23). Both start on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct DeviceOptions {
    /// Turn on the messages of the panels, in RAM, when the port is open.
    gui_messages: bool,
    /// Turn on RXM-RAWX and RXM-SFRBX, in RAM, when a recording starts.
    raw_measurements: bool,
}

impl Default for DeviceOptions {
    fn default() -> DeviceOptions {
        DeviceOptions {
            gui_messages: true,
            raw_measurements: true,
        }
    }
}

/// The views of the central panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum View {
    /// The fix panel and the sky view.
    Receiver,
    /// The signal panel.
    Signals,
    /// The message table.
    Messages,
}

impl View {
    const ALL: [(View, &'static str); 3] = [
        (View::Receiver, "Fix and sky"),
        (View::Signals, "Signals"),
        (View::Messages, "Messages"),
    ];
}

/// The state of the program.
pub(crate) struct App {
    ctx: egui::Context,
    connection: ConnectionPanel,
    options: DeviceOptions,
    view: View,
    session: Option<SessionHandle>,
    model: Model,
}

impl App {
    /// A program with no connection. `ctx` is cloned into the I/O thread.
    pub(crate) fn new(ctx: egui::Context) -> App {
        App {
            ctx,
            connection: ConnectionPanel::new(),
            options: DeviceOptions::default(),
            view: View::Receiver,
            session: None,
            model: Model::new(),
        }
    }

    fn connect(&mut self, path: String, baud_rate: u32) {
        let ctx = self.ctx.clone();
        let mut startup = Vec::new();
        let mut note = None;
        if self.options.gui_messages {
            match gui_messages_frame() {
                Ok(frame) => startup.push(frame),
                Err(error) => note = Some(format!("Cannot make the message switch: {error}")),
            }
        }
        let wrote = !startup.is_empty();
        match SessionHandle::spawn(
            path.clone(),
            baud_rate,
            startup,
            Box::new(move || ctx.request_repaint()),
        ) {
            Ok(handle) => {
                self.model.begin_connect(&path);
                if wrote {
                    self.model.expect_ack(PURPOSE_GUI_MESSAGES);
                }
                if let Some(note) = note {
                    self.model.status = note;
                }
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

    /// Queues the VALSET that turns on RXM-RAWX and RXM-SFRBX, in RAM.
    fn queue_raw_measurements(&mut self) {
        match raw_measurements_frame() {
            Ok(frame) => self.queue_write(frame, PURPOSE_RAW_MEASUREMENTS),
            Err(error) => {
                self.model.status = format!("Cannot make the raw measurement switch: {error}");
            }
        }
    }

    /// Queues a CFG frame and notes what it is for.
    fn queue_write(&mut self, frame: Frame, purpose: &'static str) {
        if self.session.is_some() {
            self.model.expect_ack(purpose);
            self.send(Command::SendUbx(frame));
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
        let mut events = Vec::new();
        let mut thread_gone = false;
        if let Some(session) = &self.session {
            loop {
                match session.try_recv() {
                    Ok(event) => events.push(event),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => {
                        thread_gone = true;
                        break;
                    }
                }
            }
            ctx.request_repaint_after(IDLE_REPAINT);
        }
        for event in events {
            let recording_started = matches!(event, Event::RecordingStarted(_));
            ended |= self.model.apply(event);
            if recording_started && self.options.raw_measurements {
                self.queue_raw_measurements();
            }
        }
        if thread_gone {
            if self.model.connected {
                self.model.thread_ended();
            }
            ended = true;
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
            ui.separator();
            ui.add_enabled(
                !view.connected,
                egui::Checkbox::new(
                    &mut self.options.gui_messages,
                    "Turn on the GUI messages in RAM",
                ),
            )
            .on_hover_text("Used when the port opens.");
            ui.checkbox(
                &mut self.options.raw_measurements,
                "Turn on raw measurements in RAM",
            )
            .on_hover_text("Used when a recording starts.");
        });
        let now = Instant::now();
        egui::CentralPanel::default().show(ui, |ui| {
            ui.horizontal(|ui| {
                for (view, title) in View::ALL {
                    ui.selectable_value(&mut self.view, view, title);
                }
            });
            ui.separator();
            let live = &self.model.live;
            match self.view {
                View::Receiver => {
                    ui.columns(2, |columns| {
                        fix::show(&mut columns[0], live, now);
                        sky::show(&mut columns[1], live.sat.as_ref(), now);
                    });
                }
                View::Signals => signals::show(ui, live.sig.as_ref(), now),
                View::Messages => {
                    messages::show(ui, &self.model.counts, self.model.stats.as_ref(), now);
                }
            }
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

    // The answer to a CFG frame takes the purpose that was queued first. A late answer
    // that no purpose waits for still gets a text.
    #[test]
    fn ack_events_give_the_status_of_the_queued_write() {
        let mut model = Model::new();
        model.expect_ack(PURPOSE_GUI_MESSAGES);
        model.expect_ack(PURPOSE_RAW_MEASUREMENTS);
        let report = |outcome| {
            Event::Ack(AckReport {
                class: 0x06,
                id: 0x8a,
                outcome,
            })
        };
        model.apply(report(AckOutcome::Acked));
        assert_eq!(
            model.status,
            "GUI messages in RAM: acknowledged by the receiver"
        );
        model.apply(report(AckOutcome::Rejected));
        assert_eq!(
            model.status,
            "Raw measurements in RAM: rejected by the receiver"
        );
        model.apply(report(AckOutcome::NoAnswer));
        assert_eq!(
            model.status,
            "Message 0x06 0x8a: no answer from the receiver within 2 s"
        );
        model.apply(Event::SendFailed("busy".to_owned()));
        assert_eq!(model.status, "Cannot send a frame: busy");
    }

    // The NAK message and the outcome event come in this order from the session; the
    // outcome event gives the last status text.
    #[test]
    fn the_outcome_text_follows_the_nak_message() {
        let mut model = Model::new();
        model.expect_ack(PURPOSE_GUI_MESSAGES);
        model.apply(Event::Message(
            Decoded::AckNak(AckNak { class: 6, id: 0x8a }),
            Instant::now(),
        ));
        model.apply(Event::Ack(AckReport {
            class: 6,
            id: 0x8a,
            outcome: AckOutcome::Rejected,
        }));
        assert_eq!(
            model.status,
            "GUI messages in RAM: rejected by the receiver"
        );
    }

    #[test]
    fn live_messages_are_kept_and_counted() {
        let mut model = Model::new();
        let dop = Frame::new(0x01, 0x04, vec![0u8; 18]).unwrap();
        let now = Instant::now();
        model.apply(Event::Message(Decoded::from_frame(&dop), now));
        assert!(model.live.dop.is_some());
        assert_eq!(model.counts.total(), 1);
        model.begin_connect("/dev/x");
        assert!(model.live.dop.is_none(), "a new connection clears the data");
    }

    #[test]
    fn both_switches_start_on() {
        let options = DeviceOptions::default();
        assert!(options.gui_messages);
        assert!(options.raw_measurements);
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
