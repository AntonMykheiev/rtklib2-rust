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
use rtklib2_formats::ubx::mon::MonVer;

use crate::history::{History, Reference};
use crate::message::{Decoded, LiveData, MessageCounts, version_text};
use crate::panels::connection::{Action, ConnectionPanel, ConnectionView};
use crate::panels::dashboard::{self, START_REFERENCE};
use crate::panels::{device, fix, messages, signals, sky};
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

/// Added to the status text of an answer that may belong to an earlier write.
const UNCERTAIN_CLAUSE: &str = " (not certain: an earlier write of the same kind had no answer)";

/// Said on both switches: the program writes to RAM only and never turns off.
const OUTPUTS_STAY_TEXT: &str = "The receiver keeps these outputs until it restarts or loses power. The program does not turn them off.";

/// How often the window is painted again while a port is open, so that "since last"
/// moves also when no data comes.
const IDLE_REPAINT: Duration = Duration::from_millis(250);

/// What the window shows. It has no thread and no port, so tests drive it.
pub(crate) struct Model {
    /// A connection thread exists.
    pub(crate) connected: bool,
    /// Text of the status bar.
    pub(crate) status: String,
    /// The answer to the version poll.
    pub(crate) mon_ver: Option<MonVer>,
    /// Counts of the messages.
    pub(crate) counts: MessageCounts,
    /// The last counters of the stream.
    pub(crate) stats: Option<StreamStats>,
    /// The file that is recorded now.
    pub(crate) recording: Option<PathBuf>,
    /// Bytes written to the recording file.
    pub(crate) recorded_bytes: u64,
    /// The newest messages that the fix, sky, signal and device panels show; the
    /// dashboard reads the history, which `apply` fills from them.
    pub(crate) live: LiveData,
    /// The samples that the dashboard plots; one history for each connection.
    pub(crate) history: History,
    /// When the connection ended; `None` while it lives or before the first one.
    ended_at: Option<Instant>,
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
            mon_ver: None,
            counts: MessageCounts::default(),
            stats: None,
            recording: None,
            recorded_bytes: 0,
            live: LiveData::default(),
            history: History::default(),
            ended_at: None,
            queued_writes: VecDeque::new(),
        }
    }

    /// Notes that a CFG frame was queued, for this purpose.
    pub(crate) fn expect_ack(&mut self, purpose: &'static str) {
        self.queued_writes.push_back(purpose);
    }

    /// The status text of the answer to a CFG frame. An answer that may belong to an
    /// earlier frame of the same kind (`uncertain`, see `AckReport`) gets a clause that
    /// says so. "No answer" says only that no answer came in time.
    fn ack_status(&mut self, report: AckReport) -> String {
        let what = self.queued_writes.pop_front().map_or_else(
            || format!("Message 0x{:02x} 0x{:02x}", report.class, report.id),
            str::to_owned,
        );
        let clause = if report.uncertain {
            UNCERTAIN_CLAUSE
        } else {
            ""
        };
        match report.outcome {
            AckOutcome::Acked => format!("{what}: acknowledged by the receiver{clause}"),
            AckOutcome::Rejected => format!("{what}: rejected by the receiver{clause}"),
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

    /// Notes that the connection ended at `at`.
    pub(crate) fn mark_ended(&mut self, at: Instant) {
        self.ended_at = Some(at);
    }

    /// True after the connection has ended.
    pub(crate) fn has_ended(&self) -> bool {
        self.ended_at.is_some()
    }

    /// The time that the panels show: the time of the disconnect after a disconnect, so
    /// that the values stop there, else `now`.
    pub(crate) fn view_time(&self, now: Instant) -> Instant {
        self.ended_at.unwrap_or(now)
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
                    self.history.observe(&self.live);
                    return false;
                };
                match decoded {
                    Decoded::MonVer(ver) => self.mon_ver = Some(ver),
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

/// The frame that the program writes when the port opens: the GUI messages, only when
/// their switch is on.
fn startup_frame(options: DeviceOptions) -> Option<Result<Frame, rtklib2_formats::Error>> {
    options.gui_messages.then(gui_messages_frame)
}

/// The frame that the program queues after `event`: the raw measurements, only after a
/// recording has started and only when their switch is on. A failed recording starts
/// nothing.
fn frame_after_event(
    event: &Event,
    options: DeviceOptions,
) -> Option<Result<Frame, rtklib2_formats::Error>> {
    (options.raw_measurements && matches!(event, Event::RecordingStarted(_)))
        .then(raw_measurements_frame)
}

/// True when the window must be painted again without input: a session lives (its
/// events and the "since last" times move), or a value of the panels is not stale yet
/// (it will turn grey). eframe paints only after input or `request_repaint`, so after a
/// disconnect the last repaint comes when the last value has turned grey.
fn wants_idle_repaint(has_session: bool, live: &LiveData, now: Instant) -> bool {
    has_session || live.any_fresh(now)
}

/// The views of the central panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum View {
    /// The fix panel and the sky view.
    Receiver,
    /// The signal panel.
    Signals,
    /// The plots over time.
    Dashboard,
    /// The version and the RF part.
    Device,
    /// The message table.
    Messages,
}

impl View {
    const ALL: [(View, &'static str); 5] = [
        (View::Receiver, "Fix and sky"),
        (View::Signals, "Signals"),
        (View::Dashboard, "Dashboard"),
        (View::Device, "Device"),
        (View::Messages, "Messages"),
    ];
}

/// The state of the program.
pub(crate) struct App {
    ctx: egui::Context,
    connection: ConnectionPanel,
    options: DeviceOptions,
    view: View,
    reference: Reference,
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
            reference: START_REFERENCE,
            session: None,
            model: Model::new(),
        }
    }

    fn connect(&mut self, path: String, baud_rate: u32) {
        let ctx = self.ctx.clone();
        let mut startup = Vec::new();
        let mut note = None;
        match startup_frame(self.options) {
            Some(Ok(frame)) => startup.push(frame),
            Some(Err(error)) => note = Some(format!("Cannot make the message switch: {error}")),
            None => (),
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
    fn queue_raw_measurements(&mut self, frame: Result<Frame, rtklib2_formats::Error>) {
        match frame {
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
        }
        for event in events {
            let raw_frame = frame_after_event(&event, self.options);
            ended |= self.model.apply(event);
            if let Some(frame) = raw_frame {
                self.queue_raw_measurements(frame);
            }
        }
        if thread_gone {
            if self.model.connected {
                self.model.thread_ended();
            }
            ended = true;
        }
        if ended {
            self.model.mark_ended(Instant::now());
            self.session = None;
        }
        if wants_idle_repaint(self.session.is_some(), &self.model.live, Instant::now()) {
            ctx.request_repaint_after(IDLE_REPAINT);
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let mut action = None;
        egui::Panel::bottom("status_bar").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(&self.model.status);
                if let Some(ver) = &self.model.mon_ver {
                    ui.separator();
                    ui.label(version_text(ver));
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
            .on_hover_text(format!("Used when the port opens. {OUTPUTS_STAY_TEXT}"));
            ui.checkbox(
                &mut self.options.raw_measurements,
                "Turn on raw measurements in RAM",
            )
            .on_hover_text(format!("Used when a recording starts. {OUTPUTS_STAY_TEXT}"));
        });
        let now = Instant::now();
        let view_time = self.model.view_time(now);
        let ended = self.model.has_ended();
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
                View::Dashboard => {
                    dashboard::show(ui, &self.model.history, &mut self.reference, view_time, now);
                }
                View::Device => device::show(
                    ui,
                    self.model.mon_ver.as_ref(),
                    live.rf.as_ref(),
                    ended,
                    now,
                ),
                View::Messages => {
                    messages::show(
                        ui,
                        &self.model.counts,
                        self.model.stats.as_ref(),
                        view_time,
                        ended,
                    );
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
        assert_eq!(
            model.mon_ver.as_ref().map(version_text).as_deref(),
            Some("ZED-F9P, HPG 1.32")
        );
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
                uncertain: false,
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
            uncertain: false,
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

    // An uncertain answer says so; "no answer" has no clause.
    #[test]
    fn an_uncertain_answer_has_the_clause() {
        let mut model = Model::new();
        let uncertain = |outcome| {
            Event::Ack(AckReport {
                class: 0x06,
                id: 0x8a,
                outcome,
                uncertain: true,
            })
        };
        model.expect_ack(PURPOSE_RAW_MEASUREMENTS);
        model.apply(uncertain(AckOutcome::Acked));
        assert_eq!(
            model.status,
            "Raw measurements in RAM: acknowledged by the receiver (not certain: an earlier write of the same kind had no answer)"
        );
        model.expect_ack(PURPOSE_RAW_MEASUREMENTS);
        model.apply(uncertain(AckOutcome::Rejected));
        assert_eq!(
            model.status,
            "Raw measurements in RAM: rejected by the receiver (not certain: an earlier write of the same kind had no answer)"
        );
    }

    // MT1: which frames the program queues, as pure functions of the switches and the
    // event. The frames themselves are the two builders of the session.
    #[test]
    fn the_gui_valset_is_a_startup_frame_only_when_its_switch_is_on() {
        let on = DeviceOptions {
            gui_messages: true,
            raw_measurements: false,
        };
        let off = DeviceOptions {
            gui_messages: false,
            raw_measurements: true,
        };
        assert_eq!(
            startup_frame(on).unwrap().unwrap(),
            gui_messages_frame().unwrap()
        );
        assert!(startup_frame(off).is_none());
    }

    #[test]
    fn the_raw_valset_follows_a_started_recording_only_when_its_switch_is_on() {
        let on = DeviceOptions {
            gui_messages: false,
            raw_measurements: true,
        };
        let off = DeviceOptions {
            gui_messages: true,
            raw_measurements: false,
        };
        let started = Event::RecordingStarted(PathBuf::from("a.ubx"));
        assert_eq!(
            frame_after_event(&started, on).unwrap().unwrap(),
            raw_measurements_frame().unwrap()
        );
        assert!(frame_after_event(&started, off).is_none());
        // No other event queues it, in particular not a failed recording.
        let others = [
            Event::RecordingFailed("Cannot create a.ubx".to_owned()),
            Event::RecordingStopped {
                path: PathBuf::from("a.ubx"),
                bytes: 0,
            },
            Event::Opened,
            Event::Disconnected("gone".to_owned()),
        ];
        for event in &others {
            assert!(frame_after_event(event, on).is_none(), "{event:?}");
        }
    }

    // B3: with no session, a repaint is asked for while a value is younger than 3 s.
    #[test]
    fn idle_repaint_follows_the_session_and_the_fresh_values() {
        let base = Instant::now();
        let at = |s: u64| base + Duration::from_secs(s);
        let mut live = LiveData::default();
        assert!(!wants_idle_repaint(false, &live, at(0)), "no data");
        assert!(wants_idle_repaint(true, &live, at(0)), "a session lives");
        live.take(
            Decoded::from_frame(&Frame::new(0x01, 0x04, vec![0u8; 18]).unwrap()),
            at(0),
        );
        assert!(wants_idle_repaint(false, &live, at(2)), "younger than 3 s");
        assert!(
            wants_idle_repaint(false, &live, at(3)),
            "exactly 3 s is fresh"
        );
        assert!(!wants_idle_repaint(false, &live, at(4)), "all stale");
        assert!(wants_idle_repaint(true, &live, at(4)), "a session lives");
    }

    // The view time is the time of the disconnect once the connection has ended.
    #[test]
    fn the_view_time_stops_at_the_disconnect() {
        let t0 = Instant::now();
        let mut model = Model::new();
        assert_eq!(model.view_time(t0), t0, "no disconnect: now");
        assert!(!model.has_ended());
        let at = |s: u64| t0 + Duration::from_secs(s);
        model.apply(Event::Message(
            Decoded::from_frame(&Frame::new(0x01, 0x04, vec![0u8; 18]).unwrap()),
            t0 - Duration::from_secs(1),
        ));
        let rows_before = model.counts.rows(t0);
        model.mark_ended(t0);
        assert!(model.has_ended());
        assert_eq!(model.view_time(at(10)), t0);
        // A message at t0 - 1 s shows "since last" 1.0 s also at t0 + 10 s.
        let rows_later = model.counts.rows(model.view_time(at(10)));
        assert_eq!(rows_later, rows_before);
        assert_eq!(rows_later[0].since_last, Duration::from_secs(1));
    }

    #[test]
    fn a_new_connection_clears_the_end_the_history_and_the_version() {
        let now = Instant::now();
        let mut model = Model::new();
        model.apply(Event::Message(ver_decoded(), now));
        model.apply(Event::Message(pvt_decoded(1000), now));
        model.mark_ended(now);
        assert!(model.mon_ver.is_some());
        assert_eq!(model.history.epochs(now).count(), 1);
        model.begin_connect("/dev/x");
        assert!(!model.has_ended());
        assert!(model.mon_ver.is_none());
        assert_eq!(model.history.epochs(now).count(), 0);
    }

    /// A NAV-PVT with this `iTOW` (3.15.13: 92 bytes, `iTOW` is the first U4).
    fn pvt_decoded(itow: u32) -> Decoded {
        let mut payload = vec![0u8; 92];
        payload[..4].copy_from_slice(&itow.to_le_bytes());
        Decoded::from_frame(&Frame::new(0x01, 0x07, payload).unwrap())
    }

    // Two different `iTOW` values give two epoch samples; the same one twice gives one.
    #[test]
    fn nav_pvt_events_fill_the_history_once_for_each_itow() {
        let now = Instant::now();
        let mut model = Model::new();
        model.apply(Event::Message(pvt_decoded(1000), now));
        assert_eq!(model.history.epochs(now).count(), 1);
        model.apply(Event::Message(pvt_decoded(1000), now));
        assert_eq!(model.history.epochs(now).count(), 1);
        model.apply(Event::Message(pvt_decoded(2000), now));
        assert_eq!(model.history.epochs(now).count(), 2);
    }

    // The status text of the old test: the version comes from the kept MON-VER.
    #[test]
    fn the_status_bar_text_comes_from_the_kept_version() {
        let mut model = Model::new();
        model.apply(Event::Message(ver_decoded(), Instant::now()));
        let ver = model.mon_ver.as_ref().unwrap();
        assert_eq!(version_text(ver), "ZED-F9P, HPG 1.32");
    }

    // Only MON-RF is fresh: the window still asks for a repaint (3.14.9, MON-RF).
    #[test]
    fn idle_repaint_when_only_rf_is_fresh() {
        let base = Instant::now();
        let at = |s: u64| base + Duration::from_secs(s);
        let mut live = LiveData::default();
        live.take(
            Decoded::from_frame(&Frame::new(0x0a, 0x38, vec![0u8; 4]).unwrap()),
            at(0),
        );
        assert!(wants_idle_repaint(false, &live, at(3)));
        assert!(!wants_idle_repaint(false, &live, at(4)));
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
