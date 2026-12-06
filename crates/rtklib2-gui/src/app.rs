//! The application state and the main window.
//!
//! `App::logic` drains the events of the I/O thread and updates the state; `App::ui`
//! draws from the state and sends commands. Neither of them blocks.

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::mpsc::TryRecvError;
use std::time::{Duration, Instant};

use eframe::egui;
use rtklib2_formats::ubx::cfg::{AckOutcome, DEFAULT_ACK_TIMEOUT, KeyId, Layer};
use rtklib2_formats::ubx::mon::MonVer;

use crate::config_model::ConfigModel;
use crate::history::{History, Reference};
use crate::live_spp::{NewPair, SppModel, SppSwitch, SwitchStep, spp_outputs_request};
use crate::message::{Decoded, LiveData, MessageCounts, version_text};
use crate::panels::config::{self, ConfigButton};
use crate::panels::connection::{Action, ConnectionPanel, ConnectionView};
use crate::panels::dashboard::{self, START_REFERENCE};
use crate::panels::{device, fix, messages, rtklib2, signals, sky};
use crate::session::{
    Command, Event, GUI_MESSAGE_ITEMS, MessageSet, RAW_MESSAGE_ITEMS, ReadRequest, Request,
    RequestOutcome, RequestReport, SessionHandle, StreamStats, Tag, TagIssuer, UNCERTAIN_CLAUSE,
};

/// Text of the status bar while no receiver is connected.
const STATUS_NOT_CONNECTED: &str = "Not connected";

/// What the status bar calls the write of the messages of the panels.
const PURPOSE_GUI_MESSAGES: &str = "GUI messages in RAM";

/// What the status bar calls the write of the raw measurements.
const PURPOSE_RAW_MEASUREMENTS: &str = "Raw measurements in RAM";

/// What the status bar calls the poll of the version. It has no status text of its own.
const PURPOSE_VERSION_POLL: &str = "Version poll";

/// What the status bar calls the read of the message outputs at connect.
const PURPOSE_CONNECT_READ: &str = "Read at connect";

/// Said on both switches: the program writes to RAM only and never turns off.
pub(crate) const OUTPUTS_STAY_TEXT: &str = "The receiver keeps these outputs until it restarts or loses power. The program does not turn them off.";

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
    /// The live rtklib2 SPP solution and its pairs with NAV-PVT (RR-34).
    pub(crate) spp: SppModel,
    /// When the connection ended; `None` while it lives or before the first one.
    ended_at: Option<Instant>,
    /// The tags of this connection.
    tags: TagIssuer,
    /// What each request of the program itself is for, by tag. The configuration model
    /// keeps the tags of its own requests.
    purposes: HashMap<Tag, &'static str>,
    /// The configuration screen.
    pub(crate) config: ConfigModel,
    /// Requests that a report asked for (the read-backs); the program queues them.
    outbox: Vec<(Tag, Request)>,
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
            spp: SppModel::new(),
            ended_at: None,
            tags: TagIssuer::default(),
            purposes: HashMap::new(),
            config: ConfigModel::new(),
            outbox: Vec::new(),
        }
    }

    /// Notes what a request of the program itself is for. It does not take a read: the
    /// read at connect is noted only by [`Model::begin_connect`]. A request of a user
    /// action is never made here: the configuration model makes its own tags.
    pub(crate) fn note_request(&mut self, tag: Tag, request: &Request) {
        match request {
            Request::VersionPoll => {
                self.purposes.insert(tag, PURPOSE_VERSION_POLL);
            }
            Request::MessagesOn(MessageSet::Gui) => {
                self.purposes.insert(tag, PURPOSE_GUI_MESSAGES);
            }
            Request::MessagesOn(MessageSet::Raw) => {
                self.purposes.insert(tag, PURPOSE_RAW_MEASUREMENTS);
            }
            // A read is the read at connect only through `begin_connect`: a later read
            // of the program or the screen has its own owner and is never taken for it.
            Request::Read(_) | Request::User(_) => (),
        }
    }

    /// A new tag for a request of the program itself.
    pub(crate) fn issue_tag(&mut self) -> Tag {
        self.tags.issue()
    }

    /// Takes the requests that reports asked for.
    pub(crate) fn take_outbox(&mut self) -> Vec<(Tag, Request)> {
        std::mem::take(&mut self.outbox)
    }

    /// Takes the report of a request: the status text, and the data of the
    /// configuration screen.
    fn on_report(&mut self, report: &RequestReport) {
        if let Some(effect) = self.config.on_report(&mut self.tags, report) {
            self.outbox.extend(effect.follow_up);
            self.status = report_status(&effect.what, report);
            return;
        }
        let purpose = self.purposes.remove(&report.tag);
        // A write of the frame is no news; the version poll has no other report.
        if report.outcome == RequestOutcome::Sent || purpose == Some(PURPOSE_VERSION_POLL) {
            return;
        }
        let what = purpose.map_or_else(
            || match report.class_id {
                Some((class, id)) => format!("Message 0x{class:02x} 0x{id:02x}"),
                None => "Message".to_owned(),
            },
            str::to_owned,
        );
        self.status = report_status(&what, report);
    }

    /// Clears the data of the last connection and shows that a port is opening.
    /// `tags` is the issuer that made the tags of the `startup` requests.
    pub(crate) fn begin_connect(
        &mut self,
        path: &str,
        tags: TagIssuer,
        startup: &[(Tag, Request)],
    ) {
        *self = Model::new();
        self.tags = tags;
        for (tag, request) in startup {
            match request {
                // The read at connect (D4): its report fills the data of preset P4. This
                // is the only place that gives a read this identity.
                Request::Read(read) => {
                    self.purposes.insert(*tag, PURPOSE_CONNECT_READ);
                    self.config.expect_connect_read(*tag, read.keys.clone());
                }
                _ => self.note_request(*tag, request),
            }
        }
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
        self.config.on_disconnect(&mut self.tags);
        self.connected = false;
        self.recording = None;
        self.status = "Disconnected: the connection thread ended".to_owned();
    }

    /// Puts the differences of new pairs into the history.
    fn push_pairs(&mut self, pairs: Vec<NewPair>) {
        for pair in pairs {
            self.history.push_difference(pair.at, pair.difference);
        }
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
                    let pairs = self.spp.observe_fix(&self.live);
                    self.push_pairs(pairs);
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
            Event::Report(report) => self.on_report(&report),
            // The SPP path makes no status text (RR-34, D12): no position and no
            // difference ever goes into `status`.
            Event::Spp(update) => {
                let pairs = self.spp.on_update(update);
                self.push_pairs(pairs);
            }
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
                self.config.on_disconnect(&mut self.tags);
                self.status = text;
                self.connected = false;
                self.recording = None;
                return true;
            }
        }
        false
    }
}

/// The status text of the end of a request. An answer that may belong to an earlier
/// message of the same kind (`uncertain`, see `RequestReport`) gets a clause that says
/// so. "No answer" says only that no answer came in time.
pub(crate) fn report_status(what: &str, report: &RequestReport) -> String {
    let clause = if report.uncertain {
        UNCERTAIN_CLAUSE
    } else {
        ""
    };
    let ended = |outcome: AckOutcome| match outcome {
        AckOutcome::Acked => format!("acknowledged by the receiver{clause}"),
        AckOutcome::Rejected => format!("rejected by the receiver{clause}"),
        AckOutcome::NoAnswer => format!(
            "no answer from the receiver within {} s",
            DEFAULT_ACK_TIMEOUT.as_secs()
        ),
    };
    match &report.outcome {
        RequestOutcome::Sent => format!("{what}: sent"),
        RequestOutcome::Ack(outcome) => format!("{what}: {}", ended(*outcome)),
        RequestOutcome::Read(result) => {
            let no_values = result.outcome == AckOutcome::Acked && result.answer.is_none();
            let tail = if no_values { " (no values came)" } else { "" };
            format!("{what}: {}{tail}", ended(result.outcome))
        }
        RequestOutcome::NotSent(reason) => format!("{what}: not sent: {reason}"),
    }
}

/// The two switches of the left panel (decision 3 of RR-23). Both start on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct DeviceOptions {
    /// Turn on the messages of the panels, in RAM, when the port is open.
    pub(crate) gui_messages: bool,
    /// Turn on RXM-RAWX and RXM-SFRBX, in RAM, when a recording starts.
    pub(crate) raw_measurements: bool,
}

impl Default for DeviceOptions {
    fn default() -> DeviceOptions {
        DeviceOptions {
            gui_messages: true,
            raw_measurements: true,
        }
    }
}

/// The keys of the read at connect: the eight message outputs that the program turns
/// on (RR-25, D4). The read keeps their RAM values from before the program changed them,
/// for preset P4.
fn connect_read_keys() -> Vec<KeyId> {
    GUI_MESSAGE_ITEMS
        .iter()
        .chain(RAW_MESSAGE_ITEMS.iter())
        .map(|info| info.id)
        .collect()
}

/// The requests that the program makes when the port opens (RR-25, D4). With the GUI
/// messages on: the read of the message outputs of RAM (a poll, it writes nothing), the
/// VALSET of the GUI messages (RAM only) and the version poll. With them off: the
/// version poll. None of them is a request of a user action.
pub(crate) fn startup_requests(options: DeviceOptions) -> Vec<Request> {
    if options.gui_messages {
        vec![
            Request::Read(ReadRequest {
                layer: Layer::Ram,
                keys: connect_read_keys(),
            }),
            Request::MessagesOn(MessageSet::Gui),
            Request::VersionPoll,
        ]
    } else {
        vec![Request::VersionPoll]
    }
}

/// The request that the program makes after `event`: the raw measurements (RAM only),
/// only after a recording has started and only when their switch is on. A failed
/// recording starts nothing.
pub(crate) fn request_after_event(event: &Event, options: DeviceOptions) -> Option<Request> {
    (options.raw_measurements && matches!(event, Event::RecordingStarted(_)))
        .then_some(Request::MessagesOn(MessageSet::Raw))
}

/// Gives each request its own tag.
pub(crate) fn tag_requests(requests: Vec<Request>) -> (TagIssuer, Vec<(Tag, Request)>) {
    let mut issuer = TagIssuer::default();
    let tagged = requests
        .into_iter()
        .map(|request| (issuer.issue(), request))
        .collect();
    (issuer, tagged)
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
    /// The configuration of the receiver.
    Configuration,
    /// The message table.
    Messages,
    /// The live rtklib2 SPP solution next to the receiver solution (RR-34).
    Rtklib2,
}

impl View {
    const ALL: [(View, &'static str); 7] = [
        (View::Receiver, "Fix and sky"),
        (View::Signals, "Signals"),
        (View::Dashboard, "Dashboard"),
        (View::Device, "Device"),
        (View::Configuration, "Configuration"),
        (View::Messages, "Messages"),
        (View::Rtklib2, "rtklib2"),
    ];
}

/// The state of the program.
pub(crate) struct App {
    ctx: egui::Context,
    connection: ConnectionPanel,
    options: DeviceOptions,
    view: View,
    reference: Reference,
    /// The switch "rtklib2 SPP". It stays across connections (RR-34).
    spp_switch: SppSwitch,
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
            spp_switch: SppSwitch::new(),
            session: None,
            model: Model::new(),
        }
    }

    fn connect(&mut self, path: String, baud_rate: u32) {
        let ctx = self.ctx.clone();
        let (issuer, startup) = tag_requests(startup_requests(self.options));
        match SessionHandle::spawn(
            path.clone(),
            baud_rate,
            startup.clone(),
            Box::new(move || ctx.request_repaint()),
        ) {
            Ok(handle) => {
                self.model.begin_connect(&path, issuer, &startup);
                self.session = Some(handle);
                let steps = self.spp_switch.on_connect();
                self.do_spp_steps(steps);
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

    /// Queues requests that the model made, in order.
    fn queue_all(&mut self, requests: Vec<(Tag, Request)>) {
        for (tag, request) in requests {
            self.send(Command::Queue(tag, request));
        }
    }

    /// Queues a request of the program itself (not of a user action) and notes what it
    /// is for.
    fn queue_automatic(&mut self, request: Request) {
        if self.session.is_some() {
            let tag = self.model.issue_tag();
            self.model.note_request(tag, &request);
            self.send(Command::Queue(tag, request));
        }
    }

    /// Does the steps of the SPP switch. `RawOutputsOn` is the one request that the SPP
    /// code makes (the RAM-only VALSET of the two message outputs).
    fn do_spp_steps(&mut self, steps: Vec<SwitchStep>) {
        for step in steps {
            match step {
                SwitchStep::Start(run) => {
                    self.model.spp.start(run);
                    self.send(Command::StartSpp(run));
                }
                SwitchStep::Stop => {
                    self.model.spp.stop();
                    self.send(Command::StopSpp);
                }
                SwitchStep::RawOutputsOn => self.queue_automatic(spp_outputs_request()),
            }
        }
    }

    /// A button of the configuration screen that needs tags. The model builds the
    /// requests; only these three buttons can, with the confirm of a dialog.
    fn do_config_button(&mut self, button: ConfigButton) {
        if self.session.is_none() {
            return;
        }
        let model = &mut self.model;
        let requests = match button {
            ConfigButton::Read => model.config.press_read(&mut model.tags),
            ConfigButton::Write => model.config.press_write(&mut model.tags),
            ConfigButton::ConfirmOk => model.config.confirm_ok(&mut model.tags),
        };
        self.queue_all(requests);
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
            let automatic = request_after_event(&event, self.options);
            ended |= self.model.apply(event);
            if let Some(request) = automatic {
                self.queue_automatic(request);
            }
            let follow_up = self.model.take_outbox();
            self.queue_all(follow_up);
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
        let now = Instant::now();
        if wants_idle_repaint(self.session.is_some(), &self.model.live, now)
            || self.model.spp.any_fresh(now)
        {
            ctx.request_repaint_after(IDLE_REPAINT);
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.draw(ui);
    }
}

impl App {
    /// Draws the window and does the actions of the user. `App::ui` calls it; tests call
    /// it without an `eframe::Frame`.
    fn draw(&mut self, ui: &mut egui::Ui) {
        let mut action = None;
        let mut config_button = None;
        let mut spp_change = None;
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
                View::Configuration => {
                    config_button = config::show(ui, &mut self.model.config, self.model.connected);
                }
                View::Messages => {
                    messages::show(
                        ui,
                        &self.model.counts,
                        self.model.stats.as_ref(),
                        view_time,
                        ended,
                    );
                }
                View::Rtklib2 => {
                    spp_change = rtklib2::show(
                        ui,
                        &self.model.spp,
                        &self.model.history,
                        self.spp_switch.is_on(),
                        self.model.connected,
                        view_time,
                        now,
                    );
                }
            }
        });
        if let Some(action) = action {
            self.do_action(action);
        }
        if let Some(button) = config_button {
            self.do_config_button(button);
        }
        if let Some(on) = spp_change {
            let steps = self.spp_switch.set(on, self.session.is_some());
            self.do_spp_steps(steps);
        }
    }
}

// The draw tests rely on two checks that are on only in a build with debug assertions:
// the id clash check of egui 0.38.0, which is on by default only then (`warn_on_id_clash`
// is `cfg!(debug_assertions)`, `egui-0.38.0/src/memory/mod.rs:347`; the option can be read
// at run time, the check itself has no `cfg`), and the 10 s lock check of epaint 0.38.0,
// which exists only then (`epaint-0.38.0/src/mutex.rs:99` and `:107`). Without debug
// assertions a second lock on one thread waits for ever when one of the two locks is a
// write lock, so a test would hang and not fail. So this module is not built in a test
// build without debug assertions (for example `cargo test --release`); such a run has
// none of the draw tests.
#[cfg(all(test, debug_assertions))]
mod draw_tests;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::StreamStats;
    use rtklib2_formats::ubx::ack::AckNak;
    use rtklib2_formats::ubx::cfg::ValGetResult;
    use rtklib2_formats::ubx::{Frame, Message, ReaderStats};

    pub(super) fn ver_decoded() -> Decoded {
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
        model.begin_connect("/dev/x", TagIssuer::default(), &[]);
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

    /// A model that is connected, with the startup requests of `requests` (tags 0, 1, ..).
    fn connected_model(requests: Vec<Request>) -> Model {
        let (issuer, startup) = tag_requests(requests);
        let mut model = Model::new();
        model.begin_connect("/dev/x", issuer, &startup);
        model
    }

    fn ack_event(tag: u64, outcome: AckOutcome, uncertain: bool) -> Event {
        Event::Report(RequestReport {
            tag: Tag::test(tag),
            class_id: Some((0x06, 0x8a)),
            outcome: RequestOutcome::Ack(outcome),
            uncertain,
        })
    }

    // The report of a request takes the purpose of its tag, not the place in a queue. A
    // report of an unknown tag still gets a text.
    #[test]
    fn report_events_give_the_status_of_the_request_with_that_tag() {
        let mut model = connected_model(vec![
            Request::MessagesOn(MessageSet::Gui),
            Request::MessagesOn(MessageSet::Raw),
        ]);
        // The second request is answered first: the text follows the tag.
        model.apply(ack_event(1, AckOutcome::Acked, false));
        assert_eq!(
            model.status,
            "Raw measurements in RAM: acknowledged by the receiver"
        );
        model.apply(ack_event(0, AckOutcome::Rejected, false));
        assert_eq!(
            model.status,
            "GUI messages in RAM: rejected by the receiver"
        );
        model.apply(ack_event(9, AckOutcome::NoAnswer, false));
        assert_eq!(
            model.status,
            "Message 0x06 0x8a: no answer from the receiver within 2 s"
        );
        model.apply(Event::SendFailed("busy".to_owned()));
        assert_eq!(model.status, "Cannot send a frame: busy");
    }

    // The NAK message and the report come in this order from the session; the report
    // gives the last status text.
    #[test]
    fn the_report_text_follows_the_nak_message() {
        let mut model = connected_model(vec![Request::MessagesOn(MessageSet::Gui)]);
        model.apply(Event::Message(
            Decoded::AckNak(AckNak { class: 6, id: 0x8a }),
            Instant::now(),
        ));
        model.apply(ack_event(0, AckOutcome::Rejected, false));
        assert_eq!(
            model.status,
            "GUI messages in RAM: rejected by the receiver"
        );
    }

    // The version poll gives no status text of its own, and the write of a frame that
    // does not wait is no news; a request that was not sent says why.
    #[test]
    fn sent_and_version_poll_reports_do_not_change_the_status_and_not_sent_does() {
        let mut model = connected_model(vec![
            Request::VersionPoll,
            Request::MessagesOn(MessageSet::Gui),
        ]);
        model.status = "before".to_owned();
        model.apply(Event::Report(RequestReport {
            tag: Tag::test(0),
            class_id: Some((0x0a, 0x04)),
            outcome: RequestOutcome::Sent,
            uncertain: false,
        }));
        assert_eq!(model.status, "before");
        model.apply(Event::Report(RequestReport {
            tag: Tag::test(1),
            class_id: None,
            outcome: RequestOutcome::NotSent("more than 64 items".to_owned()),
            uncertain: false,
        }));
        assert_eq!(
            model.status,
            "GUI messages in RAM: not sent: more than 64 items"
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
        model.begin_connect("/dev/x", TagIssuer::default(), &[]);
        assert!(model.live.dop.is_none(), "a new connection clears the data");
    }

    #[test]
    fn both_switches_start_on() {
        let options = DeviceOptions::default();
        assert!(options.gui_messages);
        assert!(options.raw_measurements);
    }

    // An uncertain answer says so; "no answer" has no clause. The clause names a message,
    // not a write (a VALGET is a read), RR-25 D9.
    #[test]
    fn an_uncertain_answer_has_the_clause() {
        let mut model = connected_model(vec![
            Request::MessagesOn(MessageSet::Raw),
            Request::MessagesOn(MessageSet::Raw),
        ]);
        model.apply(ack_event(0, AckOutcome::Acked, true));
        assert_eq!(
            model.status,
            "Raw measurements in RAM: acknowledged by the receiver (not certain: an earlier message of the same kind had no answer)"
        );
        model.apply(ack_event(1, AckOutcome::Rejected, true));
        assert_eq!(
            model.status,
            "Raw measurements in RAM: rejected by the receiver (not certain: an earlier message of the same kind had no answer)"
        );
    }

    fn hand_made_options() -> [DeviceOptions; 4] {
        let option = |gui_messages, raw_measurements| DeviceOptions {
            gui_messages,
            raw_measurements,
        };
        [
            option(true, true),
            option(true, false),
            option(false, true),
            option(false, false),
        ]
    }

    // S2 (RR-25, D7), part 1: for the four values of the switches the startup requests
    // are exactly the list of D4. The eight keys are the Key IDs of 6.9.11, written by
    // hand: the six of the GUI, then RXM-RAWX and RXM-SFRBX.
    #[test]
    fn s2_the_startup_requests_are_the_list_of_the_record() {
        let msgout_keys: Vec<KeyId> = [
            0x2091_0009,
            0x2091_0036,
            0x2091_003b,
            0x2091_0018,
            0x2091_0348,
            0x2091_035c,
            0x2091_02a7,
            0x2091_0234,
        ]
        .into_iter()
        .map(KeyId::new)
        .collect();
        for options in hand_made_options() {
            let expected = if options.gui_messages {
                vec![
                    Request::Read(ReadRequest {
                        layer: Layer::Ram,
                        keys: msgout_keys.clone(),
                    }),
                    Request::MessagesOn(MessageSet::Gui),
                    Request::VersionPoll,
                ]
            } else {
                vec![Request::VersionPoll]
            };
            assert_eq!(startup_requests(options), expected, "{options:?}");
        }
    }

    /// The name of an event kind. The `match` has no catch-all arm: a new kind of event
    /// does not compile until this test knows it (S2).
    fn event_kind(event: &Event) -> &'static str {
        match event {
            Event::Opened => "opened",
            Event::Message(..) => "message",
            Event::Stats(_) => "stats",
            Event::Report(_) => "report",
            Event::SendFailed(_) => "send failed",
            Event::RecordingStarted(_) => "recording started",
            Event::RecordingStopped { .. } => "recording stopped",
            Event::RecordingFailed(_) => "recording failed",
            Event::Disconnected(_) => "disconnected",
            Event::Spp(_) => "spp",
        }
    }

    /// One event of each kind, and a report of each outcome.
    fn all_events() -> Vec<Event> {
        let report = |outcome| {
            Event::Report(RequestReport {
                tag: Tag::test(0),
                class_id: Some((0x06, 0x8b)),
                outcome,
                uncertain: false,
            })
        };
        let stats = StreamStats {
            bytes_read: 0,
            reader: ReaderStats::default(),
            dropped_events: 0,
            recorded_bytes: 0,
        };
        vec![
            Event::Opened,
            Event::Message(ver_decoded(), Instant::now()),
            Event::Stats(stats),
            report(RequestOutcome::Sent),
            report(RequestOutcome::Ack(AckOutcome::Acked)),
            report(RequestOutcome::Ack(AckOutcome::Rejected)),
            report(RequestOutcome::Ack(AckOutcome::NoAnswer)),
            report(RequestOutcome::Read(ValGetResult {
                answer: None,
                outcome: AckOutcome::Acked,
            })),
            report(RequestOutcome::NotSent("x".to_owned())),
            Event::SendFailed("x".to_owned()),
            Event::RecordingStarted(PathBuf::from("a.ubx")),
            Event::RecordingStopped {
                path: PathBuf::from("a.ubx"),
                bytes: 0,
            },
            Event::RecordingFailed("x".to_owned()),
            Event::Spp(crate::live_spp::tests::update(
                1,
                Vec::new(),
                Instant::now(),
            )),
            Event::Disconnected("x".to_owned()),
        ]
    }

    // S2, part 2: for every kind of event and every value of the switches the request
    // after the event is none, or the RAM-only raw message switch after a started
    // recording with its switch on. No result is a request of a user action.
    #[test]
    fn s2_no_event_makes_a_user_request() {
        let events = all_events();
        let mut kinds: Vec<&str> = events.iter().map(event_kind).collect();
        kinds.sort_unstable();
        kinds.dedup();
        assert_eq!(kinds.len(), 10, "every kind of event is in the list");
        for options in hand_made_options() {
            for event in &events {
                let request = request_after_event(event, options);
                let started = matches!(event, Event::RecordingStarted(_));
                match request {
                    None => assert!(!(started && options.raw_measurements), "{event:?}"),
                    Some(request) => {
                        assert!(started && options.raw_measurements, "{event:?}");
                        assert_eq!(request, Request::MessagesOn(MessageSet::Raw));
                    }
                }
            }
        }
    }

    // MT1: the raw VALSET follows a started recording only when its switch is on; no
    // other event makes it, in particular not a failed recording.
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
            request_after_event(&started, on),
            Some(Request::MessagesOn(MessageSet::Raw))
        );
        assert!(request_after_event(&started, off).is_none());
        let failed = Event::RecordingFailed("Cannot create a.ubx".to_owned());
        assert!(request_after_event(&failed, on).is_none());
    }

    // The connect read has its own identity: a screen read and a later read that the
    // program makes are not taken for it, and each report reaches its own owner.
    #[test]
    fn the_connect_read_and_a_screen_read_each_reach_their_own_owner() {
        let (issuer, startup) = tag_requests(startup_requests(DeviceOptions::default()));
        let connect_tag = startup[0].0;
        assert!(matches!(startup[0].1, Request::Read(_)));
        let mut model = Model::new();
        model.begin_connect("/dev/x", issuer, &startup);
        // The screen reads all four layers while the connect read is still open.
        let screen = model.config.press_read(&mut model.tags);
        let ram_tag = screen[0].0;
        let eight: Vec<_> = connect_read_keys();
        let pairs: Vec<_> = eight
            .iter()
            .map(|id| {
                (
                    *id,
                    rtklib2_formats::ubx::cfg::RawValue::new(
                        rtklib2_formats::ubx::cfg::ValueSize::One,
                        1,
                    )
                    .unwrap(),
                )
            })
            .collect();
        let answer = |layer, items| {
            RequestOutcome::Read(ValGetResult {
                answer: Some(rtklib2_formats::ubx::cfg::ValGet {
                    layer,
                    position: 0,
                    items,
                }),
                outcome: AckOutcome::Acked,
            })
        };
        let report = |tag, outcome| {
            Event::Report(RequestReport {
                tag,
                class_id: None,
                outcome,
                uncertain: false,
            })
        };
        // The screen's RAM answer first: it is not the connect read.
        model.apply(report(ram_tag, answer(Layer::Ram, pairs.clone())));
        assert_eq!(model.status, "Read of RAM: acknowledged by the receiver");
        assert!(model.config.has_ram_read());
        assert!(
            !model
                .config
                .preset_active(crate::config_model::Preset::MessagesBeforeConnect)
        );
        // Now the connect read: it fills P4 and has its own status text.
        model.apply(report(connect_tag, answer(Layer::Ram, pairs)));
        assert_eq!(
            model.status,
            "Read at connect: acknowledged by the receiver"
        );
        assert!(
            model
                .config
                .preset_active(crate::config_model::Preset::MessagesBeforeConnect)
        );
        // A later read that the program makes is not the connect read: no owner takes
        // it, and the data of P4 do not change.
        let later = model.issue_tag();
        model.note_request(
            later,
            &Request::Read(ReadRequest {
                layer: Layer::Ram,
                keys: eight,
            }),
        );
        model.apply(report(later, read_failed()));
        assert_eq!(
            model.status,
            "Message: no answer from the receiver within 2 s"
        );
        assert!(
            model
                .config
                .preset_active(crate::config_model::Preset::MessagesBeforeConnect)
        );
    }

    fn read_failed() -> RequestOutcome {
        RequestOutcome::Read(ValGetResult {
            answer: None,
            outcome: AckOutcome::NoAnswer,
        })
    }

    // What the user sees when a startup request gets `NotSent`: "Connected" from
    // `Opened`, then the text of the report replaces it (the session sends `Opened`
    // first).
    #[test]
    fn a_startup_request_that_was_not_sent_shows_its_reason_after_connected() {
        let mut model = connected_model(vec![Request::MessagesOn(MessageSet::Gui)]);
        model.apply(Event::Opened);
        assert_eq!(model.status, "Connected");
        model.apply(Event::Report(RequestReport {
            tag: Tag::test(0),
            class_id: None,
            outcome: RequestOutcome::NotSent("more than 64 items".to_owned()),
            uncertain: false,
        }));
        assert_eq!(
            model.status,
            "GUI messages in RAM: not sent: more than 64 items"
        );
    }

    // The configuration screen waits while a request has no report. A disconnect, and a
    // thread that ends without the last event, both give every such request its
    // `NotSent`, so the screen is not blocked for ever.
    #[test]
    fn the_busy_state_ends_at_a_disconnect_and_at_the_end_of_the_thread() {
        for last in [
            Some(Event::Disconnected("Disconnected: gone".to_owned())),
            None,
        ] {
            let mut model = connected_model(vec![Request::VersionPoll]);
            let requests = model.config.press_read(&mut model.tags);
            assert_eq!(requests.len(), 4);
            assert!(model.config.busy());
            match last {
                Some(event) => {
                    model.apply(event);
                }
                None => model.thread_ended(),
            }
            assert!(!model.config.busy());
        }
    }

    // The model sends only polls after a report: a read-back is a `Read` by its type, and
    // a connect read of the program has no follow-up.
    #[test]
    fn the_model_follow_ups_after_a_report_are_reads_only() {
        let mut model = connected_model(startup_requests(DeviceOptions::default()));
        model.apply(Event::Report(RequestReport {
            tag: Tag::test(0),
            class_id: Some((0x06, 0x8b)),
            outcome: RequestOutcome::Read(ValGetResult {
                answer: None,
                outcome: AckOutcome::NoAnswer,
            }),
            uncertain: false,
        }));
        assert!(model.take_outbox().is_empty());
        assert_eq!(
            model.status,
            "Read at connect: no answer from the receiver within 2 s"
        );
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
        model.begin_connect("/dev/x", TagIssuer::default(), &[]);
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

    // T11 (RR-34): an SPP update of the current run and a NAV-PVT of the same epoch give one
    // difference sample in the history, in both orders of arrival; an update of another
    // run gives none; the status text does not change and no request follows the event.
    #[test]
    fn spp_events_reach_the_model_and_pairs_reach_the_history() {
        use crate::live_spp::SppRun;
        use crate::live_spp::tests::{ecef, pvt as fix, solved, update};
        let now = Instant::now();
        let fix_message = |itow| Decoded::NavPvt(Box::new(fix(itow, true, Some(0.0))));
        let spp_event =
            |run| Event::Spp(update(run, vec![solved(1.0, ecef(1e-5, 0.0, 10.0))], now));
        // The NAV-PVT first.
        let mut model = connected_model(Vec::new());
        model.spp.start(SppRun::test(1));
        let status = model.status.clone();
        model.apply(Event::Message(fix_message(1000), now));
        assert_eq!(model.history.differences(now).count(), 0);
        let event = spp_event(1);
        assert_eq!(request_after_event(&event, DeviceOptions::default()), None);
        assert!(!model.apply(event));
        let samples: Vec<_> = model.history.differences(now).collect();
        assert_eq!(samples.len(), 1);
        // The point is 1e-5 deg north of the fix: 1.1057 m (T7 of `history.rs`).
        assert!((samples[0].1.north - 1.1057).abs() < 1e-3, "{samples:?}");
        assert_eq!(model.status, status);
        // The solution first.
        let mut model = connected_model(Vec::new());
        model.spp.start(SppRun::test(1));
        model.apply(spp_event(1));
        assert_eq!(model.history.differences(now).count(), 0);
        model.apply(Event::Message(fix_message(1000), now));
        assert_eq!(model.history.differences(now).count(), 1);
        assert_eq!(model.status, status);
        // Another run: nothing.
        let mut model = connected_model(Vec::new());
        model.spp.start(SppRun::test(2));
        model.apply(Event::Message(fix_message(1000), now));
        model.apply(spp_event(1));
        assert_eq!(model.history.differences(now).count(), 0);
        assert!(model.spp.newest().is_none());
        assert!(model.take_outbox().is_empty());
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
        model.begin_connect("/dev/x", TagIssuer::default(), &[]);
        model.thread_ended();
        assert!(!model.connected);
        assert!(model.status.starts_with("Disconnected"));
    }
}
