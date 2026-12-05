//! The connection to the receiver: one I/O thread per connection.
//!
//! The logic has no thread and no port, so tests drive it:
//!
//! - [`SessionCore`] turns bytes into decoded messages, keeps the send queue of UBX
//!   frames and the [`AckWaiter`] that matches each CFG frame with its answer;
//! - [`FastEmptyReads`] finds a port that gives no data and does not wait;
//! - [`Session`] runs the loop over any [`ByteLink`] and sends [`Event`]s;
//! - [`SessionHandle`] owns the thread and the channels of the program.
//!
//! Read contract of the port (`SerialPort::read`): `Ok(0)` only means "no data yet";
//! any `Err` means the port is gone, so the session stops at the first `Err`. A failed
//! write is not sent again.
//!
//! Every UBX frame that the session writes goes through the queue of [`SessionCore`]
//! (RR-23, planner comment 19116): the next frame goes out only when the waiter is
//! ready, so a CFG frame blocks the frames behind it until its UBX-ACK-ACK, its
//! UBX-ACK-NAK or the timeout. The raw bytes of [`Command::Send`] do not use the queue.
//! On disconnect the queue and the waiter are dropped with the session; a new
//! connection starts with an empty queue.

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, Sender, SyncSender, TryRecvError, TrySendError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use rtklib2_formats::ubx::cfg::{
    self, AckOutcome, AckWaiter, DEFAULT_ACK_TIMEOUT, KeyInfo, Layers, keys,
};
use rtklib2_formats::ubx::mon::MonVer;
use rtklib2_formats::ubx::{Frame, FrameReader, Message, ReaderStats};
use rtklib2_stream::Error;
use rtklib2_stream::serial::{SerialPort, SerialSettings};

use crate::message::Decoded;
use crate::recorder::Recorder;

/// Slots of the channel from the I/O thread to the user interface (start value of
/// RR-22, `untested`). When the channel is full, an event is dropped and counted.
pub(crate) const EVENT_CHANNEL_SIZE: usize = 1024;

/// After this many fast empty reads in a row the port is taken as gone (start value of
/// the planner change of RR-22, `untested`).
pub(crate) const MAX_FAST_EMPTY_READS: u32 = 100;

/// Size of the buffer of one read of the port.
const READ_BUFFER_SIZE: usize = 4096;

/// Text of the disconnect after [`MAX_FAST_EMPTY_READS`] fast empty reads.
const NO_DATA_TEXT: &str =
    "Disconnected: the port gives no data and does not wait (receiver removed?)";

/// Name of the I/O thread.
const THREAD_NAME: &str = "rtklib2-io";

/// The value of a `CFG-MSGOUT` item that turns a message on: it is sent once for every
/// navigation solution (UBX-22008968 R01, 6.9.11: "output rate of the message", 1
/// means every epoch).
const MSGOUT_ON: f64 = 1.0;

/// The `CFG-MSGOUT-*_USB` items that the panels need: NAV-PVT, NAV-HPPOSLLH, NAV-DOP,
/// NAV-SAT and NAV-SIG (decision 3 of RR-23), and MON-RF for the device panel (decision
/// D1 of RR-24; 3.14.9: MON-RF is periodic or polled, 6.9.11: the value 1 gives one
/// message for each navigation solution).
const GUI_MESSAGE_ITEMS: [KeyInfo; 6] = [
    keys::MSGOUT_UBX_NAV_PVT_USB,
    keys::MSGOUT_UBX_NAV_HPPOSLLH_USB,
    keys::MSGOUT_UBX_NAV_DOP_USB,
    keys::MSGOUT_UBX_NAV_SAT_USB,
    keys::MSGOUT_UBX_NAV_SIG_USB,
    keys::MSGOUT_UBX_MON_RF_USB,
];

/// The `CFG-MSGOUT-*_USB` items of the raw measurements: RXM-RAWX and RXM-SFRBX
/// (decision 3 of RR-23).
const RAW_MESSAGE_ITEMS: [KeyInfo; 2] = [
    keys::MSGOUT_UBX_RXM_RAWX_USB,
    keys::MSGOUT_UBX_RXM_SFRBX_USB,
];

/// One UBX-CFG-VALSET to the RAM layer only, that sets every item to [`MSGOUT_ON`].
/// The program never writes BBR or Flash on its own.
fn msgout_frame(items: &[KeyInfo]) -> Result<Frame, rtklib2_formats::Error> {
    let mut values = Vec::with_capacity(items.len());
    for item in items {
        values.push((item.id, item.raw_from_number(MSGOUT_ON)?));
    }
    let ram_only = Layers {
        ram: true,
        bbr: false,
        flash: false,
    };
    cfg::valset(ram_only, &values)
}

/// The VALSET that turns on the messages of the panels, in RAM.
pub(crate) fn gui_messages_frame() -> Result<Frame, rtklib2_formats::Error> {
    msgout_frame(&GUI_MESSAGE_ITEMS)
}

/// The VALSET that turns on RXM-RAWX and RXM-SFRBX, in RAM.
pub(crate) fn raw_measurements_frame() -> Result<Frame, rtklib2_formats::Error> {
    msgout_frame(&RAW_MESSAGE_ITEMS)
}

/// The poll of UBX-MON-VER (`B5 62 0A 04 00 00 0E 34`, 3.14.15).
pub(crate) fn mon_ver_poll() -> Frame {
    Frame::poll(MonVer::CLASS, MonVer::ID)
}

/// Counts the fast empty reads in a row.
///
/// A fast empty read gives no data after less than half of the read timeout. On
/// Windows a removed USB receiver may give such reads for ever and never an error.
#[derive(Clone, Debug, Default)]
pub(crate) struct FastEmptyReads {
    count: u32,
}

impl FastEmptyReads {
    /// Notes one read: `bytes` is the number of bytes that it gave, `elapsed` the
    /// measured time of the read and `read_timeout` the timeout of the open port.
    /// Returns `true` when the port must be taken as gone.
    pub(crate) fn observe(
        &mut self,
        bytes: usize,
        elapsed: Duration,
        read_timeout: Duration,
    ) -> bool {
        if bytes == 0 && elapsed < read_timeout / 2 {
            self.count += 1;
        } else {
            self.count = 0;
        }
        self.count >= MAX_FAST_EMPTY_READS
    }

    /// The number of fast empty reads in a row.
    #[cfg(test)]
    pub(crate) fn count(&self) -> u32 {
        self.count
    }
}

/// Counters of the byte stream, sent to the user interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct StreamStats {
    /// Bytes read from the port.
    pub(crate) bytes_read: u64,
    /// Counters of the frame reader.
    pub(crate) reader: ReaderStats,
    /// Events that were dropped because the channel was full.
    pub(crate) dropped_events: u64,
    /// Bytes written to the recording file (0 when nothing is recorded).
    pub(crate) recorded_bytes: u64,
}

/// The outcome of one CFG frame, with the class and id of the frame that waited.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct AckReport {
    /// Class of the frame that waited.
    pub(crate) class: u8,
    /// Id of the frame that waited.
    pub(crate) id: u8,
    /// How the wait ended.
    pub(crate) outcome: AckOutcome,
    /// The outcome is `Acked` or `Rejected`, but an earlier frame of the same class and
    /// id of this session had no answer. An UBX-ACK names only class and id (3.9), so
    /// it may be the late answer of the earlier frame: the outcome is not certain.
    pub(crate) uncertain: bool,
}

/// What the I/O thread tells the user interface.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Event {
    /// The port is open and the version poll is queued.
    Opened,
    /// A frame came in, at the given time.
    Message(Decoded, Instant),
    /// New counters.
    Stats(StreamStats),
    /// The answer to a CFG frame: UBX-ACK-ACK, UBX-ACK-NAK or the timeout.
    Ack(AckReport),
    /// A queued frame could not be sent; it stays first in the queue.
    SendFailed(String),
    /// The recording to this file started.
    RecordingStarted(PathBuf),
    /// The recording stopped; the file holds this many bytes.
    RecordingStopped {
        /// The file.
        path: PathBuf,
        /// Bytes written.
        bytes: u64,
    },
    /// The recording failed and stopped; the connection goes on.
    RecordingFailed(String),
    /// The connection ended. The text says why. This is the last event.
    Disconnected(String),
}

/// What the user interface tells the I/O thread.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Command {
    /// Write these raw bytes to the port at once. They do not use the send queue or
    /// the waiter; this is for the RTCM 3 forward (task P4.5).
    #[allow(dead_code, reason = "task P4.5 adds the code that sends this command")]
    Send(Vec<u8>),
    /// Put this UBX frame at the end of the send queue.
    SendUbx(Frame),
    /// Record every byte that is read to this file.
    StartRecording(PathBuf),
    /// Stop the recording and flush the file.
    StopRecording,
    /// End the connection.
    Disconnect,
}

/// A byte source and sink: the port, or a fake in a test.
pub(crate) trait ByteLink {
    /// Reads bytes; the contract of `SerialPort::read`.
    fn read(&mut self, buffer: &mut [u8]) -> Result<usize, Error>;
    /// Writes all of `bytes`.
    fn write_all(&mut self, bytes: &[u8]) -> Result<(), Error>;
}

impl ByteLink for SerialPort {
    fn read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        SerialPort::read(self, buffer)
    }

    fn write_all(&mut self, bytes: &[u8]) -> Result<(), Error> {
        SerialPort::write_all(self, bytes)
    }
}

/// What one chunk of bytes gave.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Received {
    /// The frames that are complete now, decoded.
    pub(crate) decoded: Vec<Decoded>,
    /// The CFG frames that were answered by these bytes.
    pub(crate) reports: Vec<AckReport>,
}

/// The part of the session that needs no port and no thread.
pub(crate) struct SessionCore {
    reader: FrameReader,
    bytes_read: u64,
    fast_empty: FastEmptyReads,
    waiter: AckWaiter,
    queue: VecDeque<Frame>,
    /// Class and id of the frame that the waiter waits for.
    waiting: Option<(u8, u8)>,
    /// Class and id of every frame of this session whose wait ended with `NoAnswer`.
    unanswered: Vec<(u8, u8)>,
}

impl SessionCore {
    /// A new core with no data and an empty queue.
    pub(crate) fn new() -> SessionCore {
        SessionCore {
            reader: FrameReader::new(),
            bytes_read: 0,
            fast_empty: FastEmptyReads::default(),
            waiter: AckWaiter::new(DEFAULT_ACK_TIMEOUT),
            queue: VecDeque::new(),
            waiting: None,
            unanswered: Vec::new(),
        }
    }

    /// Puts a frame at the end of the send queue.
    pub(crate) fn queue_frame(&mut self, frame: Frame) {
        self.queue.push_back(frame);
    }

    /// The number of frames in the queue.
    #[cfg(test)]
    pub(crate) fn queued(&self) -> usize {
        self.queue.len()
    }

    /// The report of an outcome of the waiter: the frame that waited ends its wait.
    fn report(&mut self, outcome: AckOutcome) -> Option<AckReport> {
        let (class, id) = self.waiting.take()?;
        let uncertain = match outcome {
            AckOutcome::NoAnswer => {
                if !self.unanswered.contains(&(class, id)) {
                    self.unanswered.push((class, id));
                }
                false
            }
            AckOutcome::Acked | AckOutcome::Rejected => self.unanswered.contains(&(class, id)),
        };
        Some(AckReport {
            class,
            id,
            outcome,
            uncertain,
        })
    }

    /// Takes bytes from the port that arrived at `now` (time since the connect) and
    /// returns the frames that are complete now. Each frame goes to the waiter first
    /// and then to the decoder (planner comment 19116, step (a)).
    pub(crate) fn push_bytes(&mut self, bytes: &[u8], now: Duration) -> Received {
        self.bytes_read += bytes.len() as u64;
        self.reader.push(bytes);
        let mut received = Received {
            decoded: Vec::new(),
            reports: Vec::new(),
        };
        while let Some(frame) = self.reader.next_frame() {
            if let Some(outcome) = self.waiter.on_frame(&frame, now)
                && let Some(report) = self.report(outcome)
            {
                received.reports.push(report);
            }
            received.decoded.push(Decoded::from_frame(&frame));
        }
        received
    }

    /// Step (b): ends the wait when the timeout has come.
    pub(crate) fn poll(&mut self, now: Duration) -> Option<AckReport> {
        let outcome = self.waiter.poll(now)?;
        self.report(outcome)
    }

    /// Step (c): gives the first frame of the queue when the waiter is ready, and tells
    /// the waiter that it is sent. The caller writes the frame. Returns `Ok(None)` when
    /// the queue is empty or the waiter is not ready. When the waiter refuses the
    /// frame, it stays first in the queue; this cannot happen after `ready` was true.
    pub(crate) fn next_to_send(
        &mut self,
        now: Duration,
    ) -> Result<Option<Frame>, rtklib2_formats::Error> {
        if !self.waiter.ready(now) {
            return Ok(None);
        }
        let Some(frame) = self.queue.front() else {
            return Ok(None);
        };
        self.waiter.sent(frame, now)?;
        // `ready` was true before `sent`, so it is false now only when the frame waits.
        let (class, id) = (frame.class(), frame.id());
        if !self.waiter.ready(now) {
            self.waiting = Some((class, id));
        }
        Ok(self.queue.pop_front())
    }

    /// Notes the result of one read; returns the reason to disconnect, if any.
    pub(crate) fn note_read(
        &mut self,
        bytes: usize,
        elapsed: Duration,
        read_timeout: Duration,
    ) -> Option<&'static str> {
        self.fast_empty
            .observe(bytes, elapsed, read_timeout)
            .then_some(NO_DATA_TEXT)
    }

    /// The counters of the stream; the caller adds the other fields.
    pub(crate) fn counters(&self) -> (u64, ReaderStats) {
        (self.bytes_read, self.reader.stats())
    }
}

/// Sends events to the user interface through a bounded channel.
pub(crate) struct EventSink {
    sender: SyncSender<Event>,
    dropped: u64,
    repaint: Box<dyn Fn() + Send>,
}

impl EventSink {
    /// A sink; `repaint` wakes the user interface after an event.
    pub(crate) fn new(sender: SyncSender<Event>, repaint: Box<dyn Fn() + Send>) -> EventSink {
        EventSink {
            sender,
            dropped: 0,
            repaint,
        }
    }

    /// Events dropped so far.
    pub(crate) fn dropped(&self) -> u64 {
        self.dropped
    }

    /// Sends an event; when the channel is full, drops it and counts it. It does not
    /// tell whether the user interface is gone: the loop ends when the command channel
    /// closes, and only `Session::start` checks the result of `send_reliable`.
    pub(crate) fn send_lossy(&mut self, event: Event) {
        if let Err(TrySendError::Full(_)) = self.sender.try_send(event) {
            self.dropped += 1;
        }
        (self.repaint)();
    }

    /// Sends an event that must arrive; waits while the channel is full (and wakes the
    /// user interface first, so that it drains the channel). Wakes it again after the
    /// send. Returns `false` when the user interface is gone.
    pub(crate) fn send_reliable(&mut self, event: Event) -> bool {
        let sent = match self.sender.try_send(event) {
            Ok(()) => true,
            Err(TrySendError::Full(event)) => {
                (self.repaint)();
                self.sender.send(event).is_ok()
            }
            Err(TrySendError::Disconnected(_)) => false,
        };
        (self.repaint)();
        sent
    }
}

/// Result of one step of the loop.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Flow {
    /// Go on.
    Continue,
    /// The connection ends, for this reason.
    Stop(String),
}

/// The loop over a link: commands in, bytes in, events out.
pub(crate) struct Session<L: ByteLink> {
    link: L,
    core: SessionCore,
    sink: EventSink,
    recorder: Option<Recorder>,
    commands: Receiver<Command>,
    read_timeout: Duration,
    /// The time of the connect: the clock of the waiter counts from here.
    started: Instant,
    /// Frames that go out first, before the version poll.
    startup: Vec<Frame>,
}

impl<L: ByteLink> Session<L> {
    /// A session over `link`; `read_timeout` is the read timeout of the open port.
    /// `startup` frames are queued before the version poll.
    pub(crate) fn new(
        link: L,
        sink: EventSink,
        commands: Receiver<Command>,
        read_timeout: Duration,
        startup: Vec<Frame>,
    ) -> Session<L> {
        Session {
            link,
            core: SessionCore::new(),
            sink,
            recorder: None,
            commands,
            read_timeout,
            started: Instant::now(),
            startup,
        }
    }

    /// Queues the startup frames and the version poll, sends what the queue lets out
    /// and tells the user interface that the port is open.
    pub(crate) fn start(&mut self) -> Flow {
        let started = self.started;
        self.start_with(&|| started.elapsed())
    }

    fn start_with(&mut self, clock: &dyn Fn() -> Duration) -> Flow {
        for frame in std::mem::take(&mut self.startup) {
            self.core.queue_frame(frame);
        }
        self.core.queue_frame(mon_ver_poll());
        if let Flow::Stop(reason) = self.send_queued(clock()) {
            return Flow::Stop(reason);
        }
        if !self.sink.send_reliable(Event::Opened) {
            return Flow::Stop("Disconnected: the program closed the connection".to_owned());
        }
        Flow::Continue
    }

    /// Step (c): writes the frames that the queue lets out.
    fn send_queued(&mut self, now: Duration) -> Flow {
        loop {
            match self.core.next_to_send(now) {
                Ok(Some(frame)) => {
                    if let Err(error) = self.link.write_all(&frame.to_bytes()) {
                        return Flow::Stop(format!("Disconnected: the write failed: {error}"));
                    }
                }
                Ok(None) => return Flow::Continue,
                Err(error) => {
                    self.sink
                        .send_reliable(Event::SendFailed(error.to_string()));
                    return Flow::Continue;
                }
            }
        }
    }

    /// Handles the waiting commands, then one read, then the steps (a), (b) and (c).
    pub(crate) fn step(&mut self) -> Flow {
        let started = self.started;
        self.step_with(&|| started.elapsed())
    }

    fn step_with(&mut self, clock: &dyn Fn() -> Duration) -> Flow {
        loop {
            match self.commands.try_recv() {
                Ok(command) => {
                    if let Flow::Stop(reason) = self.handle_command(command) {
                        return Flow::Stop(reason);
                    }
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    return Flow::Stop(
                        "Disconnected: the program closed the connection".to_owned(),
                    );
                }
            }
        }
        let mut buffer = [0u8; READ_BUFFER_SIZE];
        let started = Instant::now();
        let result = self.link.read(&mut buffer);
        let elapsed = started.elapsed();
        match result {
            Ok(count) => {
                let now = clock();
                if count > 0 {
                    self.handle_data(&buffer[..count], now);
                }
                if let Some(report) = self.core.poll(now) {
                    self.sink.send_reliable(Event::Ack(report));
                }
                if let Flow::Stop(reason) = self.send_queued(now) {
                    return Flow::Stop(reason);
                }
                match self.core.note_read(count, elapsed, self.read_timeout) {
                    Some(reason) => Flow::Stop(reason.to_owned()),
                    None => Flow::Continue,
                }
            }
            Err(error) => Flow::Stop(format!("Disconnected: {error}")),
        }
    }

    /// Stops the recording, closes the link and then tells the user interface why the
    /// connection ended. `Disconnected` is the last event, so the user interface can
    /// join the thread at once.
    pub(crate) fn finish(mut self, reason: String) {
        self.stop_recording();
        let Session { link, mut sink, .. } = self;
        drop(link);
        sink.send_reliable(Event::Disconnected(reason));
    }

    /// Runs until the connection ends.
    pub(crate) fn run(mut self) {
        let mut flow = self.start();
        while flow == Flow::Continue {
            flow = self.step();
        }
        if let Flow::Stop(reason) = flow {
            self.finish(reason);
        }
    }

    fn handle_command(&mut self, command: Command) -> Flow {
        match command {
            Command::Send(bytes) => {
                if let Err(error) = self.link.write_all(&bytes) {
                    return Flow::Stop(format!("Disconnected: the write failed: {error}"));
                }
            }
            Command::SendUbx(frame) => self.core.queue_frame(frame),
            Command::StartRecording(path) => {
                self.stop_recording();
                match Recorder::create(&path) {
                    Ok(recorder) => {
                        self.recorder = Some(recorder);
                        self.sink.send_reliable(Event::RecordingStarted(path));
                    }
                    Err(error) => {
                        let text = format!("Cannot create {}: {error}", path.display());
                        self.sink.send_reliable(Event::RecordingFailed(text));
                    }
                }
            }
            Command::StopRecording => self.stop_recording(),
            Command::Disconnect => return Flow::Stop("Disconnected".to_owned()),
        }
        Flow::Continue
    }

    /// Flushes and closes the recording, if there is one.
    fn stop_recording(&mut self) {
        let Some(recorder) = self.recorder.take() else {
            return;
        };
        let path = recorder.path().to_path_buf();
        match recorder.finish() {
            Ok(bytes) => self
                .sink
                .send_reliable(Event::RecordingStopped { path, bytes }),
            Err(error) => self.sink.send_reliable(Event::RecordingFailed(format!(
                "Cannot write {}: {error}",
                path.display()
            ))),
        };
    }

    /// Records the bytes, decodes the frames and sends the events. `now` is the time
    /// since the connect.
    fn handle_data(&mut self, bytes: &[u8], now: Duration) {
        // The recording comes first and never depends on the event channel.
        if let Some(recorder) = self.recorder.as_mut()
            && let Err(error) = recorder.write(bytes)
        {
            let path = recorder.path().display().to_string();
            self.recorder = None;
            self.sink.send_reliable(Event::RecordingFailed(format!(
                "Cannot write {path}: {error}"
            )));
        }
        let arrived = Instant::now();
        let received = self.core.push_bytes(bytes, now);
        for decoded in received.decoded {
            self.sink.send_lossy(Event::Message(decoded, arrived));
        }
        // The outcome of a CFG frame must arrive, and after the message that gave it.
        for report in received.reports {
            self.sink.send_reliable(Event::Ack(report));
        }
        let (bytes_read, reader) = self.core.counters();
        let stats = StreamStats {
            bytes_read,
            reader,
            dropped_events: self.sink.dropped(),
            recorded_bytes: self.recorder.as_ref().map_or(0, Recorder::bytes_written),
        };
        self.sink.send_lossy(Event::Stats(stats));
    }
}

/// The thread of one connection and the ends of its channels.
pub(crate) struct SessionHandle {
    commands: Sender<Command>,
    events: Receiver<Event>,
    thread: Option<JoinHandle<()>>,
}

impl SessionHandle {
    /// Starts the I/O thread. The thread opens the port at `path`, so the caller does
    /// not wait for the port. `startup` frames go out before the version poll.
    /// `repaint` wakes the user interface.
    pub(crate) fn spawn(
        path: String,
        baud_rate: u32,
        startup: Vec<Frame>,
        repaint: Box<dyn Fn() + Send>,
    ) -> std::io::Result<SessionHandle> {
        let (command_sender, command_receiver) = mpsc::channel();
        let (event_sender, event_receiver) = mpsc::sync_channel(EVENT_CHANNEL_SIZE);
        let thread = std::thread::Builder::new()
            .name(THREAD_NAME.to_owned())
            .spawn(move || {
                let sink = EventSink::new(event_sender, repaint);
                io_thread(&path, baud_rate, startup, sink, command_receiver);
            })?;
        Ok(SessionHandle {
            commands: command_sender,
            events: event_receiver,
            thread: Some(thread),
        })
    }

    /// Sends a command. Returns `false` when the thread has ended.
    pub(crate) fn send(&self, command: Command) -> bool {
        self.commands.send(command).is_ok()
    }

    /// Takes the next event, if there is one. Does not block.
    pub(crate) fn try_recv(&self) -> Result<Event, TryRecvError> {
        self.events.try_recv()
    }
}

impl Drop for SessionHandle {
    fn drop(&mut self) {
        // Ask the thread to stop, then read the events until it has dropped its end of
        // the channel (it may wait to send an event), then join it.
        let _ = self.commands.send(Command::Disconnect);
        while self.events.recv().is_ok() {}
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// The body of the I/O thread.
fn io_thread(
    path: &str,
    baud_rate: u32,
    startup: Vec<Frame>,
    mut sink: EventSink,
    commands: Receiver<Command>,
) {
    let mut settings = SerialSettings::default();
    settings.baud_rate = baud_rate;
    let read_timeout = settings.read_timeout;
    match SerialPort::open(path, &settings) {
        Ok(port) => Session::new(port, sink, commands, read_timeout, startup).run(),
        Err(error) => {
            sink.send_reliable(Event::Disconnected(format!("Cannot open {path}: {error}")));
        }
    }
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;
    use std::collections::VecDeque;
    use std::io::ErrorKind;
    use std::sync::{Arc, Mutex};

    use super::*;
    use crate::recorder::{Recorder, test_support::SharedSink};
    use rtklib2_formats::ubx::ack::AckAck;

    /// Long timeout, so that a fake read that returns at once is a fast empty read
    /// whatever the load of the machine.
    const LONG_TIMEOUT: Duration = Duration::from_secs(10);

    /// A fake port: a list of read results, and the bytes written.
    struct FakeLink {
        reads: VecDeque<Result<Vec<u8>, ErrorKind>>,
        written: Arc<Mutex<Vec<u8>>>,
        fail_writes: bool,
        /// Gets "link dropped" when the link is dropped.
        log: Arc<Mutex<Vec<&'static str>>>,
    }

    impl Drop for FakeLink {
        fn drop(&mut self) {
            self.log.lock().unwrap().push("link dropped");
        }
    }

    impl FakeLink {
        fn new(reads: Vec<Result<Vec<u8>, ErrorKind>>) -> (FakeLink, Arc<Mutex<Vec<u8>>>) {
            let written = Arc::new(Mutex::new(Vec::new()));
            let link = FakeLink {
                reads: reads.into(),
                written: Arc::clone(&written),
                fail_writes: false,
                log: Arc::default(),
            };
            (link, written)
        }
    }

    impl ByteLink for FakeLink {
        fn read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
            match self.reads.pop_front() {
                Some(Ok(bytes)) => {
                    buffer[..bytes.len()].copy_from_slice(&bytes);
                    Ok(bytes.len())
                }
                Some(Err(kind)) => Err(Error::Io(std::io::Error::from(kind))),
                // Out of script: behave like a quiet port.
                None => Ok(0),
            }
        }

        fn write_all(&mut self, bytes: &[u8]) -> Result<(), Error> {
            if self.fail_writes {
                return Err(Error::Io(std::io::Error::from(ErrorKind::BrokenPipe)));
            }
            self.written.lock().unwrap().extend_from_slice(bytes);
            Ok(())
        }
    }

    fn make_session(
        link: FakeLink,
        capacity: usize,
    ) -> (Session<FakeLink>, Receiver<Event>, Sender<Command>) {
        make_session_with(link, capacity, Vec::new())
    }

    fn make_session_with(
        link: FakeLink,
        capacity: usize,
        startup: Vec<Frame>,
    ) -> (Session<FakeLink>, Receiver<Event>, Sender<Command>) {
        let (event_sender, event_receiver) = mpsc::sync_channel(capacity);
        let (command_sender, command_receiver) = mpsc::channel();
        let sink = EventSink::new(event_sender, Box::new(|| {}));
        (
            Session::new(link, sink, command_receiver, LONG_TIMEOUT, startup),
            event_receiver,
            command_sender,
        )
    }

    /// Frames of the library: an ACK-ACK, a frame of another kind, a second ACK-ACK.
    fn frame_bytes() -> (Vec<u8>, Vec<Decoded>) {
        let ack1 = Frame::new(0x05, 0x01, vec![0x06, 0x8a]).unwrap();
        let other = Frame::new(0x01, 0x07, vec![0u8; 5]).unwrap();
        let ack2 = Frame::new(0x05, 0x01, vec![0x06, 0x01]).unwrap();
        let mut bytes = ack1.to_bytes();
        bytes.extend(other.to_bytes());
        bytes.extend(ack2.to_bytes());
        let expected = vec![
            Decoded::AckAck(AckAck {
                class: 0x06,
                id: 0x8a,
            }),
            Decoded::Other {
                class: 0x01,
                id: 0x07,
            },
            Decoded::AckAck(AckAck {
                class: 0x06,
                id: 0x01,
            }),
        ];
        (bytes, expected)
    }

    #[test]
    fn pieces_give_the_same_events_in_order() {
        let (bytes, expected) = frame_bytes();
        for piece_len in [1, 2, 3, 5, 7, bytes.len()] {
            let mut core = SessionCore::new();
            let mut decoded = Vec::new();
            for piece in bytes.chunks(piece_len) {
                decoded.extend(core.push_bytes(piece, Duration::ZERO).decoded);
            }
            assert_eq!(decoded, expected, "piece length {piece_len}");
            let (bytes_read, reader) = core.counters();
            assert_eq!(bytes_read, bytes.len() as u64);
            assert_eq!(reader.frames, 3);
            assert_eq!(reader.skipped_bytes, 0);
        }
    }

    // NMEA text between frames is skipped and counted: 15 and 17 bytes below.
    #[test]
    fn nmea_between_frames_raises_the_skipped_count() {
        let (bytes, expected) = frame_bytes();
        let nmea_a = b"$GNGGA,1,2*5A\r\n";
        let nmea_b = b"$GNRMC,3,4,5*5B\r\n";
        assert_eq!((nmea_a.len(), nmea_b.len()), (15, 17));
        let ack_len = Frame::new(0x05, 0x01, vec![0x06, 0x8a])
            .unwrap()
            .to_bytes()
            .len();
        let mut stream = Vec::new();
        stream.extend_from_slice(nmea_a);
        stream.extend_from_slice(&bytes[..ack_len]);
        stream.extend_from_slice(nmea_b);
        stream.extend_from_slice(&bytes[ack_len..]);
        let mut core = SessionCore::new();
        let decoded = core.push_bytes(&stream, Duration::ZERO).decoded;
        assert_eq!(decoded, expected);
        let (_, reader) = core.counters();
        assert_eq!(reader.skipped_bytes, (nmea_a.len() + nmea_b.len()) as u64);
    }

    // Source: UBX-22008968 R01 3.14.15 and the epic RR-13: the poll that the receiver
    // answered on 2026-12-05.
    #[test]
    fn connect_bytes_are_the_mon_ver_poll() {
        assert_eq!(
            mon_ver_poll().to_bytes(),
            [0xb5, 0x62, 0x0a, 0x04, 0x00, 0x00, 0x0e, 0x34]
        );
    }

    #[test]
    fn start_writes_the_poll_and_sends_opened() {
        let (link, written) = FakeLink::new(vec![]);
        let (mut session, events, _commands) = make_session(link, 8);
        assert_eq!(session.start(), Flow::Continue);
        assert_eq!(
            *written.lock().unwrap(),
            [0xb5, 0x62, 0x0a, 0x04, 0x00, 0x00, 0x0e, 0x34]
        );
        assert_eq!(events.try_recv().unwrap(), Event::Opened);
    }

    #[test]
    fn failed_poll_write_stops_the_session() {
        let (mut link, _) = FakeLink::new(vec![]);
        link.fail_writes = true;
        let (mut session, _events, _commands) = make_session(link, 8);
        assert!(matches!(session.start(), Flow::Stop(_)));
    }

    // Planner change of RR-22 (comment 19086): Ok(n), Ok(0) and Err; only the first
    // Err ends the session. Each Ok(0) below is a fast empty read; there are far fewer
    // than MAX_FAST_EMPTY_READS of them.
    #[test]
    fn disconnect_on_the_first_error_only() {
        let (bytes, _) = frame_bytes();
        let (link, _) = FakeLink::new(vec![
            Ok(bytes),
            Ok(Vec::new()),
            Ok(Vec::new()),
            Err(ErrorKind::UnexpectedEof),
            Ok(vec![1, 2, 3]),
        ]);
        let (mut session, _events, _commands) = make_session(link, 64);
        assert_eq!(session.step(), Flow::Continue);
        assert_eq!(session.step(), Flow::Continue);
        assert_eq!(session.step(), Flow::Continue);
        match session.step() {
            Flow::Stop(text) => assert!(text.starts_with("Disconnected: "), "{text}"),
            Flow::Continue => panic!("the error must end the session"),
        }
    }

    // Planner change of RR-22 (comment 19115): the 100th fast empty read ends it.
    #[test]
    fn hundred_fast_empty_reads_end_the_session() {
        let (link, _) = FakeLink::new(vec![]);
        let (mut session, _events, _commands) = make_session(link, 8);
        for _ in 0..(MAX_FAST_EMPTY_READS - 1) {
            assert_eq!(session.step(), Flow::Continue);
        }
        match session.step() {
            Flow::Stop(text) => assert_eq!(text, NO_DATA_TEXT),
            Flow::Continue => panic!("the 100th fast empty read must end the session"),
        }
    }

    #[test]
    fn fast_empty_counter_rules() {
        let timeout = Duration::from_millis(50);
        let fast = Duration::from_millis(24);
        let slow = Duration::from_millis(25);
        let mut counter = FastEmptyReads::default();
        for _ in 0..(MAX_FAST_EMPTY_READS - 1) {
            assert!(!counter.observe(0, fast, timeout));
        }
        assert_eq!(counter.count(), MAX_FAST_EMPTY_READS - 1);
        assert!(counter.observe(0, fast, timeout));
        // A slow empty read (half of the timeout or more) sets the count to 0.
        let mut counter = FastEmptyReads::default();
        for _ in 0..(MAX_FAST_EMPTY_READS - 1) {
            counter.observe(0, fast, timeout);
        }
        assert!(!counter.observe(0, slow, timeout));
        assert_eq!(counter.count(), 0);
        // A read with data sets the count to 0, however fast.
        for _ in 0..(MAX_FAST_EMPTY_READS - 1) {
            counter.observe(0, fast, timeout);
        }
        assert!(!counter.observe(3, Duration::ZERO, timeout));
        assert_eq!(counter.count(), 0);
        // After the reset it takes 100 reads again.
        for _ in 0..(MAX_FAST_EMPTY_READS - 1) {
            assert!(!counter.observe(0, fast, timeout));
        }
        assert!(counter.observe(0, fast, timeout));
    }

    #[test]
    fn send_command_writes_to_the_link_and_a_failed_write_stops() {
        let (link, written) = FakeLink::new(vec![]);
        let (mut session, _events, commands) = make_session(link, 8);
        commands.send(Command::Send(vec![9, 8, 7])).unwrap();
        assert_eq!(session.step(), Flow::Continue);
        assert_eq!(*written.lock().unwrap(), [9, 8, 7]);
        session.link.fail_writes = true;
        commands.send(Command::Send(vec![1])).unwrap();
        assert!(matches!(session.step(), Flow::Stop(_)));
    }

    #[test]
    fn disconnect_command_and_a_gone_user_interface_stop() {
        let (link, _) = FakeLink::new(vec![]);
        let (mut session, _events, commands) = make_session(link, 8);
        commands.send(Command::Disconnect).unwrap();
        assert_eq!(session.step(), Flow::Stop("Disconnected".to_owned()));
        let (link, _) = FakeLink::new(vec![]);
        let (mut session, _events, commands) = make_session(link, 8);
        drop(commands);
        assert!(matches!(session.step(), Flow::Stop(_)));
    }

    // A channel with room for 2 events: the oldest 2 stay, the others are dropped and
    // counted, and the recorder still gets every byte.
    #[test]
    fn full_channel_drops_and_counts_but_recording_gets_every_byte() {
        let (bytes, _) = frame_bytes();
        let mut reads = Vec::new();
        let mut all = Vec::new();
        for _ in 0..5 {
            reads.push(Ok(bytes.clone()));
            all.extend_from_slice(&bytes);
        }
        let (link, _) = FakeLink::new(reads);
        let (mut session, events, _commands) = make_session(link, 2);
        let sink = SharedSink::default();
        session.recorder = Some(Recorder::from_writer(
            Box::new(sink.clone()),
            PathBuf::from("test.ubx"),
        ));
        for _ in 0..5 {
            assert_eq!(session.step(), Flow::Continue);
        }
        // 5 reads send 3 messages and 1 stats each: 20 events; 2 fit.
        assert_eq!(session.sink.dropped(), 18);
        assert_eq!(*sink.0.lock().unwrap(), all);
        assert_eq!(
            session.recorder.as_ref().unwrap().bytes_written(),
            all.len() as u64
        );
        let first = events.try_recv().unwrap();
        let second = events.try_recv().unwrap();
        assert!(matches!(first, Event::Message(Decoded::AckAck(_), _)));
        assert!(matches!(second, Event::Message(Decoded::Other { .. }, _)));
        assert!(events.try_recv().is_err());
    }

    // Stats show the dropped count and the recorded bytes.
    #[test]
    fn stats_event_has_the_counters() {
        let (bytes, _) = frame_bytes();
        let (link, _) = FakeLink::new(vec![Ok(bytes.clone())]);
        let (mut session, events, _commands) = make_session(link, 16);
        session.step();
        let mut last = None;
        while let Ok(event) = events.try_recv() {
            if let Event::Stats(stats) = event {
                last = Some(stats);
            }
        }
        let stats = last.unwrap();
        assert_eq!(stats.bytes_read, bytes.len() as u64);
        assert_eq!(stats.reader.frames, 3);
        assert_eq!(stats.dropped_events, 0);
        assert_eq!(stats.recorded_bytes, 0);
    }

    #[test]
    fn recording_commands_write_a_file_with_the_bytes() {
        let (bytes, _) = frame_bytes();
        let (link, _) = FakeLink::new(vec![Ok(bytes.clone()), Ok(vec![0xaa, 0xbb])]);
        let (mut session, events, commands) = make_session(link, 64);
        let path = std::env::temp_dir().join(format!(
            "rtklib2_gui_session_test_{}.ubx",
            std::process::id()
        ));
        commands
            .send(Command::StartRecording(path.clone()))
            .unwrap();
        session.step();
        session.step();
        commands.send(Command::StopRecording).unwrap();
        session.step();
        let mut expected = bytes;
        expected.extend_from_slice(&[0xaa, 0xbb]);
        let content = std::fs::read(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert_eq!(content, expected);
        let mut started = false;
        let mut stopped = None;
        while let Ok(event) = events.try_recv() {
            match event {
                Event::RecordingStarted(p) => started = p == path,
                Event::RecordingStopped { bytes, .. } => stopped = Some(bytes),
                _ => (),
            }
        }
        assert!(started);
        assert_eq!(stopped, Some(expected.len() as u64));
    }

    #[test]
    fn recording_to_a_missing_folder_reports_a_failure() {
        let (link, _) = FakeLink::new(vec![]);
        let (mut session, events, commands) = make_session(link, 8);
        let path = std::env::temp_dir()
            .join("rtklib2_gui_missing_folder_for_test")
            .join("x.ubx");
        commands.send(Command::StartRecording(path)).unwrap();
        assert_eq!(session.step(), Flow::Continue);
        assert!(matches!(
            events.try_recv().unwrap(),
            Event::RecordingFailed(_)
        ));
    }

    #[test]
    fn finish_flushes_the_recording_and_sends_disconnected_last() {
        let (link, _) = FakeLink::new(vec![]);
        let (mut session, events, _commands) = make_session(link, 8);
        let sink = SharedSink::default();
        session.recorder = Some(Recorder::from_writer(
            Box::new(sink),
            PathBuf::from("test.ubx"),
        ));
        session.finish("gone".to_owned());
        assert!(matches!(
            events.try_recv().unwrap(),
            Event::RecordingStopped { bytes: 0, .. }
        ));
        assert_eq!(
            events.try_recv().unwrap(),
            Event::Disconnected("gone".to_owned())
        );
    }

    // The log gets "link dropped" when the link is dropped and "repaint" after each
    // event that is sent. With no recording, `finish` sends one event, so the link
    // must be dropped before the first "repaint".
    #[test]
    fn finish_drops_the_link_before_it_sends_disconnected() {
        let (link, _) = FakeLink::new(vec![]);
        let log = Arc::clone(&link.log);
        let (event_sender, events) = mpsc::sync_channel(8);
        let (_command_sender, command_receiver) = mpsc::channel();
        let repaint_log = Arc::clone(&log);
        let sink = EventSink::new(
            event_sender,
            Box::new(move || repaint_log.lock().unwrap().push("repaint")),
        );
        let session = Session::new(link, sink, command_receiver, LONG_TIMEOUT, Vec::new());
        session.finish("gone".to_owned());
        assert_eq!(*log.lock().unwrap(), ["link dropped", "repaint"]);
        assert_eq!(
            events.try_recv().unwrap(),
            Event::Disconnected("gone".to_owned())
        );
    }

    /// The bytes of an UBX-ACK-ACK (`ack`) or UBX-ACK-NAK of the message `class`, `id`
    /// (UBX-22008968 R01, 3.9: ACK-NAK is 0x05 0x00, ACK-ACK is 0x05 0x01).
    fn ack_bytes(ack: bool, class: u8, id: u8) -> Vec<u8> {
        let ack_id = if ack { 0x01 } else { 0x00 };
        Frame::new(0x05, ack_id, vec![class, id])
            .unwrap()
            .to_bytes()
    }

    /// Class and id of UBX-CFG-VALSET (3.10.26).
    const VALSET: (u8, u8) = (0x06, 0x8a);

    /// All the events that are waiting, in order.
    fn drain(events: &Receiver<Event>) -> Vec<Event> {
        std::iter::from_fn(|| events.try_recv().ok()).collect()
    }

    // Key IDs and names: UBX-22008968 R01, 6.9.11 (pages 250 and later). The value
    // of each item is 1 (U1). The payload of VALSET (3.10.26.1) is: version 0, layers
    // 0x01 (RAM), two reserved bytes, then each key (U4, little endian) and its value.
    fn expected_valset(keys: &[u32]) -> Vec<u8> {
        let mut payload = vec![0x00, 0x01, 0x00, 0x00];
        for key in keys {
            payload.extend_from_slice(&key.to_le_bytes());
            payload.push(1);
        }
        payload
    }

    #[test]
    fn the_two_valset_frames_are_the_library_valset_of_the_listed_keys_in_ram() {
        // CFG-MSGOUT-UBX_NAV_PVT_USB, _NAV_HPPOSLLH_USB, _NAV_DOP_USB, _NAV_SAT_USB,
        // _NAV_SIG_USB, _MON_RF_USB.
        let gui = [
            0x2091_0009,
            0x2091_0036,
            0x2091_003b,
            0x2091_0018,
            0x2091_0348,
            0x2091_035c,
        ];
        // CFG-MSGOUT-UBX_RXM_RAWX_USB and _RXM_SFRBX_USB.
        let raw = [0x2091_02a7, 0x2091_0234];
        let ram = cfg::Layers {
            ram: true,
            bbr: false,
            flash: false,
        };
        for (frame, keys) in [
            (gui_messages_frame().unwrap(), &gui[..]),
            (raw_measurements_frame().unwrap(), &raw[..]),
        ] {
            let items: Vec<_> = keys
                .iter()
                .map(|&key| {
                    let value = cfg::RawValue::new(cfg::ValueSize::One, 1).unwrap();
                    (cfg::KeyId::new(key), value)
                })
                .collect();
            assert_eq!(frame, cfg::valset(ram, &items).unwrap());
            assert_eq!((frame.class(), frame.id()), VALSET);
            assert_eq!(frame.payload(), expected_valset(keys));
        }
    }

    // The bytes of the six-key GUI VALSET, written by hand from UBX-22008968 R01:
    // 3.10.26.1 (payload: version 0, layers 0x01, two reserved bytes, then key U4 and
    // value U1 for each item), 6.9.11 (key IDs), 3.4 (frame: B5 62, class, id, length
    // U2, payload, Fletcher checksum over class to payload end). Payload 4 + 5 * 6 = 34
    // (0x22) bytes. The checksum bytes 1b b8 come from the 8-bit Fletcher sum of the
    // document (3.4), worked out with a separate script, not with the program.
    const GUI_VALSET_BYTES: [u8; 42] = [
        0xb5, 0x62, 0x06, 0x8a, 0x22, 0x00, // header, class, id, length
        0x00, 0x01, 0x00, 0x00, // version, layers RAM, reserved
        0x09, 0x00, 0x91, 0x20, 0x01, // NAV_PVT_USB
        0x36, 0x00, 0x91, 0x20, 0x01, // NAV_HPPOSLLH_USB
        0x3b, 0x00, 0x91, 0x20, 0x01, // NAV_DOP_USB
        0x18, 0x00, 0x91, 0x20, 0x01, // NAV_SAT_USB
        0x48, 0x03, 0x91, 0x20, 0x01, // NAV_SIG_USB
        0x5c, 0x03, 0x91, 0x20, 0x01, // MON_RF_USB
        0x1b, 0xb8, // checksum
    ];

    #[test]
    fn the_gui_valset_bytes_are_the_hand_written_frame() {
        assert_eq!(gui_messages_frame().unwrap().to_bytes(), GUI_VALSET_BYTES);
    }

    // The safety rule: every frame that can reach the link is either a CFG-VALSET to
    // the RAM layer only (version 0, layers byte 0x01, 4 + 5k bytes, each key a
    // `CFG-MSGOUT-*_USB` item with the value 1) or the poll of MON-VER (0x0a 0x04, no
    // payload). The bytes are read by hand (3.10.26.1), not with the library decoder.
    #[test]
    fn every_frame_that_can_reach_the_link_is_ram_only_msgout_or_the_version_poll() {
        let frames = [
            gui_messages_frame().unwrap().to_bytes(),
            raw_measurements_frame().unwrap().to_bytes(),
            mon_ver_poll().to_bytes(),
        ];
        let mut valsets = 0;
        for bytes in frames {
            assert_eq!(bytes[..2], [0xb5, 0x62]);
            let (class, id) = (bytes[2], bytes[3]);
            let length = usize::from(bytes[4]) | usize::from(bytes[5]) << 8;
            assert_eq!(bytes.len(), 6 + length + 2);
            let payload = &bytes[6..6 + length];
            if (class, id) == (0x06, 0x8a) {
                valsets += 1;
                assert_eq!(payload[0], 0, "version 0");
                assert_eq!(payload[1], 0x01, "RAM layer only");
                assert_eq!((length - 4) % 5, 0);
                assert!(length > 4);
                for item in payload[4..].chunks(5) {
                    let key = u32::from_le_bytes([item[0], item[1], item[2], item[3]]);
                    let info = keys::ALL
                        .iter()
                        .find(|info| info.id.value() == key)
                        .expect("the key is in the key list");
                    assert!(info.name.starts_with("CFG-MSGOUT-"), "{}", info.name);
                    assert!(info.name.ends_with("_USB"), "{}", info.name);
                    assert_eq!(item[4], 1, "value 1");
                }
            } else {
                assert_eq!((class, id), (0x0a, 0x04));
                assert_eq!(length, 0);
            }
        }
        assert_eq!(valsets, 2);
    }

    // The MON-RF frame that comes after the startup frames writes nothing: the
    // written bytes stay the VALSET and the MON-VER poll, and the event is MonRf.
    // Source of the MON-RF frame: 3.14.9.1 (version 0, no block).
    #[test]
    fn a_mon_rf_frame_is_decoded_and_writes_nothing() {
        let rf = Frame::new(0x0a, 0x38, vec![0, 0, 0, 0]).unwrap().to_bytes();
        let (link, written) = FakeLink::new(vec![
            Ok(Vec::new()),
            Ok(ack_bytes(true, VALSET.0, VALSET.1)),
            Ok(rf),
        ]);
        let (mut session, events, _commands) =
            make_session_with(link, 64, vec![gui_messages_frame().unwrap()]);
        let now = Cell::new(Duration::ZERO);
        session.start_with(&|| now.get());
        for ms in [100, 200, 300] {
            now.set(Duration::from_millis(ms));
            session.step_with(&|| now.get());
        }
        let mut expected = GUI_VALSET_BYTES.to_vec();
        expected.extend_from_slice(&mon_ver_poll().to_bytes());
        assert_eq!(*written.lock().unwrap(), expected);
        let got_rf = drain(&events)
            .iter()
            .any(|e| matches!(e, Event::Message(Decoded::MonRf(_), _)));
        assert!(got_rf);
    }

    // Planner comment 19116, test 1 and 2: the VALSET goes out first; the poll that was
    // queued after it goes out only after the ACK-ACK, in the turn of the ACK; the
    // event has the class and id of the VALSET.
    #[test]
    fn the_valset_goes_out_first_and_the_poll_after_the_ack() {
        let (link, written) = FakeLink::new(vec![
            Ok(Vec::new()),
            Ok(ack_bytes(true, VALSET.0, VALSET.1)),
        ]);
        let (mut session, events, _commands) =
            make_session_with(link, 64, vec![gui_messages_frame().unwrap()]);
        let valset = gui_messages_frame().unwrap().to_bytes();
        let poll = mon_ver_poll().to_bytes();
        let now = Cell::new(Duration::ZERO);
        assert_eq!(session.start_with(&|| now.get()), Flow::Continue);
        assert_eq!(*written.lock().unwrap(), valset);
        now.set(Duration::from_millis(500));
        assert_eq!(session.step_with(&|| now.get()), Flow::Continue);
        assert_eq!(
            *written.lock().unwrap(),
            valset,
            "the poll waits for the ACK"
        );
        now.set(Duration::from_millis(900));
        assert_eq!(session.step_with(&|| now.get()), Flow::Continue);
        let mut both = valset;
        both.extend_from_slice(&poll);
        assert_eq!(*written.lock().unwrap(), both);
        let events = drain(&events);
        assert_eq!(events[0], Event::Opened);
        assert!(events.contains(&Event::Ack(AckReport {
            class: VALSET.0,
            id: VALSET.1,
            outcome: AckOutcome::Acked,
            uncertain: false,
        })));
        assert_eq!(
            events.iter().filter(|e| matches!(e, Event::Ack(_))).count(),
            1
        );
    }

    #[test]
    fn a_nak_gives_a_rejected_event_and_the_queue_goes_on() {
        let (link, written) = FakeLink::new(vec![Ok(ack_bytes(false, VALSET.0, VALSET.1))]);
        let (mut session, events, _commands) =
            make_session_with(link, 64, vec![gui_messages_frame().unwrap()]);
        let now = Cell::new(Duration::ZERO);
        session.start_with(&|| now.get());
        now.set(Duration::from_millis(100));
        session.step_with(&|| now.get());
        assert!(drain(&events).contains(&Event::Ack(AckReport {
            class: VALSET.0,
            id: VALSET.1,
            outcome: AckOutcome::Rejected,
            uncertain: false,
        })));
        let mut both = gui_messages_frame().unwrap().to_bytes();
        both.extend_from_slice(&mon_ver_poll().to_bytes());
        assert_eq!(*written.lock().unwrap(), both);
    }

    // With no answer, `NoAnswer` comes at the timeout (2 s), not before, and the next
    // frame goes out in the same turn.
    #[test]
    fn no_answer_comes_at_the_timeout_and_the_next_frame_goes_out_in_that_turn() {
        let (link, written) = FakeLink::new(vec![]);
        let (mut session, events, _commands) =
            make_session_with(link, 64, vec![gui_messages_frame().unwrap()]);
        let valset = gui_messages_frame().unwrap().to_bytes();
        let now = Cell::new(Duration::ZERO);
        session.start_with(&|| now.get());
        now.set(DEFAULT_ACK_TIMEOUT - Duration::from_millis(1));
        session.step_with(&|| now.get());
        assert_eq!(*written.lock().unwrap(), valset);
        assert!(!drain(&events).iter().any(|e| matches!(e, Event::Ack(_))));
        now.set(DEFAULT_ACK_TIMEOUT);
        session.step_with(&|| now.get());
        let mut both = valset;
        both.extend_from_slice(&mon_ver_poll().to_bytes());
        assert_eq!(*written.lock().unwrap(), both);
        assert!(drain(&events).contains(&Event::Ack(AckReport {
            class: VALSET.0,
            id: VALSET.1,
            outcome: AckOutcome::NoAnswer,
            uncertain: false,
        })));
    }

    // An ACK that is read in the turn of the deadline still counts: step (a) runs
    // before step (b) (planner comment 19116, item 5).
    #[test]
    fn an_ack_in_the_turn_of_the_deadline_is_an_answer() {
        let (link, _) = FakeLink::new(vec![Ok(ack_bytes(true, VALSET.0, VALSET.1))]);
        let (mut session, events, _commands) =
            make_session_with(link, 64, vec![gui_messages_frame().unwrap()]);
        let now = Cell::new(Duration::ZERO);
        session.start_with(&|| now.get());
        now.set(DEFAULT_ACK_TIMEOUT);
        session.step_with(&|| now.get());
        let acks: Vec<_> = drain(&events)
            .into_iter()
            .filter_map(|e| match e {
                Event::Ack(report) => Some(report.outcome),
                _ => None,
            })
            .collect();
        assert_eq!(acks, [AckOutcome::Acked]);
    }

    // Frames of another class than CFG do not wait, so they go out one after the
    // other in the order of the queue. The raw bytes of `Send` go out at once, also
    // while a CFG frame waits, and are not queued.
    #[test]
    fn polls_go_out_in_order_and_raw_bytes_skip_the_queue() {
        let (link, written) = FakeLink::new(vec![]);
        let (mut session, _events, commands) = make_session(link, 64);
        let ver = mon_ver_poll().to_bytes();
        session.start_with(&|| Duration::ZERO);
        assert_eq!(*written.lock().unwrap(), ver);
        let rf = Frame::poll(0x0a, 0x38);
        let other = Frame::poll(0x0a, 0x09);
        commands.send(Command::SendUbx(rf.clone())).unwrap();
        commands.send(Command::SendUbx(other.clone())).unwrap();
        session.step_with(&|| Duration::ZERO);
        let mut expected = ver;
        expected.extend(rf.to_bytes());
        expected.extend(other.to_bytes());
        assert_eq!(*written.lock().unwrap(), expected);
        // A CFG frame waits; a raw write goes out, a queued poll does not.
        commands
            .send(Command::SendUbx(gui_messages_frame().unwrap()))
            .unwrap();
        session.step_with(&|| Duration::ZERO);
        expected.extend(gui_messages_frame().unwrap().to_bytes());
        assert_eq!(*written.lock().unwrap(), expected);
        commands.send(Command::SendUbx(rf.clone())).unwrap();
        commands.send(Command::Send(vec![9, 8, 7])).unwrap();
        session.step_with(&|| Duration::ZERO);
        expected.extend([9, 8, 7]);
        assert_eq!(*written.lock().unwrap(), expected);
        assert_eq!(session.core.queued(), 1);
    }

    // The queue and the waiter belong to the session: a finished session sends no
    // queued frame, and a new session starts with an empty queue.
    #[test]
    fn finish_does_not_send_the_queue() {
        let (link, written) = FakeLink::new(vec![]);
        let (mut session, _events, _commands) =
            make_session_with(link, 64, vec![gui_messages_frame().unwrap()]);
        session.start_with(&|| Duration::ZERO);
        let before = written.lock().unwrap().len();
        session.core.queue_frame(Frame::poll(0x0a, 0x38));
        session.finish("gone".to_owned());
        assert_eq!(written.lock().unwrap().len(), before);
        assert_eq!(SessionCore::new().queued(), 0);
    }

    /// Runs two CFG frames after each other: `first` gets no answer (timeout), then
    /// `second` goes out and gets an UBX-ACK-ACK (`ack`) or UBX-ACK-NAK of its own
    /// class and id. Returns the outcome reports of both.
    fn two_writes(first: Frame, second: Frame, ack: bool) -> Vec<AckReport> {
        let answer = ack_bytes(ack, second.class(), second.id());
        let (link, _) = FakeLink::new(vec![Ok(Vec::new()), Ok(Vec::new()), Ok(answer)]);
        let (mut session, events, commands) = make_session_with(link, 64, vec![first]);
        let now = Cell::new(Duration::ZERO);
        session.start_with(&|| now.get());
        // The timeout ends the wait of `first`.
        now.set(DEFAULT_ACK_TIMEOUT);
        session.step_with(&|| now.get());
        // `second` goes out in the next turn, then its answer comes.
        commands.send(Command::SendUbx(second)).unwrap();
        now.set(DEFAULT_ACK_TIMEOUT + Duration::from_millis(100));
        session.step_with(&|| now.get());
        now.set(DEFAULT_ACK_TIMEOUT + Duration::from_millis(200));
        session.step_with(&|| now.get());
        drain(&events)
            .into_iter()
            .filter_map(|event| match event {
                Event::Ack(report) => Some(report),
                _ => None,
            })
            .collect()
    }

    fn report(class: u8, id: u8, outcome: AckOutcome, uncertain: bool) -> AckReport {
        AckReport {
            class,
            id,
            outcome,
            uncertain,
        }
    }

    // After `NoAnswer` of a VALSET, an ACK-ACK of the next VALSET may be the late answer
    // of the first (an ACK names only class and id, 3.9): the report is uncertain.
    #[test]
    fn an_ack_after_a_missed_answer_of_the_same_kind_is_uncertain() {
        let reports = two_writes(
            gui_messages_frame().unwrap(),
            raw_measurements_frame().unwrap(),
            true,
        );
        assert_eq!(
            reports,
            [
                report(VALSET.0, VALSET.1, AckOutcome::NoAnswer, false),
                report(VALSET.0, VALSET.1, AckOutcome::Acked, true),
            ]
        );
    }

    #[test]
    fn a_nak_after_a_missed_answer_of_the_same_kind_is_uncertain() {
        let reports = two_writes(
            gui_messages_frame().unwrap(),
            raw_measurements_frame().unwrap(),
            false,
        );
        assert_eq!(
            reports,
            [
                report(VALSET.0, VALSET.1, AckOutcome::NoAnswer, false),
                report(VALSET.0, VALSET.1, AckOutcome::Rejected, true),
            ]
        );
    }

    // A missed answer of CFG-VALGET (0x06 0x8b, 3.10.25) does not make a VALSET
    // (0x06 0x8a) uncertain: the class and id differ.
    #[test]
    fn a_missed_answer_of_another_kind_does_not_make_a_write_uncertain() {
        let valget = cfg::valget(cfg::Layer::Ram, 0, &[cfg::KeyId::new(0x2091_0009)]).unwrap();
        assert_eq!((valget.class(), valget.id()), (0x06, 0x8b));
        let reports = two_writes(valget, gui_messages_frame().unwrap(), true);
        assert_eq!(
            reports,
            [
                report(0x06, 0x8b, AckOutcome::NoAnswer, false),
                report(VALSET.0, VALSET.1, AckOutcome::Acked, false),
            ]
        );
    }

    // Without an earlier `NoAnswer` the answer is certain.
    #[test]
    fn a_plain_answer_is_certain() {
        let (link, _) = FakeLink::new(vec![Ok(ack_bytes(true, VALSET.0, VALSET.1))]);
        let (mut session, events, _commands) =
            make_session_with(link, 64, vec![gui_messages_frame().unwrap()]);
        let now = Cell::new(Duration::ZERO);
        session.start_with(&|| now.get());
        now.set(Duration::from_millis(50));
        session.step_with(&|| now.get());
        assert!(drain(&events).contains(&Event::Ack(report(
            VALSET.0,
            VALSET.1,
            AckOutcome::Acked,
            false
        ))));
    }

    // A failed write of a queued frame inside `step` (not in `start`) ends the
    // session with the write error.
    #[test]
    fn a_failed_write_of_a_queued_frame_in_step_ends_the_session() {
        let (link, _) = FakeLink::new(vec![]);
        let (mut session, _events, commands) = make_session(link, 64);
        assert_eq!(session.start_with(&|| Duration::ZERO), Flow::Continue);
        session.link.fail_writes = true;
        commands
            .send(Command::SendUbx(Frame::poll(0x0a, 0x38)))
            .unwrap();
        match session.step_with(&|| Duration::ZERO) {
            Flow::Stop(text) => assert!(
                text.starts_with("Disconnected: the write failed: "),
                "{text}"
            ),
            Flow::Continue => panic!("the failed write must end the session"),
        }
    }

    // A path that is not a device: the thread reports one `Disconnected` event that
    // says the port cannot be opened, and dropping the handle returns.
    #[test]
    fn spawn_with_a_missing_port_reports_and_can_be_dropped() {
        let path = std::env::temp_dir()
            .join("rtklib2_gui_no_such_port_folder")
            .join("port");
        let handle = SessionHandle::spawn(
            path.to_string_lossy().into_owned(),
            38_400,
            Vec::new(),
            Box::new(|| {}),
        )
        .unwrap();
        let wait = Duration::from_secs(10);
        match handle.events.recv_timeout(wait) {
            Ok(Event::Disconnected(text)) => {
                assert!(text.starts_with("Cannot open "), "{text}");
            }
            other => panic!("unexpected {other:?}"),
        }
        // No other event follows: the thread has dropped its end of the channel.
        assert!(matches!(
            handle.events.recv_timeout(wait),
            Err(mpsc::RecvTimeoutError::Disconnected)
        ));
        let (done_sender, done) = mpsc::channel();
        std::thread::spawn(move || {
            drop(handle);
            let _ = done_sender.send(());
        });
        assert!(done.recv_timeout(wait).is_ok(), "dropping the handle hangs");
    }
}
