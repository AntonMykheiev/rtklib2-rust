//! The connection to the receiver: one I/O thread per connection.
//!
//! The logic has no thread and no port, so tests drive it:
//!
//! - [`SessionCore`] turns bytes into decoded messages and makes the bytes of the
//!   version poll;
//! - [`FastEmptyReads`] finds a port that gives no data and does not wait;
//! - [`Session`] runs the loop over any [`ByteLink`] and sends [`Event`]s;
//! - [`SessionHandle`] owns the thread and the channels of the program.
//!
//! Read contract of the port (`SerialPort::read`): `Ok(0)` only means "no data yet";
//! any `Err` means the port is gone, so the session stops at the first `Err`. A failed
//! write is not sent again.

use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, Sender, SyncSender, TryRecvError, TrySendError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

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

/// What the I/O thread tells the user interface.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Event {
    /// The port is open and the version poll is sent.
    Opened,
    /// A frame came in, at the given time.
    Message(Decoded, Instant),
    /// New counters.
    Stats(StreamStats),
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
    /// Write these bytes to the port. The program sends no such command yet; the
    /// task RR-23 adds the sender.
    #[allow(dead_code, reason = "RR-23 adds the code that sends this command")]
    Send(Vec<u8>),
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

/// The part of the session that needs no port and no thread.
pub(crate) struct SessionCore {
    reader: FrameReader,
    bytes_read: u64,
    fast_empty: FastEmptyReads,
}

impl SessionCore {
    /// A new core with no data.
    pub(crate) fn new() -> SessionCore {
        SessionCore {
            reader: FrameReader::new(),
            bytes_read: 0,
            fast_empty: FastEmptyReads::default(),
        }
    }

    /// The bytes to write when the port is open: the poll of UBX-MON-VER
    /// (`B5 62 0A 04 00 00 0E 34`, 3.14.15).
    pub(crate) fn connect_bytes(&self) -> Vec<u8> {
        Frame::poll(MonVer::CLASS, MonVer::ID).to_bytes()
    }

    /// Takes bytes from the port and returns the frames that are complete now, decoded.
    pub(crate) fn push_bytes(&mut self, bytes: &[u8]) -> Vec<Decoded> {
        self.bytes_read += bytes.len() as u64;
        self.reader.push(bytes);
        let mut decoded = Vec::new();
        while let Some(frame) = self.reader.next_frame() {
            decoded.push(Decoded::from_frame(&frame));
        }
        decoded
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

    /// Sends an event; when the channel is full, drops it and counts it. A gone user
    /// interface is noticed by the reliable events.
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
}

impl<L: ByteLink> Session<L> {
    /// A session over `link`; `read_timeout` is the read timeout of the open port.
    pub(crate) fn new(
        link: L,
        sink: EventSink,
        commands: Receiver<Command>,
        read_timeout: Duration,
    ) -> Session<L> {
        Session {
            link,
            core: SessionCore::new(),
            sink,
            recorder: None,
            commands,
            read_timeout,
        }
    }

    /// Writes the version poll and tells the user interface that the port is open.
    pub(crate) fn start(&mut self) -> Flow {
        if let Err(error) = self.link.write_all(&self.core.connect_bytes()) {
            return Flow::Stop(format!("Disconnected: the version poll failed: {error}"));
        }
        if !self.sink.send_reliable(Event::Opened) {
            return Flow::Stop("Disconnected: the program closed the connection".to_owned());
        }
        Flow::Continue
    }

    /// Handles the waiting commands, then one read.
    pub(crate) fn step(&mut self) -> Flow {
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
                if count > 0 {
                    self.handle_data(&buffer[..count]);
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

    /// Records the bytes, decodes the frames and sends the events.
    fn handle_data(&mut self, bytes: &[u8]) {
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
        let now = Instant::now();
        for decoded in self.core.push_bytes(bytes) {
            self.sink.send_lossy(Event::Message(decoded, now));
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
    /// not wait for the port. `repaint` wakes the user interface.
    pub(crate) fn spawn(
        path: String,
        baud_rate: u32,
        repaint: Box<dyn Fn() + Send>,
    ) -> std::io::Result<SessionHandle> {
        let (command_sender, command_receiver) = mpsc::channel();
        let (event_sender, event_receiver) = mpsc::sync_channel(EVENT_CHANNEL_SIZE);
        let thread = std::thread::Builder::new()
            .name(THREAD_NAME.to_owned())
            .spawn(move || {
                let sink = EventSink::new(event_sender, repaint);
                io_thread(&path, baud_rate, sink, command_receiver);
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
fn io_thread(path: &str, baud_rate: u32, mut sink: EventSink, commands: Receiver<Command>) {
    let mut settings = SerialSettings::default();
    settings.baud_rate = baud_rate;
    let read_timeout = settings.read_timeout;
    match SerialPort::open(path, &settings) {
        Ok(port) => Session::new(port, sink, commands, read_timeout).run(),
        Err(error) => {
            sink.send_reliable(Event::Disconnected(format!("Cannot open {path}: {error}")));
        }
    }
}

#[cfg(test)]
mod tests {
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
        let (event_sender, event_receiver) = mpsc::sync_channel(capacity);
        let (command_sender, command_receiver) = mpsc::channel();
        let sink = EventSink::new(event_sender, Box::new(|| {}));
        (
            Session::new(link, sink, command_receiver, LONG_TIMEOUT),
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
                decoded.extend(core.push_bytes(piece));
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
        let decoded = core.push_bytes(&stream);
        assert_eq!(decoded, expected);
        let (_, reader) = core.counters();
        assert_eq!(reader.skipped_bytes, (nmea_a.len() + nmea_b.len()) as u64);
    }

    // Source: UBX-22008968 R01 3.14.15 and the epic RR-13: the poll that the receiver
    // answered on 2026-12-05.
    #[test]
    fn connect_bytes_are_the_mon_ver_poll() {
        let core = SessionCore::new();
        assert_eq!(
            core.connect_bytes(),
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
        let session = Session::new(link, sink, command_receiver, LONG_TIMEOUT);
        session.finish("gone".to_owned());
        assert_eq!(*log.lock().unwrap(), ["link dropped", "repaint"]);
        assert_eq!(
            events.try_recv().unwrap(),
            Event::Disconnected("gone".to_owned())
        );
    }

    // A path that is not a device: the thread reports one `Disconnected` event that
    // says the port cannot be opened, and dropping the handle returns.
    #[test]
    fn spawn_with_a_missing_port_reports_and_can_be_dropped() {
        let path = std::env::temp_dir()
            .join("rtklib2_gui_no_such_port_folder")
            .join("port");
        let handle =
            SessionHandle::spawn(path.to_string_lossy().into_owned(), 38_400, Box::new(|| {}))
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
