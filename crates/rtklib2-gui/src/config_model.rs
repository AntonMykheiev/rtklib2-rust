//! The model of the configuration screen: what it reads, what the user edits, what is
//! written and what the receiver kept. It has no `egui` type, no thread and no port, so
//! tests drive it.
//!
//! Safety rule of RR-25: a request that writes BBR or Flash, deletes configuration or
//! resets the receiver (a [`UserRequest`]) is built only by [`ConfigModel::press_write`]
//! (a button, RAM and BBR only) and by [`ConfigModel::confirm_ok`] (a confirm dialog).
//! Reports, edits, presets and dialogs that only open never build one. The follow-up
//! requests of a report are [`Request::Read`] polls, which change nothing in the
//! receiver.

use std::collections::HashMap;

use rtklib2_formats::ubx::cfg::{
    AckOutcome, KeyId, KeyInfo, Layer, MAX_ITEMS, RawValue, ValGetResult, ValueKind, ValueSize,
    keys,
};

use crate::history::SHORTEST_MEASUREMENT_PERIOD;
use crate::panels::not_listed_text;
use crate::session::{
    GUI_MESSAGE_ITEMS, MSGOUT_ON, RAW_MESSAGE_ITEMS, ReadRequest, Request, RequestOutcome,
    RequestReport, ResetKind, Tag, TagIssuer, UNCERTAIN_CLAUSE, UserRequest,
};

/// The smallest `CFG-RATE-NAV` (6.9.18: "minimum 1").
pub(crate) const RATE_NAV_MIN: u64 = 1;

/// The largest `CFG-RATE-NAV` (6.9.18: "maximum 127").
pub(crate) const RATE_NAV_MAX: u64 = 127;

/// The raw unit of `CFG-RATE-MEAS` in milliseconds (6.9.18: raw unit 1 ms), so the raw
/// value of the shortest period is the number of its milliseconds.
const RATE_MEAS_RAW_MS: u128 = 1;

/// Said in a cell when the layer holds no value for the key.
pub(crate) const NOT_SET_TEXT: &str = "not set";

/// Said in a column when the receiver rejected the poll of the layer (ACK-NAK).
pub(crate) const POLL_REJECTED_TEXT: &str = "poll rejected";

/// Said in a column or an item when no answer came in time.
pub(crate) const NO_ANSWER_TEXT: &str = "no answer";

/// Said on a preset that is off because no RAM read gave values.
pub(crate) const PRESET_NEEDS_READ_TEXT: &str =
    "Press Read all layers first: a preset needs the RAM values.";

/// Said on preset P4 when the read at connect did not give all eight message outputs.
pub(crate) const PRESET_NO_CONNECT_READ_TEXT: &str = "The read at connect did not give all eight message outputs, so their old values are not known.";

/// The reason of a request that was not sent because the connection ended.
pub(crate) const DISCONNECTED_REASON: &str = "disconnected";

/// Said of a write or a delete that has no answer when the connection ends: its frame
/// may have been written, so the receiver may hold the change (never "not sent").
pub(crate) const INTERRUPTED_TEXT: &str = "disconnected before the answer: the receiver may hold the change; read all layers after the next connect";

/// The layers that the screen reads, in the order of the columns (RAM, BBR, Flash,
/// Default; 6.3).
pub(crate) const LAYERS: [Layer; 4] = [Layer::Ram, Layer::Bbr, Layer::Flash, Layer::Default];

/// The name of a layer for the screen.
pub(crate) fn layer_name(layer: Layer) -> &'static str {
    match layer {
        Layer::Ram => "RAM",
        Layer::Bbr => "BBR",
        Layer::Flash => "Flash",
        Layer::Default => "Default",
        Layer::Other(_) => "other layer",
    }
}

/// The groups of the screen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Group {
    /// Measurement and navigation rate.
    Rate,
    /// The constellations and their signals.
    Systems,
    /// Navigation settings.
    Navigation,
    /// The RTK setting.
    Rtk,
    /// The time mode.
    TimeMode,
    /// The interference monitor.
    Monitors,
    /// The protocols of the USB port.
    UsbProtocols,
    /// The message outputs on USB.
    MessageOutput,
}

impl Group {
    /// Every group, in the order of the screen.
    pub(crate) const ALL: [Group; 8] = [
        Group::Rate,
        Group::Systems,
        Group::Navigation,
        Group::Rtk,
        Group::TimeMode,
        Group::Monitors,
        Group::UsbProtocols,
        Group::MessageOutput,
    ];

    /// The title of the group.
    pub(crate) fn title(self) -> &'static str {
        match self {
            Group::Rate => "Rate",
            Group::Systems => "Systems and signals",
            Group::Navigation => "Navigation",
            Group::Rtk => "RTK",
            Group::TimeMode => "Time mode",
            Group::Monitors => "Monitors",
            Group::UsbProtocols => "USB protocols",
            Group::MessageOutput => "Message output on USB",
        }
    }

    /// The group of a key: the groups of the Key IDs (bits 23 to 16, 6.2) of one
    /// representative key of each configuration group.
    fn of(id: KeyId) -> Option<Group> {
        let group = id.group();
        if group == keys::RATE_MEAS.id.group() {
            Some(Group::Rate)
        } else if group == keys::SIGNAL_GPS_ENA.id.group() {
            Some(Group::Systems)
        } else if group == keys::NAVSPG_DYNMODEL.id.group() {
            Some(Group::Navigation)
        } else if group == keys::NAVHPG_DGNSSMODE.id.group() {
            Some(Group::Rtk)
        } else if group == keys::TMODE_MODE.id.group() {
            Some(Group::TimeMode)
        } else if group == keys::ITFM_ENABLE.id.group() {
            Some(Group::Monitors)
        } else if group == keys::USBINPROT_UBX.id.group()
            || group == keys::USBOUTPROT_UBX.id.group()
        {
            Some(Group::UsbProtocols)
        } else if group == keys::MSGOUT_UBX_NAV_PVT_USB.id.group() {
            Some(Group::MessageOutput)
        } else {
            None
        }
    }
}

/// One row of a group.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct ItemRow {
    /// The key.
    pub(crate) info: KeyInfo,
    /// The row is a signal under its constellation row.
    pub(crate) indented: bool,
}

/// The rows of a group, in the order of the screen. The signals of the group `Systems`
/// stand under their constellation (6.9.23).
pub(crate) fn group_rows(group: Group) -> Vec<ItemRow> {
    let in_group: Vec<KeyInfo> = keys::ALL
        .iter()
        .copied()
        .filter(|info| Group::of(info.id) == Some(group))
        .collect();
    if group != Group::Systems {
        return in_group
            .into_iter()
            .map(|info| ItemRow {
                info,
                indented: false,
            })
            .collect();
    }
    let mut rows = Vec::new();
    for constellation in in_group
        .iter()
        .filter(|info| keys::constellation_enable(info.id).is_none())
    {
        rows.push(ItemRow {
            info: *constellation,
            indented: false,
        });
        for signal in in_group
            .iter()
            .filter(|info| keys::constellation_enable(info.id) == Some(constellation.id))
        {
            rows.push(ItemRow {
                info: *signal,
                indented: true,
            });
        }
    }
    rows
}

/// The keys that the screen reads, writes and deletes: every key of the library.
fn screen_keys() -> Vec<KeyId> {
    keys::ALL.iter().map(|info| info.id).collect()
}

/// The info of a key of the library (see [`keys::info`]).
fn info_of(id: KeyId) -> Option<KeyInfo> {
    keys::info(id).copied()
}

/// The most decimals of a number on the screen. The smallest scale of an item is
/// 0.001 (CFG-RATE-MEAS, 6.9.18), so 6 decimals show every value without rounding.
const NUMBER_DECIMALS: usize = 6;

/// A number without trailing zeros: at most [`NUMBER_DECIMALS`] decimals.
fn trim_number(number: f64) -> String {
    let text = format!("{number:.NUMBER_DECIMALS$}");
    text.trim_end_matches('0').trim_end_matches('.').to_owned()
}

/// A rate in Hz as text, for example `10 Hz` or `2.5 Hz`.
pub(crate) fn hz_text(hz: f64) -> String {
    format!("{} Hz", trim_number(hz))
}

/// The text of a value. A listed value of an E1 key shows its name, an unlisted one
/// "not listed (n)", a boolean "true" or "false", a number its unit.
pub(crate) fn value_text(info: &KeyInfo, raw: RawValue) -> String {
    match info.kind {
        ValueKind::L => info
            .to_bool(raw)
            .map_or_else(|_| "invalid".to_owned(), |flag| flag.to_string()),
        ValueKind::E1 => match keys::value_name(info.id, raw.bits()) {
            Some(name) => name.to_owned(),
            None if keys::value_names(info.id).is_empty() => raw.bits().to_string(),
            None => {
                u8::try_from(raw.bits()).map_or_else(|_| raw.bits().to_string(), not_listed_text)
            }
        },
        _ => match info.to_number(raw) {
            Ok(number) => match info.unit {
                Some(unit) => format!("{} {unit}", trim_number(number)),
                None => trim_number(number),
            },
            Err(_) => "invalid".to_owned(),
        },
    }
}

/// The text of a value in a confirm text: a listed name also shows its number, for
/// example `STAT (2)`.
fn confirm_value_text(info: &KeyInfo, raw: RawValue) -> String {
    match keys::value_name(info.id, raw.bits()) {
        Some(name) => format!("{name} ({})", raw.bits()),
        None => value_text(info, raw),
    }
}

/// The state of a column (the values of one layer).
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) enum Column {
    /// No read yet.
    #[default]
    Unread,
    /// The polls are out.
    Waiting,
    /// The values of the layer; a key that is not in the map is not set.
    Values {
        /// The values.
        values: HashMap<KeyId, RawValue>,
        /// An answer of this read is not certain (see [`RequestReport::uncertain`]).
        uncertain: bool,
    },
    /// The receiver rejected a poll.
    PollRejected,
    /// No answer came.
    NoAnswer,
    /// A poll was not sent; the text says why.
    NotSent(String),
}

/// The state of one item after a write (D6 of RR-25).
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum ItemState {
    /// The write is queued or sent; no answer yet.
    Pending,
    /// The receiver sent UBX-ACK-ACK; the read-back is not done.
    Acknowledged,
    /// Every read-back holds the written value.
    Confirmed,
    /// The receiver sent UBX-ACK-NAK.
    Rejected,
    /// No answer came in time.
    NoAnswer,
    /// A read-back does not hold the written value.
    Differs {
        /// The layer that was read.
        layer: Layer,
        /// The value that the layer holds, or "not set".
        read: String,
    },
    /// The write was not sent.
    NotSent(String),
    /// The connection ended before the answer; the receiver may hold the change.
    Interrupted,
}

/// The state of an item with its notes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct ItemStatus {
    /// The state.
    pub(crate) state: ItemState,
    /// The answer of the write is not certain.
    pub(crate) uncertain: bool,
    /// A read-back failed (rejected, no answer or no answer frame).
    pub(crate) readback_failed: bool,
    /// What the answer of the write was, when the state is decided by a read-back.
    pub(crate) answer_note: Option<&'static str>,
}

impl ItemStatus {
    /// The text of the status.
    pub(crate) fn text(&self) -> String {
        let mut text = match &self.state {
            ItemState::Pending => "pending".to_owned(),
            ItemState::Acknowledged => "acknowledged".to_owned(),
            ItemState::Confirmed => "confirmed".to_owned(),
            ItemState::Rejected => "rejected".to_owned(),
            ItemState::NoAnswer => NO_ANSWER_TEXT.to_owned(),
            ItemState::Differs { layer, read } => {
                format!("differs: {} holds {read}", layer_name(*layer))
            }
            ItemState::NotSent(reason) => format!("not sent: {reason}"),
            ItemState::Interrupted => INTERRUPTED_TEXT.to_owned(),
        };
        if let Some(note) = self.answer_note {
            if self.state == ItemState::Rejected {
                // "rejected, not certain" says more than "rejected".
                text = note.to_owned();
            } else if text != note {
                text.push_str(&format!("; {note}"));
            }
        }
        if self.readback_failed {
            text.push_str("; read-back failed");
        }
        if self.uncertain {
            text.push_str(UNCERTAIN_CLAUSE);
        }
        text
    }
}

/// The answer of a write, as the reports gave it.
#[derive(Clone, Debug, PartialEq, Eq)]
enum WriteEnd {
    Pending,
    Acked,
    NoAnswer,
    Rejected,
    NotSent(String),
    /// The connection ended before the answer; the frame may have been written.
    Interrupted,
}

/// What one read-back found for one key in one layer.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Verdict {
    Matches,
    Differs(String),
    Failed,
}

/// One VALSET of the user and what is known about it.
#[derive(Clone, Debug)]
struct WriteJob {
    items: Vec<(KeyId, RawValue)>,
    /// The layers that were written: RAM first.
    layers: Vec<Layer>,
    answer: WriteEnd,
    uncertain: bool,
    /// A read-back report of this job was not certain (B1): a state that rests on it
    /// shows the clause.
    readback_uncertain: bool,
    /// By key and the value of the layer (`Layer` has no hash).
    verdicts: HashMap<(KeyId, u8), Verdict>,
}

impl WriteJob {
    /// The state of an item: a pure function of the reports of the job.
    fn status(&self, key: KeyId) -> ItemStatus {
        let mut status = ItemStatus {
            state: ItemState::Pending,
            uncertain: self.uncertain,
            readback_failed: false,
            answer_note: None,
        };
        let base = match &self.answer {
            WriteEnd::Pending => return status,
            WriteEnd::NotSent(reason) => {
                status.state = ItemState::NotSent(reason.clone());
                return status;
            }
            WriteEnd::Interrupted => {
                status.state = ItemState::Interrupted;
                return status;
            }
            WriteEnd::Rejected if !self.uncertain => {
                status.state = ItemState::Rejected;
                return status;
            }
            WriteEnd::Rejected => {
                status.answer_note = Some("rejected, not certain");
                ItemState::Rejected
            }
            WriteEnd::NoAnswer => {
                status.answer_note = Some(NO_ANSWER_TEXT);
                ItemState::NoAnswer
            }
            WriteEnd::Acked => ItemState::Acknowledged,
        };
        let verdicts: Vec<(Layer, Option<&Verdict>)> = self
            .layers
            .iter()
            .map(|layer| (*layer, self.verdicts.get(&(key, layer.value()))))
            .collect();
        status.uncertain |= self.readback_uncertain;
        status.readback_failed = verdicts
            .iter()
            .any(|(_, verdict)| matches!(verdict, Some(Verdict::Failed)));
        let differs = verdicts.iter().find_map(|(layer, verdict)| match verdict {
            Some(Verdict::Differs(read)) => Some((*layer, read.clone())),
            _ => None,
        });
        status.state = if let Some((layer, read)) = differs {
            ItemState::Differs { layer, read }
        } else if verdicts
            .iter()
            .all(|(_, verdict)| matches!(verdict, Some(Verdict::Matches)))
        {
            ItemState::Confirmed
        } else {
            base
        };
        status
    }
}

/// Why a read was made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ReadPurpose {
    /// A column of the screen (also after a delete): the layer is read as a whole.
    Column,
    /// The read-back of the write job with this index.
    ReadBack(usize),
}

/// What a tag of this model stands for.
#[derive(Clone, Debug)]
enum Job {
    Read {
        layer: Layer,
        keys: Vec<KeyId>,
        purpose: ReadPurpose,
    },
    Write(usize),
    Delete(Layer),
    Reset(ResetKind),
    ConnectRead(Vec<KeyId>),
}

/// The polls of one column that are not complete.
#[derive(Clone, Debug, Default)]
struct ColumnBuild {
    remaining: usize,
    values: HashMap<KeyId, RawValue>,
    rejected: bool,
    no_answer: bool,
    not_sent: Option<String>,
    uncertain: bool,
}

/// What the read at connect gave (for preset P4).
#[derive(Clone, Debug, Default, PartialEq)]
enum ConnectRead {
    /// No such read was made, or it is not complete.
    #[default]
    Unknown,
    /// The values of the keys; a key that is not in the map is not set.
    Values(HashMap<KeyId, RawValue>),
    /// The read failed.
    Failed,
}

/// The presets of D11. A preset only sets edited values; the user presses Write.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Preset {
    /// P1: the messages of the panels.
    GuiMessages,
    /// P2: RXM-RAWX and RXM-SFRBX.
    RawForRecording,
    /// P3: no NMEA output on USB.
    NoNmeaOnUsb,
    /// P4: the message outputs as they were before the program connected.
    MessagesBeforeConnect,
    /// P5: time mode off (rover).
    TimeModeOff,
}

impl Preset {
    /// Every preset, in the order of the screen.
    pub(crate) const ALL: [Preset; 5] = [
        Preset::GuiMessages,
        Preset::RawForRecording,
        Preset::NoNmeaOnUsb,
        Preset::MessagesBeforeConnect,
        Preset::TimeModeOff,
    ];

    /// The name of the preset.
    pub(crate) fn name(self) -> &'static str {
        match self {
            Preset::GuiMessages => "GUI messages",
            Preset::RawForRecording => "Raw for recording",
            Preset::NoNmeaOnUsb => "No NMEA on USB",
            Preset::MessagesBeforeConnect => "Message outputs before the connect",
            Preset::TimeModeOff => "Time mode off (rover)",
        }
    }
}

/// An open dialog. Only `confirm_ok` turns it into requests.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Confirm {
    /// A write that includes Flash: the exact list.
    Write {
        /// Also BBR.
        also_bbr: bool,
        /// Also Flash.
        also_flash: bool,
        /// The items, in the order they go out.
        items: Vec<(KeyId, RawValue)>,
    },
    /// Back to defaults: the layers to delete the saved values from.
    Defaults {
        /// Delete from BBR.
        bbr: bool,
        /// Delete from Flash.
        flash: bool,
    },
    /// A reset.
    Reset(ResetKind),
}

/// A word list with "and": `A`, `A and B`, `A, B and C`.
fn and_list(words: &[&str]) -> String {
    match words {
        [] => String::new(),
        [only] => (*only).to_owned(),
        [first @ .., last] => format!("{} and {last}", first.join(", ")),
    }
}

/// "1 item" or "n items".
fn count_text(count: usize) -> String {
    if count == 1 {
        "1 item".to_owned()
    } else {
        format!("{count} items")
    }
}

/// The names of the layers of a write: RAM always, then the chosen ones.
fn write_layer_names(also_bbr: bool, also_flash: bool) -> Vec<&'static str> {
    let mut names = vec![layer_name(Layer::Ram)];
    if also_bbr {
        names.push(layer_name(Layer::Bbr));
    }
    if also_flash {
        names.push(layer_name(Layer::Flash));
    }
    names
}

/// The names of the layers of a delete.
fn delete_layer_names(bbr: bool, flash: bool) -> Vec<&'static str> {
    let mut names = Vec::new();
    if bbr {
        names.push(layer_name(Layer::Bbr));
    }
    if flash {
        names.push(layer_name(Layer::Flash));
    }
    names
}

/// The text of a reset kind for the buttons and the dialog.
pub(crate) fn reset_name(kind: ResetKind) -> &'static str {
    match kind {
        ResetKind::Hot => "Hot start",
        ResetKind::Warm => "Warm start",
        ResetKind::Cold => "Cold start",
        ResetKind::Restart => "Restart",
    }
}

/// The text of a confirm dialog: the action, the layers, the items, the new values.
pub(crate) fn confirm_text(confirm: &Confirm) -> String {
    match confirm {
        Confirm::Write {
            also_bbr,
            also_flash,
            items,
        } => {
            let list: Vec<String> = items
                .iter()
                .map(|(id, raw)| match info_of(*id) {
                    Some(info) => format!("{} = {}", info.name, confirm_value_text(&info, *raw)),
                    None => format!("0x{:08x} = {}", id.value(), raw.bits()),
                })
                .collect();
            format!(
                "Write {} to {}: {}.",
                count_text(items.len()),
                and_list(&write_layer_names(*also_bbr, *also_flash)),
                list.join(", ")
            )
        }
        Confirm::Defaults { bbr, flash } => {
            let names: Vec<&str> = screen_keys()
                .iter()
                .filter_map(|id| info_of(*id).map(|info| info.name))
                .collect();
            let layers = delete_layer_names(*bbr, *flash);
            if layers.is_empty() {
                "Choose BBR, Flash or both. Nothing is deleted until you press Delete.".to_owned()
            } else {
                format!(
                    "Delete {} from {}: {}. The defaults act after a restart.",
                    count_text(names.len()),
                    and_list(&layers),
                    names.join(", ")
                )
            }
        }
        Confirm::Reset(kind) => {
            let (mask, mode) = kind.parameters();
            let parameters = format!("navBbrMask 0x{mask:04x}, resetMode 0x{:02x}.", mode.value());
            match kind {
                ResetKind::Restart => format!(
                    "Restart the receiver: {parameters} The port closes. Values only in RAM are lost. Connect again after the restart."
                ),
                ResetKind::Hot | ResetKind::Warm | ResetKind::Cold => format!(
                    "{} of the GNSS part: {parameters} The port may close; this is not checked yet.",
                    reset_name(*kind)
                ),
            }
        }
    }
}

/// What a report of this model gives the caller.
#[derive(Debug, PartialEq)]
pub(crate) struct ReportEffect {
    /// Requests to queue now. They are polls of kind [`Request::Read`] only.
    pub(crate) follow_up: Vec<(Tag, Request)>,
    /// What the request was, for the status text.
    pub(crate) what: String,
}

/// The kinds of input of an item.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum InputKind {
    /// A check box.
    Bool,
    /// A combo box with the listed names.
    Named,
    /// A number in the unit of the key.
    Number,
}

/// The kind of input of a key.
pub(crate) fn input_kind(info: &KeyInfo) -> InputKind {
    if info.kind == ValueKind::L {
        InputKind::Bool
    } else if !keys::value_names(info.id).is_empty() {
        InputKind::Named
    } else {
        InputKind::Number
    }
}

/// The model of the configuration screen.
#[derive(Debug, Default)]
pub(crate) struct ConfigModel {
    columns: [Column; 4],
    builds: HashMap<usize, ColumnBuild>,
    edited: HashMap<KeyId, RawValue>,
    refused: HashMap<KeyId, String>,
    jobs: HashMap<Tag, Job>,
    writes: Vec<WriteJob>,
    item_job: HashMap<KeyId, usize>,
    connect: ConnectRead,
    confirm: Option<Confirm>,
    choose_bbr: bool,
    choose_flash: bool,
    note: String,
    restart_hint: bool,
}

/// The index of a layer in [`LAYERS`].
fn column_index(layer: Layer) -> Option<usize> {
    LAYERS.iter().position(|candidate| *candidate == layer)
}

impl ConfigModel {
    /// A model with no data.
    pub(crate) fn new() -> ConfigModel {
        ConfigModel::default()
    }

    // ---- reading -------------------------------------------------------------------

    /// Notes the read at connect (D4): `tag` is its request, `keys` its keys. The
    /// report of the tag fills the data of preset P4.
    pub(crate) fn expect_connect_read(&mut self, tag: Tag, keys: Vec<KeyId>) {
        self.jobs.insert(tag, Job::ConnectRead(keys));
    }

    /// The button Read: one poll per layer and 64 keys, in the order RAM, BBR, Flash,
    /// Default. Only polls: nothing is written.
    pub(crate) fn press_read(&mut self, tags: &mut TagIssuer) -> Vec<(Tag, Request)> {
        let mut requests = Vec::new();
        for layer in LAYERS {
            requests.extend(self.start_column_read(tags, layer, &screen_keys()));
        }
        self.note = "Reading all layers".to_owned();
        requests
    }

    /// Starts the read of a whole column; the keys are split into lists of at most
    /// [`MAX_ITEMS`].
    fn start_column_read(
        &mut self,
        tags: &mut TagIssuer,
        layer: Layer,
        read_keys: &[KeyId],
    ) -> Vec<(Tag, Request)> {
        let Some(index) = column_index(layer) else {
            return Vec::new();
        };
        let mut requests = Vec::new();
        for chunk in read_keys.chunks(MAX_ITEMS) {
            let tag = tags.issue();
            self.jobs.insert(
                tag,
                Job::Read {
                    layer,
                    keys: chunk.to_vec(),
                    purpose: ReadPurpose::Column,
                },
            );
            requests.push((
                tag,
                Request::Read(ReadRequest {
                    layer,
                    keys: chunk.to_vec(),
                }),
            ));
        }
        self.columns[index] = Column::Waiting;
        self.builds.insert(
            index,
            ColumnBuild {
                remaining: requests.len(),
                ..ColumnBuild::default()
            },
        );
        requests
    }

    /// The column of a layer.
    pub(crate) fn column(&self, layer: Layer) -> &Column {
        match column_index(layer) {
            Some(index) => &self.columns[index],
            None => &Column::Unread,
        }
    }

    /// The text of a cell: the value of the key in the layer, or why there is none.
    pub(crate) fn cell_text(&self, layer: Layer, info: &KeyInfo) -> String {
        match self.column(layer) {
            Column::Unread => String::new(),
            Column::Waiting => "reading".to_owned(),
            Column::Values { values, .. } => values
                .get(&info.id)
                .map_or_else(|| NOT_SET_TEXT.to_owned(), |raw| value_text(info, *raw)),
            Column::PollRejected => POLL_REJECTED_TEXT.to_owned(),
            Column::NoAnswer => NO_ANSWER_TEXT.to_owned(),
            Column::NotSent(reason) => format!("not sent: {reason}"),
        }
    }

    /// The note of a column: the clause of an answer that is not certain.
    pub(crate) fn column_note(&self, layer: Layer) -> Option<&'static str> {
        match self.column(layer) {
            Column::Values {
                uncertain: true, ..
            } => Some(UNCERTAIN_CLAUSE),
            _ => None,
        }
    }

    /// The value of a key in the RAM column.
    pub(crate) fn ram_value(&self, id: KeyId) -> Option<RawValue> {
        match &self.columns[0] {
            Column::Values { values, .. } => values.get(&id).copied(),
            _ => None,
        }
    }

    /// True after a read of RAM that gave values.
    pub(crate) fn has_ram_read(&self) -> bool {
        matches!(self.columns[0], Column::Values { .. })
    }

    // ---- reports -------------------------------------------------------------------

    /// True while a request of this model has no report. A write or a delete does not
    /// start then.
    pub(crate) fn busy(&self) -> bool {
        self.jobs.values().any(|job| !matches!(job, Job::Reset(_)))
    }

    /// Takes the report of a request of this model. Returns `None` for a tag that this
    /// model does not own. The follow-ups are polls only.
    pub(crate) fn on_report(
        &mut self,
        tags: &mut TagIssuer,
        report: &RequestReport,
    ) -> Option<ReportEffect> {
        let job = self.jobs.remove(&report.tag)?;
        let mut follow_up = Vec::new();
        let what = match job {
            Job::Read {
                layer,
                keys: asked,
                purpose,
            } => {
                self.on_read(layer, &asked, purpose, report);
                match purpose {
                    ReadPurpose::Column => format!("Read of {}", layer_name(layer)),
                    ReadPurpose::ReadBack(_) => format!("Read-back of {}", layer_name(layer)),
                }
            }
            Job::Write(index) => {
                follow_up = self.on_write_report(tags, index, report);
                self.write_name(index)
            }
            Job::Delete(layer) => {
                follow_up = self.on_delete_report(tags, layer, report);
                format!("Delete from {}", layer_name(layer))
            }
            Job::Reset(kind) => {
                self.note = match &report.outcome {
                    RequestOutcome::NotSent(reason) => {
                        format!("{} was not sent: {reason}", reset_name(kind))
                    }
                    _ => format!("{} was sent", reset_name(kind)),
                };
                reset_name(kind).to_owned()
            }
            Job::ConnectRead(asked) => {
                self.on_connect_read(&asked, report);
                "Read at connect".to_owned()
            }
        };
        Some(ReportEffect { follow_up, what })
    }

    /// The connection ended. No follow-up is made. A request without a report gets
    /// `NotSent` ("disconnected"), except a write and a delete: their frame may have
    /// been written already, so they say [`INTERRUPTED_TEXT`], never "not sent".
    pub(crate) fn on_disconnect(&mut self, tags: &mut TagIssuer) {
        let mut open: Vec<Tag> = self.jobs.keys().copied().collect();
        open.sort();
        for tag in open {
            match self.jobs.get(&tag) {
                Some(Job::Write(index)) => {
                    let index = *index;
                    self.jobs.remove(&tag);
                    if let Some(job) = self.writes.get_mut(index) {
                        job.answer = WriteEnd::Interrupted;
                    }
                    continue;
                }
                Some(Job::Delete(layer)) => {
                    let name = layer_name(*layer);
                    self.note = format!("Delete from {name}: {INTERRUPTED_TEXT}");
                    self.jobs.remove(&tag);
                    continue;
                }
                _ => {}
            }
            let report = RequestReport {
                tag,
                class_id: None,
                outcome: RequestOutcome::NotSent(DISCONNECTED_REASON.to_owned()),
                uncertain: false,
            };
            self.on_report(tags, &report);
        }
    }

    /// The values of a poll that gave an answer; `None` for any other end.
    fn answered(report: &RequestReport) -> Option<HashMap<KeyId, RawValue>> {
        let RequestOutcome::Read(ValGetResult {
            answer: Some(answer),
            outcome: AckOutcome::Acked,
        }) = &report.outcome
        else {
            return None;
        };
        Some(answer.items.iter().copied().collect())
    }

    fn on_read(
        &mut self,
        layer: Layer,
        asked: &[KeyId],
        purpose: ReadPurpose,
        report: &RequestReport,
    ) {
        let Some(index) = column_index(layer) else {
            return;
        };
        match purpose {
            ReadPurpose::Column => {
                let Some(mut build) = self.builds.remove(&index) else {
                    return;
                };
                match (&report.outcome, Self::answered(report)) {
                    (RequestOutcome::NotSent(reason), _) => {
                        build.not_sent = Some(reason.clone());
                    }
                    (_, Some(values)) => build.values.extend(values),
                    (RequestOutcome::Read(result), None) => {
                        if result.outcome == AckOutcome::Rejected {
                            build.rejected = true;
                        } else {
                            build.no_answer = true;
                        }
                    }
                    _ => build.no_answer = true,
                }
                build.uncertain |= report.uncertain;
                build.remaining = build.remaining.saturating_sub(1);
                if build.remaining == 0 {
                    self.columns[index] = if let Some(reason) = build.not_sent {
                        Column::NotSent(reason)
                    } else if build.rejected {
                        Column::PollRejected
                    } else if build.no_answer {
                        Column::NoAnswer
                    } else {
                        Column::Values {
                            values: build.values,
                            uncertain: build.uncertain,
                        }
                    };
                } else {
                    self.builds.insert(index, build);
                }
            }
            ReadPurpose::ReadBack(job_index) => {
                let answer = Self::answered(report);
                if let Column::Values { uncertain, .. } = &mut self.columns[index] {
                    *uncertain |= report.uncertain;
                }
                if let Some(values) = &answer
                    && let Column::Values { values: column, .. } = &mut self.columns[index]
                {
                    for id in asked {
                        match values.get(id) {
                            Some(raw) => {
                                column.insert(*id, *raw);
                            }
                            None => {
                                column.remove(id);
                            }
                        }
                    }
                }
                let Some(job) = self.writes.get_mut(job_index) else {
                    return;
                };
                job.readback_uncertain |= report.uncertain;
                for (id, written) in &job.items {
                    let verdict = match &answer {
                        None => Verdict::Failed,
                        Some(values) => match values.get(id) {
                            Some(read) if read == written => Verdict::Matches,
                            Some(read) => Verdict::Differs(info_of(*id).map_or_else(
                                || read.bits().to_string(),
                                |info| value_text(&info, *read),
                            )),
                            None => Verdict::Differs(NOT_SET_TEXT.to_owned()),
                        },
                    };
                    job.verdicts.insert((*id, layer.value()), verdict);
                }
            }
        }
    }

    fn on_write_report(
        &mut self,
        tags: &mut TagIssuer,
        index: usize,
        report: &RequestReport,
    ) -> Vec<(Tag, Request)> {
        let Some(job) = self.writes.get_mut(index) else {
            return Vec::new();
        };
        job.uncertain = report.uncertain;
        job.answer = match &report.outcome {
            RequestOutcome::Ack(AckOutcome::Acked) => WriteEnd::Acked,
            RequestOutcome::Ack(AckOutcome::Rejected) => WriteEnd::Rejected,
            RequestOutcome::NotSent(reason) => WriteEnd::NotSent(reason.clone()),
            _ => WriteEnd::NoAnswer,
        };
        // A certain rejection is final: nothing was applied (3.10.26). Every other end
        // is decided by reading back each written layer.
        let read_back = match job.answer {
            WriteEnd::Acked | WriteEnd::NoAnswer => true,
            WriteEnd::Rejected => job.uncertain,
            WriteEnd::Pending | WriteEnd::NotSent(_) | WriteEnd::Interrupted => false,
        };
        if !read_back {
            return Vec::new();
        }
        let layers = job.layers.clone();
        let item_keys: Vec<KeyId> = job.items.iter().map(|(id, _)| *id).collect();
        let mut requests = Vec::new();
        for layer in layers {
            let tag = tags.issue();
            self.jobs.insert(
                tag,
                Job::Read {
                    layer,
                    keys: item_keys.clone(),
                    purpose: ReadPurpose::ReadBack(index),
                },
            );
            requests.push((
                tag,
                Request::Read(ReadRequest {
                    layer,
                    keys: item_keys.clone(),
                }),
            ));
        }
        requests
    }

    fn on_delete_report(
        &mut self,
        tags: &mut TagIssuer,
        layer: Layer,
        report: &RequestReport,
    ) -> Vec<(Tag, Request)> {
        let name = layer_name(layer);
        match &report.outcome {
            RequestOutcome::Ack(AckOutcome::Acked) => {
                self.note =
                    format!("Delete from {name} acknowledged. The defaults act after a restart.");
                if report.uncertain {
                    self.note.push_str(UNCERTAIN_CLAUSE);
                }
                self.restart_hint = true;
                self.start_column_read(tags, layer, &screen_keys())
            }
            // A certain rejection is final. An uncertain one can be the late answer of an
            // earlier message, and no answer says nothing: the read of the layer decides.
            RequestOutcome::Ack(AckOutcome::Rejected) if !report.uncertain => {
                self.note = format!("Delete from {name} rejected by the receiver");
                Vec::new()
            }
            RequestOutcome::Ack(AckOutcome::Rejected) => {
                self.note = format!("Delete from {name}: rejected, not certain{UNCERTAIN_CLAUSE}");
                self.start_column_read(tags, layer, &screen_keys())
            }
            RequestOutcome::NotSent(reason) => {
                self.note = format!("Delete from {name} was not sent: {reason}");
                Vec::new()
            }
            _ => {
                self.note = format!("Delete from {name}: no answer from the receiver");
                self.start_column_read(tags, layer, &screen_keys())
            }
        }
    }

    fn on_connect_read(&mut self, asked: &[KeyId], report: &RequestReport) {
        self.connect = match Self::answered(report) {
            Some(values) if asked.iter().all(|id| values.contains_key(id)) => {
                ConnectRead::Values(values)
            }
            _ => ConnectRead::Failed,
        };
    }

    /// The state of an item that was written, if it was.
    pub(crate) fn item_status(&self, id: KeyId) -> Option<ItemStatus> {
        let index = *self.item_job.get(&id)?;
        self.writes.get(index).map(|job| job.status(id))
    }

    // ---- editing -------------------------------------------------------------------

    /// True when the user may edit the item (D5): its RAM column holds a value, it is
    /// not one of the three never-editable items, and a signal's constellation is on.
    pub(crate) fn is_editable(&self, id: KeyId) -> bool {
        let never = [
            keys::USBINPROT_UBX.id,
            keys::USBOUTPROT_UBX.id,
            keys::TMODE_MODE.id,
        ];
        if never.contains(&id) || self.ram_value(id).is_none() {
            return false;
        }
        !self.gated_off(id)
    }

    /// True when the key is a signal whose constellation is off.
    fn gated_off(&self, id: KeyId) -> bool {
        let Some(constellation) = keys::constellation_enable(id) else {
            return false;
        };
        let value = self
            .edited
            .get(&constellation)
            .or_else(|| match &self.columns[0] {
                Column::Values { values, .. } => values.get(&constellation),
                _ => None,
            });
        let on = value.is_some_and(|raw| raw.bits() != 0);
        !on
    }

    /// The value that the screen shows: the edited value, else the RAM value.
    pub(crate) fn current_value(&self, id: KeyId) -> Option<RawValue> {
        self.edited.get(&id).copied().or_else(|| self.ram_value(id))
    }

    /// True when the edited value of the item differs from its RAM value.
    pub(crate) fn is_changed(&self, id: KeyId) -> bool {
        match (self.edited.get(&id), self.ram_value(id)) {
            (Some(edited), Some(ram)) => *edited != ram,
            _ => false,
        }
    }

    /// The reason that the last edit of an item was refused.
    pub(crate) fn refused(&self, id: KeyId) -> Option<&str> {
        self.refused.get(&id).map(String::as_str)
    }

    /// Checks that the item may be edited now.
    fn check_editable(&mut self, id: KeyId) -> Result<KeyInfo, String> {
        let Some(info) = info_of(id) else {
            return Err("unknown key".to_owned());
        };
        if !self.is_editable(id) {
            let reason = "this item cannot be edited now".to_owned();
            self.refused.insert(id, reason.clone());
            return Err(reason);
        }
        Ok(info)
    }

    /// Takes a refusal or a value for an item.
    fn take_edit(&mut self, id: KeyId, result: Result<RawValue, String>) -> Result<(), String> {
        match result {
            Ok(raw) => {
                self.edited.insert(id, raw);
                self.refused.remove(&id);
                Ok(())
            }
            Err(reason) => {
                // A refused text leaves no older accepted value for the next write.
                self.edited.remove(&id);
                self.refused.insert(id, reason.clone());
                Err(reason)
            }
        }
    }

    /// Sets the edited value of a boolean item.
    pub(crate) fn set_bool(&mut self, id: KeyId, value: bool) -> Result<(), String> {
        let info = self.check_editable(id)?;
        let result = info.raw_from_bool(value).map_err(|error| error.to_string());
        self.take_edit(id, result)
    }

    /// Sets the edited value of an item with listed names to a listed value.
    pub(crate) fn set_named(&mut self, id: KeyId, bits: u64) -> Result<(), String> {
        let info = self.check_editable(id)?;
        let result = if keys::value_name(id, bits).is_some() {
            RawValue::new(info.kind.size(), bits).map_err(|error| error.to_string())
        } else {
            Err("this value is not listed".to_owned())
        };
        self.take_edit(id, result)
    }

    /// Sets the edited value of a number item, in the unit of the key. A value that
    /// the type cannot hold, or a limit of the document, refuses it.
    pub(crate) fn set_number(&mut self, id: KeyId, number: f64) -> Result<(), String> {
        let info = self.check_editable(id)?;
        let result = info
            .raw_from_number(number)
            .map_err(|error| error.to_string())
            .and_then(|raw| check_limits(&info, raw).map(|()| raw));
        self.take_edit(id, result)
    }

    /// Sets the edited value from the text of an input field.
    pub(crate) fn set_number_text(&mut self, id: KeyId, text: &str) -> Result<(), String> {
        match text.trim().parse::<f64>() {
            Ok(number) => self.set_number(id, number),
            Err(_) => {
                let reason = "this is not a number".to_owned();
                self.edited.remove(&id);
                self.refused.insert(id, reason.clone());
                Err(reason)
            }
        }
    }

    /// The number of an item as the input field shows it, without the unit.
    pub(crate) fn edit_text(&self, info: &KeyInfo) -> String {
        self.current_value(info.id)
            .and_then(|raw| info.to_number(raw).ok())
            .map(trim_number)
            .unwrap_or_default()
    }

    /// The text of the rate of an item: for `CFG-RATE-MEAS` the measurement rate, for
    /// `CFG-RATE-NAV` the navigation rate (measurement rate / `CFG-RATE-NAV`, 6.9.18).
    pub(crate) fn rate_text(&self, id: KeyId) -> Option<String> {
        let measurement = self
            .current_value(keys::RATE_MEAS.id)
            .and_then(|raw| keys::RATE_MEAS.to_number(raw).ok())
            .filter(|seconds| *seconds > 0.0)
            .map(|seconds| 1.0 / seconds)?;
        if id == keys::RATE_MEAS.id {
            return Some(hz_text(measurement));
        }
        if id == keys::RATE_NAV.id {
            let divisor = self.current_value(keys::RATE_NAV.id)?.bits();
            if divisor == 0 {
                return None;
            }
            return Some(hz_text(measurement / divisor as f64));
        }
        None
    }

    /// The items that a write would send: edited items with a RAM value that they
    /// differ from, in the order of the key list. A signal whose constellation is off
    /// is left out (6.9.23).
    pub(crate) fn changes(&self) -> Vec<(KeyId, RawValue)> {
        keys::ALL
            .iter()
            .filter_map(|info| {
                let edited = *self.edited.get(&info.id)?;
                let ram = self.ram_value(info.id)?;
                (edited != ram && !self.gated_off(info.id)).then_some((info.id, edited))
            })
            .collect()
    }

    // ---- presets -------------------------------------------------------------------

    /// True when the preset can be applied: a RAM read gave values and, for P4, the
    /// read at connect gave all its keys.
    pub(crate) fn preset_active(&self, preset: Preset) -> bool {
        self.has_ram_read()
            && match preset {
                Preset::MessagesBeforeConnect => matches!(self.connect, ConnectRead::Values(_)),
                _ => true,
            }
    }

    /// Why a preset cannot be applied now, as the user reads it, or `None` when it can.
    pub(crate) fn inactive_reason(&self, preset: Preset) -> Option<&'static str> {
        if !self.has_ram_read() {
            Some(PRESET_NEEDS_READ_TEXT)
        } else if preset == Preset::MessagesBeforeConnect
            && !matches!(self.connect, ConnectRead::Values(_))
        {
            Some(PRESET_NO_CONNECT_READ_TEXT)
        } else {
            None
        }
    }

    /// Sets the edited values of a preset. Returns the number of items set. It sets only
    /// editable items, except `CFG-TMODE-MODE` for P5. It builds no request and writes
    /// nothing: the user still presses Write.
    pub(crate) fn apply_preset(&mut self, preset: Preset) -> usize {
        if !self.preset_active(preset) {
            return 0;
        }
        let mut set = 0;
        for (id, raw) in self.preset_values(preset) {
            // P5 may set the time mode, which no edit can set (OQ-3).
            let time_mode = id == keys::TMODE_MODE.id
                && preset == Preset::TimeModeOff
                && self.ram_value(id).is_some();
            let allowed = time_mode || self.is_editable(id);
            if allowed {
                self.edited.insert(id, raw);
                self.refused.remove(&id);
                set += 1;
            }
        }
        self.note = format!(
            "Preset {}: {} set. Press Write to send.",
            preset.name(),
            count_text(set)
        );
        set
    }

    /// The values of a preset (D11).
    fn preset_values(&self, preset: Preset) -> Vec<(KeyId, RawValue)> {
        let on = |items: &[KeyInfo]| -> Vec<(KeyId, RawValue)> {
            items
                .iter()
                .filter_map(|info| Some((info.id, info.raw_from_number(MSGOUT_ON).ok()?)))
                .collect()
        };
        match preset {
            Preset::GuiMessages => on(&GUI_MESSAGE_ITEMS),
            Preset::RawForRecording => on(&RAW_MESSAGE_ITEMS),
            Preset::NoNmeaOnUsb => keys::USBOUTPROT_NMEA
                .raw_from_bool(false)
                .map(|raw| vec![(keys::USBOUTPROT_NMEA.id, raw)])
                .unwrap_or_default(),
            Preset::MessagesBeforeConnect => match &self.connect {
                ConnectRead::Values(values) => GUI_MESSAGE_ITEMS
                    .iter()
                    .chain(RAW_MESSAGE_ITEMS.iter())
                    .filter_map(|info| Some((info.id, *values.get(&info.id)?)))
                    .collect(),
                _ => Vec::new(),
            },
            Preset::TimeModeOff => {
                // Table 52 (6.9.28): the listed value named DISABLED.
                keys::value_names(keys::TMODE_MODE.id)
                    .iter()
                    .find(|(_, name)| *name == "DISABLED")
                    .and_then(|(bits, _)| RawValue::new(ValueSize::One, *bits).ok())
                    .map(|raw| vec![(keys::TMODE_MODE.id, raw)])
                    .unwrap_or_default()
            }
        }
    }

    // ---- buttons and dialogs ---------------------------------------------------------

    /// The choice "also write BBR".
    pub(crate) fn choose_bbr(&mut self, value: bool) {
        self.choose_bbr = value;
    }

    /// The choice "also write Flash".
    pub(crate) fn choose_flash(&mut self, value: bool) {
        self.choose_flash = value;
    }

    /// The layers chosen for the next write: BBR and Flash.
    pub(crate) fn chosen_layers(&self) -> (bool, bool) {
        (self.choose_bbr, self.choose_flash)
    }

    /// The dialog that is open.
    pub(crate) fn confirm(&self) -> Option<&Confirm> {
        self.confirm.as_ref()
    }

    /// The last note of the screen.
    pub(crate) fn note(&self) -> &str {
        &self.note
    }

    /// True after a delete was acknowledged: the screen shows the Restart button.
    pub(crate) fn restart_hint(&self) -> bool {
        self.restart_hint
    }

    /// The name of a write job for the status.
    fn write_name(&self, index: usize) -> String {
        let Some(job) = self.writes.get(index) else {
            return "Write".to_owned();
        };
        let names: Vec<&str> = job.layers.iter().map(|layer| layer_name(*layer)).collect();
        format!(
            "Write {} to {}",
            count_text(job.items.len()),
            and_list(&names)
        )
    }

    /// USER ACTION: the button Write changes. Builds the VALSET requests for RAM and the
    /// chosen BBR when Flash is not chosen. With Flash chosen it builds nothing and opens
    /// the confirm dialog; [`ConfigModel::confirm_ok`] builds the requests. The choices
    /// of BBR and Flash are off again after the button.
    pub(crate) fn press_write(&mut self, tags: &mut TagIssuer) -> Vec<(Tag, Request)> {
        let (also_bbr, also_flash) = self.chosen_layers();
        // The choices are off after every press, also when nothing is written.
        self.choose_bbr = false;
        self.choose_flash = false;
        if self.busy() {
            self.note = "Wait: an earlier request has no report yet".to_owned();
            return Vec::new();
        }
        let items = self.changes();
        if items.is_empty() {
            self.note = "No changes".to_owned();
            return Vec::new();
        }
        if also_flash {
            self.confirm = Some(Confirm::Write {
                also_bbr,
                also_flash,
                items,
            });
            return Vec::new();
        }
        self.write_requests(tags, also_bbr, also_flash, items)
    }

    /// Makes the VALSET requests of a write, in lists of at most [`MAX_ITEMS`].
    fn write_requests(
        &mut self,
        tags: &mut TagIssuer,
        also_bbr: bool,
        also_flash: bool,
        items: Vec<(KeyId, RawValue)>,
    ) -> Vec<(Tag, Request)> {
        let mut layers = vec![Layer::Ram];
        if also_bbr {
            layers.push(Layer::Bbr);
        }
        if also_flash {
            layers.push(Layer::Flash);
        }
        let mut requests = Vec::new();
        for chunk in items.chunks(MAX_ITEMS) {
            let tag = tags.issue();
            let index = self.writes.len();
            self.writes.push(WriteJob {
                items: chunk.to_vec(),
                layers: layers.clone(),
                answer: WriteEnd::Pending,
                uncertain: false,
                readback_uncertain: false,
                verdicts: HashMap::new(),
            });
            for (id, _) in chunk {
                self.item_job.insert(*id, index);
            }
            self.jobs.insert(tag, Job::Write(index));
            requests.push((
                tag,
                Request::User(UserRequest::Write {
                    also_bbr,
                    also_flash,
                    items: chunk.to_vec(),
                }),
            ));
        }
        self.note = format!("Writing {}", count_text(items.len()));
        requests
    }

    /// The button Back to defaults: opens the dialog with both layers off.
    pub(crate) fn ask_defaults(&mut self) {
        if !self.busy() {
            self.confirm = Some(Confirm::Defaults {
                bbr: false,
                flash: false,
            });
        }
    }

    /// The check boxes of the dialog Back to defaults.
    pub(crate) fn set_defaults_layers(&mut self, bbr: bool, flash: bool) {
        if let Some(Confirm::Defaults { .. }) = self.confirm {
            self.confirm = Some(Confirm::Defaults { bbr, flash });
        }
    }

    /// The buttons Hot, Warm, Cold and Restart: open the confirm dialog. They build
    /// nothing.
    pub(crate) fn ask_reset(&mut self, kind: ResetKind) {
        self.confirm = Some(Confirm::Reset(kind));
    }

    /// The Cancel of a dialog: nothing is sent.
    pub(crate) fn confirm_cancel(&mut self) {
        self.confirm = None;
        self.choose_bbr = false;
        self.choose_flash = false;
    }

    /// True when the OK of the open dialog can build a request: the dialog Back to
    /// defaults needs a layer.
    pub(crate) fn confirm_ready(&self) -> bool {
        match &self.confirm {
            Some(Confirm::Defaults { bbr, flash }) => *bbr || *flash,
            Some(_) => true,
            None => false,
        }
    }

    /// USER ACTION: the OK of the open dialog. This builds the requests that the dialog
    /// names: the Flash write, one delete for each chosen layer, or the reset.
    pub(crate) fn confirm_ok(&mut self, tags: &mut TagIssuer) -> Vec<(Tag, Request)> {
        if !self.confirm_ready() {
            return Vec::new();
        }
        let Some(confirm) = self.confirm.take() else {
            return Vec::new();
        };
        match confirm {
            Confirm::Write {
                also_bbr,
                also_flash,
                items,
            } => self.write_requests(tags, also_bbr, also_flash, items),
            Confirm::Defaults { bbr, flash } => {
                let mut requests = Vec::new();
                for (chosen, layer) in [(bbr, Layer::Bbr), (flash, Layer::Flash)] {
                    if !chosen {
                        continue;
                    }
                    let tag = tags.issue();
                    self.jobs.insert(tag, Job::Delete(layer));
                    requests.push((
                        tag,
                        Request::User(UserRequest::Delete {
                            bbr: layer == Layer::Bbr,
                            flash: layer == Layer::Flash,
                            keys: screen_keys(),
                        }),
                    ));
                }
                self.note = "Deleting the saved values".to_owned();
                requests
            }
            Confirm::Reset(kind) => {
                let tag = tags.issue();
                self.jobs.insert(tag, Job::Reset(kind));
                self.note = format!("Sending: {}", reset_name(kind));
                vec![(tag, Request::User(UserRequest::Reset(kind)))]
            }
        }
    }
}

/// The limits of the document (6.9.18) for a raw value, as text of the refusal.
fn check_limits(info: &KeyInfo, raw: RawValue) -> Result<(), String> {
    if info.id == keys::RATE_MEAS.id {
        let shortest = SHORTEST_MEASUREMENT_PERIOD.as_millis() / RATE_MEAS_RAW_MS;
        if u128::from(raw.bits()) < shortest {
            return Err(format!(
                "the measurement period must be at least {} ms",
                shortest
            ));
        }
    } else if info.id == keys::RATE_NAV.id && !(RATE_NAV_MIN..=RATE_NAV_MAX).contains(&raw.bits()) {
        return Err(format!(
            "the navigation ratio must be from {RATE_NAV_MIN} to {RATE_NAV_MAX}"
        ));
    }
    Ok(())
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::session::request_frame;
    use rtklib2_formats::ubx::cfg::ValGet;

    /// The clause of an answer that is not certain (RR-25, D9), written by hand.
    const CLAUSE: &str = " (not certain: an earlier message of the same kind had no answer)";

    /// The bytes of the write of CFG-NAVSPG-DYNMODEL = 2 to RAM and BBR, written by hand
    /// (UBX-22008968 R01, 3.10.26.1 and 3.4; the Key ID is 0x20110021, 6.9.14). The
    /// checksum f0 5b comes from a separate script.
    const WRITE_RAM_BBR_DYNMODEL_BYTES: [u8; 17] = [
        0xb5, 0x62, 0x06, 0x8a, 0x09, 0x00, 0x00, 0x03, 0x00, 0x00, 0x21, 0x00, 0x11, 0x20, 0x02,
        0xf0, 0x5b,
    ];
    /// The same write to RAM only (layers 0x01; checksum worked out by a separate script).
    const WRITE_RAM_DYNMODEL_BYTES: [u8; 17] = [
        0xb5, 0x62, 0x06, 0x8a, 0x09, 0x00, 0x00, 0x01, 0x00, 0x00, 0x21, 0x00, 0x11, 0x20, 0x02,
        0xee, 0x4b,
    ];
    /// The write of CFG-TMODE-MODE = 0 to RAM (3.10.26.1, Key ID 0x20030001, 6.9.28).
    const WRITE_RAM_TMODE_BYTES: [u8; 17] = [
        0xb5, 0x62, 0x06, 0x8a, 0x09, 0x00, 0x00, 0x01, 0x00, 0x00, 0x01, 0x00, 0x03, 0x20, 0x00,
        0xbe, 0x7f,
    ];
    /// The write of CFG-NAVSPG-DYNMODEL = 2 to RAM and Flash (layers 0x05), and to RAM,
    /// BBR and Flash (0x07): bit 0 RAM, bit 1 BBR, bit 2 Flash (3.10.26.1, page 97 of
    /// UBX-22008968 R01). The sums were worked out with a separate python script.
    const WRITE_RAM_FLASH_DYNMODEL_BYTES: [u8; 17] = [
        0xb5, 0x62, 0x06, 0x8a, 0x09, 0x00, 0x00, 0x05, 0x00, 0x00, 0x21, 0x00, 0x11, 0x20, 0x02,
        0xf2, 0x6b,
    ];
    const WRITE_RAM_BBR_FLASH_DYNMODEL_BYTES: [u8; 17] = [
        0xb5, 0x62, 0x06, 0x8a, 0x09, 0x00, 0x00, 0x07, 0x00, 0x00, 0x21, 0x00, 0x11, 0x20, 0x02,
        0xf4, 0x7b,
    ];
    /// CFG-RATE-MEAS (U2) = 200, then CFG-NAVSPG-DYNMODEL (E1) = 2, in the order of the
    /// screen's key list.
    const WRITE_RAM_TWO_ITEMS_BYTES: [u8; 23] = [
        0xb5, 0x62, 0x06, 0x8a, 0x0f, 0x00, 0x00, 0x01, 0x00, 0x00, 0x01, 0x00, 0x21, 0x30, 0xc8,
        0x00, 0x21, 0x00, 0x11, 0x20, 0x02, 0x0e, 0x79,
    ];
    /// The VALDEL of the screen for Flash (layers 0x04, 3.10.24.1, page 93): header,
    /// 168-byte payload (version, layers, 2 reserved bytes, 41 keys); the first 10 bytes.
    const DELETE_FLASH_HEAD: [u8; 10] =
        [0xb5, 0x62, 0x06, 0x8c, 0xa8, 0x00, 0x00, 0x04, 0x00, 0x00];

    const RESET_BYTES: [(ResetKind, [u8; 12]); 4] = [
        (
            ResetKind::Hot,
            [
                0xb5, 0x62, 0x06, 0x04, 0x04, 0x00, 0x00, 0x00, 0x02, 0x00, 0x10, 0x68,
            ],
        ),
        (
            ResetKind::Warm,
            [
                0xb5, 0x62, 0x06, 0x04, 0x04, 0x00, 0x01, 0x00, 0x02, 0x00, 0x11, 0x6c,
            ],
        ),
        (
            ResetKind::Cold,
            [
                0xb5, 0x62, 0x06, 0x04, 0x04, 0x00, 0xff, 0xff, 0x02, 0x00, 0x0e, 0x61,
            ],
        ),
        (
            ResetKind::Restart,
            [
                0xb5, 0x62, 0x06, 0x04, 0x04, 0x00, 0x00, 0x00, 0x01, 0x00, 0x0f, 0x66,
            ],
        ),
    ];

    fn raw(info: &KeyInfo, bits: u64) -> RawValue {
        RawValue::new(info.kind.size(), bits).unwrap()
    }

    /// The RAM value of every key in the fixture. Values differ between keys, so a swap
    /// of two keys changes a result: DYNMODEL 4 (AUTOMOT), FIXMODE 3 (AUTO),
    /// DGNSSMODE 3 (RTK_FIXED), TMODE-MODE 1 (SURVEY_IN). GLONASS is off, everything
    /// else on, ITFM off.
    fn ram_fixture_value(info: &KeyInfo) -> RawValue {
        let bits = if info.id == keys::RATE_MEAS.id {
            1000
        } else if info.id == keys::RATE_NAV.id {
            1
        } else if info.id == keys::NAVSPG_DYNMODEL.id {
            4
        } else if info.id == keys::NAVSPG_FIXMODE.id {
            3
        } else if info.id == keys::NAVSPG_INFIL_MINELEV.id {
            10
        } else if info.id == keys::NAVSPG_INFIL_MINCNO.id {
            6
        } else if info.id == keys::NAVHPG_DGNSSMODE.id {
            3
        } else if info.id == keys::TMODE_MODE.id {
            1
        } else if info.id == keys::ITFM_ENABLE.id
            || info.id == keys::SIGNAL_GLO_ENA.id
            || info.kind != ValueKind::L && info.name.starts_with("CFG-MSGOUT-")
        {
            0
        } else {
            1
        };
        raw(info, bits)
    }

    fn ram_fixture() -> Vec<(KeyId, RawValue)> {
        keys::ALL
            .iter()
            .map(|info| (info.id, ram_fixture_value(info)))
            .collect()
    }

    fn answer(layer: Layer, items: Vec<(KeyId, RawValue)>) -> RequestOutcome {
        RequestOutcome::Read(ValGetResult {
            answer: Some(ValGet {
                layer,
                position: 0,
                items,
            }),
            outcome: AckOutcome::Acked,
        })
    }

    fn read_end(outcome: AckOutcome) -> RequestOutcome {
        RequestOutcome::Read(ValGetResult {
            answer: None,
            outcome,
        })
    }

    fn report(tag: Tag, outcome: RequestOutcome, uncertain: bool) -> RequestReport {
        RequestReport {
            tag,
            class_id: None,
            outcome,
            uncertain,
        }
    }

    /// A model that has read all four layers: RAM holds the fixture, the others hold
    /// nothing (an empty answer).
    pub(crate) fn loaded() -> (ConfigModel, TagIssuer) {
        let mut model = ConfigModel::new();
        let mut tags = TagIssuer::default();
        let requests = model.press_read(&mut tags);
        for (tag, request) in requests {
            let Request::Read(read) = request else {
                panic!("a read is a poll");
            };
            let items = if read.layer == Layer::Ram {
                ram_fixture()
            } else {
                Vec::new()
            };
            let effect = model
                .on_report(&mut tags, &report(tag, answer(read.layer, items), false))
                .unwrap();
            assert!(effect.follow_up.is_empty());
        }
        (model, tags)
    }

    // ---- groups ----------------------------------------------------------------------

    #[test]
    fn every_key_is_in_exactly_one_row_and_the_screen_has_41_keys() {
        let mut seen = Vec::new();
        for group in Group::ALL {
            for row in group_rows(group) {
                seen.push(row.info.id);
            }
        }
        assert_eq!(seen.len(), keys::ALL.len());
        assert_eq!(seen.len(), 41);
        for info in keys::ALL {
            assert_eq!(
                seen.iter().filter(|id| **id == info.id).count(),
                1,
                "{}",
                info.name
            );
        }
        // Group sizes of the record (D5): 2, 18, 4, 1, 1, 1, 6, 8.
        let sizes: Vec<usize> = Group::ALL.iter().map(|g| group_rows(*g).len()).collect();
        assert_eq!(sizes, [2, 18, 4, 1, 1, 1, 6, 8]);
    }

    #[test]
    fn signals_stand_under_their_constellation() {
        let rows = group_rows(Group::Systems);
        let names: Vec<(&str, bool)> = rows.iter().map(|r| (r.info.name, r.indented)).collect();
        assert_eq!(names[0], ("CFG-SIGNAL-GPS_ENA", false));
        assert_eq!(names[1], ("CFG-SIGNAL-GPS_L1CA_ENA", true));
        assert_eq!(names[2], ("CFG-SIGNAL-GPS_L2C_ENA", true));
        assert_eq!(names[3], ("CFG-SIGNAL-SBAS_ENA", false));
        assert_eq!(names[4], ("CFG-SIGNAL-SBAS_L1CA_ENA", true));
        assert_eq!(rows.iter().filter(|r| !r.indented).count(), 6);
    }

    // ---- read ------------------------------------------------------------------------

    #[test]
    fn read_gives_four_polls_with_all_keys_in_the_order_of_the_layers() {
        let mut model = ConfigModel::new();
        let mut tags = TagIssuer::default();
        let requests = model.press_read(&mut tags);
        assert_eq!(requests.len(), 4);
        let all: Vec<KeyId> = keys::ALL.iter().map(|info| info.id).collect();
        let layers: Vec<u8> = requests
            .iter()
            .map(|(_, request)| match request {
                Request::Read(read) => {
                    assert_eq!(read.keys, all);
                    read.layer.value()
                }
                other => panic!("not a poll: {other:?}"),
            })
            .collect();
        // 3.10.25: RAM 0, BBR 1, Flash 2, Default 7.
        assert_eq!(layers, [0, 1, 2, 7]);
        assert_eq!(model.column(Layer::Ram), &Column::Waiting);
    }

    #[test]
    fn a_list_of_70_keys_splits_into_64_and_6() {
        let mut model = ConfigModel::new();
        let mut tags = TagIssuer::default();
        let many: Vec<KeyId> = (0..70).map(|n| KeyId::new(0x2091_0000 + n)).collect();
        let requests = model.start_column_read(&mut tags, Layer::Ram, &many);
        let sizes: Vec<usize> = requests
            .iter()
            .map(|(_, request)| match request {
                Request::Read(read) => read.keys.len(),
                other => panic!("not a poll: {other:?}"),
            })
            .collect();
        assert_eq!(sizes, [64, 6]);
        // The column is complete only after both answers.
        let first = report(requests[0].0, answer(Layer::Ram, vec![]), false);
        model.on_report(&mut tags, &first);
        assert_eq!(model.column(Layer::Ram), &Column::Waiting);
        let second = report(requests[1].0, answer(Layer::Ram, vec![]), false);
        model.on_report(&mut tags, &second);
        assert!(matches!(model.column(Layer::Ram), Column::Values { .. }));
    }

    #[test]
    fn a_key_that_is_not_in_the_answer_is_not_set() {
        let (model, _) = loaded();
        // The fixture has every key in RAM, the other layers have none.
        let dynmodel = keys::NAVSPG_DYNMODEL;
        assert_eq!(model.cell_text(Layer::Ram, &dynmodel), "AUTOMOT");
        assert_eq!(model.cell_text(Layer::Bbr, &dynmodel), "not set");
        assert_eq!(model.cell_text(Layer::Default, &dynmodel), "not set");
    }

    fn column_after(outcome: RequestOutcome, uncertain: bool) -> ConfigModel {
        let mut model = ConfigModel::new();
        let mut tags = TagIssuer::default();
        let requests = model.press_read(&mut tags);
        model.on_report(&mut tags, &report(requests[1].0, outcome, uncertain));
        model
    }

    #[test]
    fn a_rejected_or_unanswered_poll_shows_its_text() {
        let rejected = column_after(read_end(AckOutcome::Rejected), false);
        assert_eq!(
            rejected.cell_text(Layer::Bbr, &keys::RATE_MEAS),
            "poll rejected"
        );
        let silent = column_after(read_end(AckOutcome::NoAnswer), false);
        assert_eq!(silent.cell_text(Layer::Bbr, &keys::RATE_MEAS), "no answer");
        // ACK-ACK without an answer frame is "no answer" too.
        let no_frame = column_after(read_end(AckOutcome::Acked), false);
        assert_eq!(
            no_frame.cell_text(Layer::Bbr, &keys::RATE_MEAS),
            "no answer"
        );
        let not_sent = column_after(RequestOutcome::NotSent("gone".to_owned()), false);
        assert_eq!(
            not_sent.cell_text(Layer::Bbr, &keys::RATE_MEAS),
            "not sent: gone"
        );
    }

    #[test]
    fn an_uncertain_answer_adds_the_clause_to_its_column() {
        let certain = column_after(answer(Layer::Bbr, vec![]), false);
        assert_eq!(certain.column_note(Layer::Bbr), None);
        let uncertain = column_after(answer(Layer::Bbr, vec![]), true);
        assert_eq!(uncertain.column_note(Layer::Bbr), Some(CLAUSE));
    }

    #[test]
    fn a_report_of_another_tag_is_not_taken() {
        let mut model = ConfigModel::new();
        let mut tags = TagIssuer::default();
        let stranger = tags.issue();
        assert!(
            model
                .on_report(
                    &mut tags,
                    &report(stranger, read_end(AckOutcome::Acked), false)
                )
                .is_none()
        );
    }

    // ---- edit ------------------------------------------------------------------------

    #[test]
    fn nothing_is_editable_before_a_ram_read() {
        let mut model = ConfigModel::new();
        for info in keys::ALL {
            assert!(!model.is_editable(info.id), "{}", info.name);
        }
        assert!(model.set_bool(keys::SIGNAL_GPS_ENA.id, false).is_err());
        assert!(model.set_number(keys::RATE_MEAS.id, 0.2).is_err());
        assert!(!model.has_ram_read());
    }

    #[test]
    fn a_ram_read_makes_the_items_editable_except_the_three_that_never_are() {
        let (model, _) = loaded();
        let never = [
            keys::USBINPROT_UBX.id,
            keys::USBOUTPROT_UBX.id,
            keys::TMODE_MODE.id,
        ];
        for info in keys::ALL {
            if never.contains(&info.id) || info.id == keys::SIGNAL_GLO_L1_ENA.id {
                continue;
            }
            if info.id == keys::SIGNAL_GLO_L2_ENA.id {
                continue;
            }
            assert!(model.is_editable(info.id), "{}", info.name);
        }
        for id in never {
            assert!(!model.is_editable(id));
        }
    }

    #[test]
    fn a_signal_is_editable_only_while_its_constellation_is_on() {
        let (mut model, _) = loaded();
        // GPS is on in RAM: its signals can be edited. GLONASS is off in RAM.
        assert!(model.is_editable(keys::SIGNAL_GPS_L1CA_ENA.id));
        assert!(!model.is_editable(keys::SIGNAL_GLO_L1_ENA.id));
        // Turning GPS off by an edit takes its signals away; turning GLONASS on gives
        // its signals.
        model.set_bool(keys::SIGNAL_GPS_ENA.id, false).unwrap();
        assert!(!model.is_editable(keys::SIGNAL_GPS_L1CA_ENA.id));
        model.set_bool(keys::SIGNAL_GLO_ENA.id, true).unwrap();
        assert!(model.is_editable(keys::SIGNAL_GLO_L1_ENA.id));
        assert!(model.is_editable(keys::SIGNAL_GLO_L2_ENA.id));
        // GPS is off now, but QZSS stays on: another constellation does not matter.
        assert!(model.is_editable(keys::SIGNAL_QZSS_L1CA_ENA.id));
    }

    #[test]
    fn an_edit_of_a_signal_whose_constellation_went_off_is_not_written() {
        let (mut model, _) = loaded();
        model.set_bool(keys::SIGNAL_GPS_L1CA_ENA.id, false).unwrap();
        assert_eq!(model.changes().len(), 1);
        model.set_bool(keys::SIGNAL_GPS_ENA.id, false).unwrap();
        // The GPS_ENA change stays, the signal change is left out (6.9.23).
        let ids: Vec<KeyId> = model.changes().iter().map(|(id, _)| *id).collect();
        assert_eq!(ids, [keys::SIGNAL_GPS_ENA.id]);
    }

    #[test]
    fn the_three_items_refuse_every_edit() {
        let (mut model, _) = loaded();
        assert!(model.set_bool(keys::USBINPROT_UBX.id, false).is_err());
        assert!(model.set_bool(keys::USBOUTPROT_UBX.id, false).is_err());
        assert!(model.set_named(keys::TMODE_MODE.id, 0).is_err());
        assert!(model.set_number(keys::TMODE_MODE.id, 0.0).is_err());
        assert!(model.changes().is_empty());
        assert!(model.refused(keys::USBINPROT_UBX.id).is_some());
    }

    // 6.9.18: CFG-RATE-MEAS minimum 25 (raw unit 1 ms, scale 0.001 s).
    #[test]
    fn the_measurement_period_has_a_lower_limit_of_25_ms() {
        let (mut model, _) = loaded();
        let id = keys::RATE_MEAS.id;
        assert!(model.set_number(id, 0.024).is_err());
        assert!(model.refused(id).unwrap().contains("25 ms"));
        assert_eq!(model.current_value(id), Some(raw(&keys::RATE_MEAS, 1000)));
        model.set_number(id, 0.025).unwrap();
        assert_eq!(model.current_value(id), Some(raw(&keys::RATE_MEAS, 25)));
        assert_eq!(model.refused(id), None);
    }

    // 6.9.18: CFG-RATE-NAV minimum 1, maximum 127.
    #[test]
    fn the_navigation_ratio_is_from_1_to_127() {
        let (mut model, _) = loaded();
        let id = keys::RATE_NAV.id;
        assert!(model.set_number(id, 0.0).is_err());
        assert!(model.set_number(id, 128.0).is_err());
        model.set_number(id, 1.0).unwrap();
        model.set_number(id, 127.0).unwrap();
        assert_eq!(model.current_value(id), Some(raw(&keys::RATE_NAV, 127)));
        assert!(model.set_number(id, 128.0).is_err());
        assert_eq!(
            model.current_value(id),
            Some(raw(&keys::RATE_NAV, 1)),
            "a refused value takes the edit away: the RAM value shows again"
        );
    }

    // N2: typing 200 into the navigation ratio takes 2, 20 and then refuses 200. The
    // refusal must not leave the 20 for the next write.
    #[test]
    fn a_refused_text_leaves_no_older_accepted_value_for_the_next_write() {
        let (mut model, mut tags) = loaded();
        let id = keys::RATE_NAV.id;
        model.set_number_text(id, "2").unwrap();
        model.set_number_text(id, "20").unwrap();
        assert_eq!(model.changes(), vec![(id, raw(&keys::RATE_NAV, 20))]);
        assert!(model.set_number_text(id, "200").is_err());
        assert!(model.refused(id).is_some());
        assert!(!model.edited.contains_key(&id), "the item has no edit");
        assert!(model.changes().is_empty());
        assert!(
            model.press_write(&mut tags).is_empty(),
            "Write builds no request"
        );
        // A text that is not a number does the same.
        model.set_number_text(id, "3").unwrap();
        assert!(model.set_number_text(id, "3x").is_err());
        assert!(model.changes().is_empty());
        // And a value of the type that cannot hold it.
        model.set_number(id, 4.0).unwrap();
        assert!(model.set_number(id, 70000.0).is_err());
        assert!(model.changes().is_empty());
    }

    #[test]
    fn a_value_that_the_type_cannot_hold_is_refused() {
        let (mut model, _) = loaded();
        // CFG-NAVSPG-INFIL_MINCNO is U1: 256 does not fit, 255 does.
        let id = keys::NAVSPG_INFIL_MINCNO.id;
        assert!(model.set_number(id, 256.0).is_err());
        assert!(model.set_number(id, 255.0).is_ok());
        assert!(model.set_number_text(id, "abc").is_err());
        assert!(model.set_number_text(id, " 20 ").is_ok());
        assert_eq!(
            model.current_value(id),
            Some(raw(&keys::NAVSPG_INFIL_MINCNO, 20))
        );
    }

    #[test]
    fn rates_are_shown_in_hz() {
        let (mut model, _) = loaded();
        // 1000 ms and ratio 1 in the fixture.
        assert_eq!(model.rate_text(keys::RATE_MEAS.id).as_deref(), Some("1 Hz"));
        model.set_number(keys::RATE_MEAS.id, 0.1).unwrap();
        assert_eq!(
            model.rate_text(keys::RATE_MEAS.id).as_deref(),
            Some("10 Hz")
        );
        model.set_number(keys::RATE_MEAS.id, 0.2).unwrap();
        model.set_number(keys::RATE_NAV.id, 2.0).unwrap();
        assert_eq!(model.rate_text(keys::RATE_MEAS.id).as_deref(), Some("5 Hz"));
        assert_eq!(
            model.rate_text(keys::RATE_NAV.id).as_deref(),
            Some("2.5 Hz")
        );
        assert_eq!(model.rate_text(keys::NAVSPG_DYNMODEL.id), None);
    }

    #[test]
    fn listed_values_show_their_names_and_other_values_are_not_listed() {
        let dynmodel = keys::NAVSPG_DYNMODEL;
        assert_eq!(value_text(&dynmodel, raw(&dynmodel, 4)), "AUTOMOT");
        assert_eq!(value_text(&dynmodel, raw(&dynmodel, 1)), "not listed (1)");
        assert_eq!(confirm_value_text(&dynmodel, raw(&dynmodel, 2)), "STAT (2)");
        assert_eq!(
            confirm_value_text(&dynmodel, raw(&dynmodel, 1)),
            "not listed (1)"
        );
        assert_eq!(
            value_text(
                &keys::SIGNAL_GPS_ENA,
                keys::SIGNAL_GPS_ENA.raw_from_bool(true).unwrap()
            ),
            "true"
        );
        assert_eq!(
            value_text(&keys::RATE_MEAS, raw(&keys::RATE_MEAS, 200)),
            "0.2 s"
        );
        assert_eq!(
            value_text(
                &keys::NAVSPG_INFIL_MINCNO,
                raw(&keys::NAVSPG_INFIL_MINCNO, 6)
            ),
            "6 dBHz"
        );
        let (mut model, _) = loaded();
        assert!(model.set_named(keys::NAVSPG_DYNMODEL.id, 1).is_err());
        assert!(model.set_named(keys::NAVSPG_DYNMODEL.id, 2).is_ok());
    }

    // ---- write -----------------------------------------------------------------------

    /// Edits DYNMODEL to 2 (STAT) and presses Write with the choices given.
    fn write_dynmodel(bbr: bool, flash: bool) -> (ConfigModel, TagIssuer, Vec<(Tag, Request)>) {
        let (mut model, mut tags) = loaded();
        model.set_named(keys::NAVSPG_DYNMODEL.id, 2).unwrap();
        model.choose_bbr(bbr);
        model.choose_flash(flash);
        let requests = model.press_write(&mut tags);
        (model, tags, requests)
    }

    #[test]
    fn nothing_changed_means_no_request() {
        let (mut model, mut tags) = loaded();
        assert!(model.press_write(&mut tags).is_empty());
        assert_eq!(model.note(), "No changes");
        // An edit back to the RAM value is no change.
        model.set_named(keys::NAVSPG_DYNMODEL.id, 4).unwrap();
        assert!(model.changes().is_empty());
        assert!(model.press_write(&mut tags).is_empty());
    }

    #[test]
    fn only_changed_items_are_written_and_ram_is_always_part() {
        let (mut model, mut tags) = loaded();
        model.set_named(keys::NAVSPG_DYNMODEL.id, 2).unwrap();
        model.set_named(keys::NAVSPG_FIXMODE.id, 3).unwrap(); // the RAM value
        model.set_bool(keys::SIGNAL_GPS_L2C_ENA.id, true).unwrap(); // the RAM value
        let requests = model.press_write(&mut tags);
        assert_eq!(requests.len(), 1);
        let expected = Request::User(UserRequest::Write {
            also_bbr: false,
            also_flash: false,
            items: vec![(keys::NAVSPG_DYNMODEL.id, raw(&keys::NAVSPG_DYNMODEL, 2))],
        });
        assert_eq!(requests[0].1, expected);
        // RAM only: layers byte 0x01 in the bytes of the frame.
        let bytes = request_frame(&requests[0].1).unwrap().to_bytes();
        assert_eq!(bytes, WRITE_RAM_DYNMODEL_BYTES);
    }

    #[test]
    fn bbr_is_part_of_the_write_only_when_chosen_and_the_choice_is_off_after_it() {
        let (mut model, _tags, requests) = write_dynmodel(true, false);
        assert_eq!(requests.len(), 1);
        let bytes = request_frame(&requests[0].1).unwrap().to_bytes();
        assert_eq!(bytes, WRITE_RAM_BBR_DYNMODEL_BYTES);
        assert_eq!(model.chosen_layers(), (false, false));
        assert!(model.confirm().is_none());
        let _ = &mut model;
    }

    #[test]
    fn a_flash_choice_builds_nothing_until_the_confirm() {
        let (mut model, mut tags, requests) = write_dynmodel(false, true);
        assert!(requests.is_empty());
        assert_eq!(model.chosen_layers(), (false, false));
        let confirm = model.confirm().cloned().unwrap();
        assert_eq!(
            confirm_text(&confirm),
            "Write 1 item to RAM and Flash: CFG-NAVSPG-DYNMODEL = STAT (2)."
        );
        // Cancel: still nothing.
        model.confirm_cancel();
        assert!(model.confirm().is_none());
        assert!(model.confirm_ok(&mut tags).is_empty());
        // Press again and confirm: the write with the Flash bit.
        model.choose_flash(true);
        assert!(model.press_write(&mut tags).is_empty());
        let requests = model.confirm_ok(&mut tags);
        assert_eq!(requests.len(), 1);
        assert_eq!(
            requests[0].1,
            Request::User(UserRequest::Write {
                also_bbr: false,
                also_flash: true,
                items: vec![(keys::NAVSPG_DYNMODEL.id, raw(&keys::NAVSPG_DYNMODEL, 2))],
            })
        );
        assert!(model.confirm().is_none());
    }

    // Every way to reach Flash: the confirm builds exactly the request with the Flash
    // bit, with the bytes of the document, and the choices are off after the button.
    #[test]
    fn the_confirm_of_a_flash_write_builds_exactly_ram_and_flash_or_ram_bbr_and_flash() {
        for (bbr, expected_bytes) in [
            (false, WRITE_RAM_FLASH_DYNMODEL_BYTES),
            (true, WRITE_RAM_BBR_FLASH_DYNMODEL_BYTES),
        ] {
            let (mut model, mut tags, requests) = write_dynmodel(bbr, true);
            assert!(requests.is_empty(), "the button builds nothing with Flash");
            assert_eq!(
                model.chosen_layers(),
                (false, false),
                "off after the button"
            );
            let built = model.confirm_ok(&mut tags);
            assert_eq!(built.len(), 1);
            assert_eq!(
                built[0].1,
                Request::User(UserRequest::Write {
                    also_bbr: bbr,
                    also_flash: true,
                    items: vec![(keys::NAVSPG_DYNMODEL.id, raw(&keys::NAVSPG_DYNMODEL, 2))],
                })
            );
            assert_eq!(
                request_frame(&built[0].1).unwrap().to_bytes(),
                expected_bytes
            );
            assert_eq!(
                model.chosen_layers(),
                (false, false),
                "off after the confirm"
            );
            assert!(model.confirm().is_none());
        }
    }

    #[test]
    fn two_items_of_different_sizes_go_out_in_one_frame_in_the_order_of_the_keys() {
        let (mut model, mut tags) = loaded();
        // Edited in the opposite order: the list still follows the key list.
        model.set_named(keys::NAVSPG_DYNMODEL.id, 2).unwrap();
        model.set_number(keys::RATE_MEAS.id, 0.2).unwrap();
        let requests = model.press_write(&mut tags);
        assert_eq!(requests.len(), 1);
        assert_eq!(
            request_frame(&requests[0].1).unwrap().to_bytes(),
            WRITE_RAM_TWO_ITEMS_BYTES
        );
    }

    #[test]
    fn back_to_defaults_with_flash_builds_exactly_the_flash_delete_and_its_read() {
        let (mut model, mut tags) = loaded();
        let all: Vec<KeyId> = keys::ALL.iter().map(|info| info.id).collect();
        model.ask_defaults();
        model.set_defaults_layers(false, true);
        let requests = model.confirm_ok(&mut tags);
        assert_eq!(requests.len(), 1);
        assert_eq!(
            requests[0].1,
            Request::User(UserRequest::Delete {
                bbr: false,
                flash: true,
                keys: all.clone()
            })
        );
        let bytes = request_frame(&requests[0].1).unwrap().to_bytes();
        assert_eq!(bytes[..10], DELETE_FLASH_HEAD);
        assert_eq!(bytes.len(), 6 + 168 + 2);
        let effect = model
            .on_report(
                &mut tags,
                &report(requests[0].0, RequestOutcome::Ack(AckOutcome::Acked), false),
            )
            .unwrap();
        assert_eq!(
            effect
                .follow_up
                .iter()
                .map(|(_, r)| r.clone())
                .collect::<Vec<_>>(),
            [Request::Read(ReadRequest {
                layer: Layer::Flash,
                keys: all
            })]
        );
    }

    #[test]
    fn the_confirm_text_names_layers_items_and_values() {
        let items = vec![
            (keys::NAVSPG_DYNMODEL.id, raw(&keys::NAVSPG_DYNMODEL, 2)),
            (keys::RATE_MEAS.id, raw(&keys::RATE_MEAS, 200)),
        ];
        let both = Confirm::Write {
            also_bbr: true,
            also_flash: true,
            items: items.clone(),
        };
        assert_eq!(
            confirm_text(&both),
            "Write 2 items to RAM, BBR and Flash: CFG-NAVSPG-DYNMODEL = STAT (2), CFG-RATE-MEAS = 0.2 s."
        );
        let bbr = Confirm::Write {
            also_bbr: true,
            also_flash: false,
            items: items[..1].to_vec(),
        };
        assert_eq!(
            confirm_text(&bbr),
            "Write 1 item to RAM and BBR: CFG-NAVSPG-DYNMODEL = STAT (2)."
        );
    }

    /// Reports the write with the tag as acknowledged (or as `outcome`) and returns the
    /// read-backs that follow.
    fn answer_write(
        model: &mut ConfigModel,
        tags: &mut TagIssuer,
        tag: Tag,
        outcome: AckOutcome,
        uncertain: bool,
    ) -> Vec<(Tag, Request)> {
        let report = report(tag, RequestOutcome::Ack(outcome), uncertain);
        model.on_report(tags, &report).unwrap().follow_up
    }

    fn status_of(model: &ConfigModel) -> ItemStatus {
        model.item_status(keys::NAVSPG_DYNMODEL.id).unwrap()
    }

    #[test]
    fn state_pending_at_the_queue() {
        let (model, _tags, _requests) = write_dynmodel(false, false);
        assert_eq!(status_of(&model).state, ItemState::Pending);
        assert_eq!(status_of(&model).text(), "pending");
    }

    #[test]
    fn state_acknowledged_then_one_read_back_per_written_layer() {
        let (mut model, mut tags, requests) = write_dynmodel(true, false);
        let reads = answer_write(
            &mut model,
            &mut tags,
            requests[0].0,
            AckOutcome::Acked,
            false,
        );
        assert_eq!(status_of(&model).state, ItemState::Acknowledged);
        let shown: Vec<(u8, Vec<KeyId>)> = reads
            .iter()
            .map(|(_, request)| match request {
                Request::Read(read) => (read.layer.value(), read.keys.clone()),
                other => panic!("not a poll: {other:?}"),
            })
            .collect();
        assert_eq!(
            shown,
            [
                (0, vec![keys::NAVSPG_DYNMODEL.id]),
                (1, vec![keys::NAVSPG_DYNMODEL.id])
            ]
        );
    }

    #[test]
    fn state_confirmed_when_every_read_back_holds_the_value() {
        let (mut model, mut tags, requests) = write_dynmodel(true, false);
        let reads = answer_write(
            &mut model,
            &mut tags,
            requests[0].0,
            AckOutcome::Acked,
            false,
        );
        let written = vec![(keys::NAVSPG_DYNMODEL.id, raw(&keys::NAVSPG_DYNMODEL, 2))];
        model.on_report(
            &mut tags,
            &report(reads[0].0, answer(Layer::Ram, written.clone()), false),
        );
        assert_eq!(
            status_of(&model).state,
            ItemState::Acknowledged,
            "one layer is not enough"
        );
        model.on_report(
            &mut tags,
            &report(reads[1].0, answer(Layer::Bbr, written), false),
        );
        assert_eq!(status_of(&model).state, ItemState::Confirmed);
        assert_eq!(status_of(&model).text(), "confirmed");
        // The RAM column follows the read-back.
        assert_eq!(model.cell_text(Layer::Ram, &keys::NAVSPG_DYNMODEL), "STAT");
        assert!(!model.busy());
    }

    #[test]
    fn state_differs_names_the_layer_and_the_value_that_it_holds() {
        let (mut model, mut tags, requests) = write_dynmodel(true, false);
        let reads = answer_write(
            &mut model,
            &mut tags,
            requests[0].0,
            AckOutcome::Acked,
            false,
        );
        let written = vec![(keys::NAVSPG_DYNMODEL.id, raw(&keys::NAVSPG_DYNMODEL, 2))];
        model.on_report(
            &mut tags,
            &report(reads[0].0, answer(Layer::Ram, written), false),
        );
        let other = vec![(keys::NAVSPG_DYNMODEL.id, raw(&keys::NAVSPG_DYNMODEL, 6))];
        model.on_report(
            &mut tags,
            &report(reads[1].0, answer(Layer::Bbr, other), false),
        );
        assert_eq!(
            status_of(&model).state,
            ItemState::Differs {
                layer: Layer::Bbr,
                read: "AIR1".to_owned()
            }
        );
        assert_eq!(status_of(&model).text(), "differs: BBR holds AIR1");
    }

    #[test]
    fn state_differs_with_not_set_when_the_key_is_missing_in_the_answer() {
        let (mut model, mut tags, requests) = write_dynmodel(false, false);
        let reads = answer_write(
            &mut model,
            &mut tags,
            requests[0].0,
            AckOutcome::Acked,
            false,
        );
        model.on_report(
            &mut tags,
            &report(reads[0].0, answer(Layer::Ram, vec![]), false),
        );
        assert_eq!(
            status_of(&model).state,
            ItemState::Differs {
                layer: Layer::Ram,
                read: "not set".to_owned()
            }
        );
    }

    #[test]
    fn state_rejected_is_final_and_starts_no_read_back() {
        let (mut model, mut tags, requests) = write_dynmodel(true, false);
        let reads = answer_write(
            &mut model,
            &mut tags,
            requests[0].0,
            AckOutcome::Rejected,
            false,
        );
        assert!(reads.is_empty());
        assert_eq!(status_of(&model).state, ItemState::Rejected);
        assert_eq!(status_of(&model).text(), "rejected");
        assert!(!model.busy());
    }

    #[test]
    fn a_rejected_list_marks_every_item_of_the_list() {
        let (mut model, mut tags) = loaded();
        model.set_named(keys::NAVSPG_DYNMODEL.id, 2).unwrap();
        model.set_number(keys::RATE_MEAS.id, 0.2).unwrap();
        let requests = model.press_write(&mut tags);
        assert_eq!(requests.len(), 1, "one list");
        answer_write(
            &mut model,
            &mut tags,
            requests[0].0,
            AckOutcome::Rejected,
            false,
        );
        for id in [keys::NAVSPG_DYNMODEL.id, keys::RATE_MEAS.id] {
            assert_eq!(model.item_status(id).unwrap().state, ItemState::Rejected);
        }
        // An item that was not in the write has no state.
        assert_eq!(model.item_status(keys::NAVSPG_FIXMODE.id), None);
    }

    #[test]
    fn no_answer_runs_the_read_back_and_it_decides() {
        let (mut model, mut tags, requests) = write_dynmodel(false, false);
        let reads = answer_write(
            &mut model,
            &mut tags,
            requests[0].0,
            AckOutcome::NoAnswer,
            false,
        );
        assert_eq!(reads.len(), 1);
        assert_eq!(status_of(&model).state, ItemState::NoAnswer);
        assert_eq!(status_of(&model).text(), "no answer");
        let written = vec![(keys::NAVSPG_DYNMODEL.id, raw(&keys::NAVSPG_DYNMODEL, 2))];
        model.on_report(
            &mut tags,
            &report(reads[0].0, answer(Layer::Ram, written), false),
        );
        let status = status_of(&model);
        assert_eq!(status.state, ItemState::Confirmed);
        assert_eq!(status.text(), "confirmed; no answer");
    }

    #[test]
    fn an_uncertain_rejection_runs_the_read_back_and_adds_the_clause() {
        let (mut model, mut tags, requests) = write_dynmodel(false, false);
        let reads = answer_write(
            &mut model,
            &mut tags,
            requests[0].0,
            AckOutcome::Rejected,
            true,
        );
        assert_eq!(reads.len(), 1, "an uncertain rejection is not final");
        assert_eq!(status_of(&model).state, ItemState::Rejected);
        assert_eq!(
            status_of(&model).text(),
            format!("rejected, not certain{CLAUSE}")
        );
        let written = vec![(keys::NAVSPG_DYNMODEL.id, raw(&keys::NAVSPG_DYNMODEL, 2))];
        model.on_report(
            &mut tags,
            &report(reads[0].0, answer(Layer::Ram, written), false),
        );
        assert_eq!(status_of(&model).state, ItemState::Confirmed);
        assert_eq!(
            status_of(&model).text(),
            format!("confirmed; rejected, not certain{CLAUSE}")
        );
    }

    #[test]
    fn an_uncertain_ack_adds_the_clause() {
        let (mut model, mut tags, requests) = write_dynmodel(false, false);
        answer_write(
            &mut model,
            &mut tags,
            requests[0].0,
            AckOutcome::Acked,
            true,
        );
        assert_eq!(status_of(&model).text(), format!("acknowledged{CLAUSE}"));
    }

    #[test]
    fn a_failed_read_back_keeps_the_answer_state_and_says_so() {
        for failure in [
            read_end(AckOutcome::Rejected),
            read_end(AckOutcome::NoAnswer),
            read_end(AckOutcome::Acked),
        ] {
            let (mut model, mut tags, requests) = write_dynmodel(false, false);
            let reads = answer_write(
                &mut model,
                &mut tags,
                requests[0].0,
                AckOutcome::Acked,
                false,
            );
            model.on_report(&mut tags, &report(reads[0].0, failure.clone(), false));
            let status = status_of(&model);
            assert_eq!(status.state, ItemState::Acknowledged, "{failure:?}");
            assert_eq!(status.text(), "acknowledged; read-back failed");
        }
    }

    /// The text of a write or a delete that has no answer at the disconnect, by hand.
    const INTERRUPTED: &str = "disconnected before the answer: the receiver may hold the change; read all layers after the next connect";

    // B2: a write or a delete may have been written already, so it never says "not
    // sent" at a disconnect; a read, which changes nothing, does.
    #[test]
    fn a_disconnect_gives_not_sent_to_a_read_and_the_interrupted_text_to_a_write() {
        let (mut model, mut tags, _requests) = write_dynmodel(false, false);
        assert!(model.busy());
        model.on_disconnect(&mut tags);
        let status = status_of(&model);
        assert_eq!(status.state, ItemState::Interrupted);
        assert_eq!(status.text(), INTERRUPTED);
        assert!(!model.busy());
        // A column that was being read says so too.
        let mut model = ConfigModel::new();
        let mut tags = TagIssuer::default();
        model.press_read(&mut tags);
        model.on_disconnect(&mut tags);
        assert_eq!(
            model.cell_text(Layer::Flash, &keys::RATE_MEAS),
            "not sent: disconnected"
        );
    }

    // M2: a write whose frame was written (Flash, after the OK) has no answer when the
    // connection ends. Nothing says "not sent".
    #[test]
    fn a_write_that_was_written_and_has_no_answer_at_the_disconnect_says_so() {
        let (mut model, mut tags, _) = write_dynmodel(false, true);
        let built = model.confirm_ok(&mut tags);
        assert_eq!(built.len(), 1);
        model.on_disconnect(&mut tags);
        let text = status_of(&model).text();
        assert_eq!(text, INTERRUPTED);
        assert!(!text.contains("not sent"));
        // A write that was acknowledged keeps "acknowledged": its read-backs end as
        // not sent, which says "read-back failed".
        let (mut model, mut tags, requests) = write_dynmodel(true, false);
        answer_write(
            &mut model,
            &mut tags,
            requests[0].0,
            AckOutcome::Acked,
            false,
        );
        model.on_disconnect(&mut tags);
        let text = status_of(&model).text();
        assert_eq!(text, "acknowledged; read-back failed");
        // A delete that has no answer: the note says the same.
        let (mut model, mut tags) = loaded();
        model.ask_defaults();
        model.set_defaults_layers(false, true);
        model.confirm_ok(&mut tags);
        model.on_disconnect(&mut tags);
        assert_eq!(model.note(), format!("Delete from Flash: {INTERRUPTED}"));
        assert!(!model.note().contains("not sent"));
        assert!(!model.busy());
    }

    // B1/M1: the write was acknowledged with certainty, the read-back report is not
    // certain: the clause shows on the item and on the RAM column.
    #[test]
    fn an_uncertain_read_back_shows_the_clause_on_the_item_and_on_the_ram_column() {
        let (mut model, mut tags, requests) = write_dynmodel(true, false);
        let reads = answer_write(
            &mut model,
            &mut tags,
            requests[0].0,
            AckOutcome::Acked,
            false,
        );
        let written = vec![(keys::NAVSPG_DYNMODEL.id, raw(&keys::NAVSPG_DYNMODEL, 2))];
        assert_eq!(model.column_note(Layer::Ram), None);
        model.on_report(
            &mut tags,
            &report(reads[0].0, answer(Layer::Ram, written.clone()), true),
        );
        assert_eq!(model.column_note(Layer::Ram), Some(CLAUSE));
        // The BBR read-back is certain, yet the item rests on an uncertain report.
        model.on_report(
            &mut tags,
            &report(reads[1].0, answer(Layer::Bbr, written), false),
        );
        let status = status_of(&model);
        assert_eq!(status.state, ItemState::Confirmed);
        assert_eq!(status.text(), format!("confirmed{CLAUSE}"));
        // A certain read-back stays without the clause.
        let (mut model, mut tags, requests) = write_dynmodel(false, false);
        let reads = answer_write(
            &mut model,
            &mut tags,
            requests[0].0,
            AckOutcome::Acked,
            false,
        );
        let written = vec![(keys::NAVSPG_DYNMODEL.id, raw(&keys::NAVSPG_DYNMODEL, 2))];
        model.on_report(
            &mut tags,
            &report(reads[0].0, answer(Layer::Ram, written), false),
        );
        assert_eq!(status_of(&model).text(), "confirmed");
        assert_eq!(model.column_note(Layer::Ram), None);
    }

    // N3: the choices of BBR and Flash are off after every press of Write.
    #[test]
    fn the_choices_are_off_after_every_press_of_write_also_when_nothing_is_written() {
        let (mut model, mut tags) = loaded();
        model.choose_bbr(true);
        model.choose_flash(true);
        assert!(model.press_write(&mut tags).is_empty());
        assert_eq!(model.note(), "No changes");
        assert_eq!(model.chosen_layers(), (false, false));
        // A cancelled dialog turns them off too.
        let (mut model, _tags, _) = write_dynmodel(true, true);
        assert!(model.confirm().is_some());
        model.confirm_cancel();
        assert_eq!(model.chosen_layers(), (false, false));
        // And a press while a request is open.
        let (mut model, mut tags, _) = write_dynmodel(false, false);
        model.choose_bbr(true);
        assert!(model.press_write(&mut tags).is_empty());
        assert!(model.note().starts_with("Wait"));
        assert_eq!(model.chosen_layers(), (false, false));
    }

    #[test]
    fn a_write_that_could_not_be_made_is_not_sent() {
        let (mut model, mut tags, requests) = write_dynmodel(false, false);
        let outcome = RequestOutcome::NotSent("more than 64 items".to_owned());
        let effect = model
            .on_report(&mut tags, &report(requests[0].0, outcome, false))
            .unwrap();
        assert!(effect.follow_up.is_empty());
        assert_eq!(status_of(&model).text(), "not sent: more than 64 items");
    }

    #[test]
    fn a_new_write_waits_while_a_request_has_no_report() {
        let (mut model, mut tags, _requests) = write_dynmodel(false, false);
        model.set_number(keys::RATE_MEAS.id, 0.2).unwrap();
        assert!(model.press_write(&mut tags).is_empty());
        assert!(model.note().starts_with("Wait"));
    }

    // ---- defaults and resets -----------------------------------------------------------

    #[test]
    fn back_to_defaults_with_no_layer_builds_nothing() {
        let (mut model, mut tags) = loaded();
        model.ask_defaults();
        assert_eq!(
            model.confirm(),
            Some(&Confirm::Defaults {
                bbr: false,
                flash: false
            })
        );
        assert!(!model.confirm_ready());
        assert!(model.confirm_ok(&mut tags).is_empty());
        assert!(model.confirm().is_some(), "the dialog stays open");
        assert!(confirm_text(model.confirm().unwrap()).starts_with("Choose BBR, Flash or both."));
    }

    #[test]
    fn back_to_defaults_builds_one_delete_per_layer_with_all_keys_and_then_reads_it() {
        let (mut model, mut tags) = loaded();
        let all: Vec<KeyId> = keys::ALL.iter().map(|info| info.id).collect();
        assert_eq!(all.len(), 41);
        model.ask_defaults();
        model.set_defaults_layers(true, false);
        let requests = model.confirm_ok(&mut tags);
        assert_eq!(requests.len(), 1);
        assert_eq!(
            requests[0].1,
            Request::User(UserRequest::Delete {
                bbr: true,
                flash: false,
                keys: all.clone()
            })
        );
        // The delete is acknowledged: a poll of that layer with all keys follows.
        let effect = model
            .on_report(
                &mut tags,
                &report(requests[0].0, RequestOutcome::Ack(AckOutcome::Acked), false),
            )
            .unwrap();
        assert_eq!(effect.follow_up.len(), 1);
        assert_eq!(
            effect.follow_up[0].1,
            Request::Read(ReadRequest {
                layer: Layer::Bbr,
                keys: all.clone()
            })
        );
        assert!(model.restart_hint());
        assert!(model.note().contains("after a restart"));
        // The read shows every key as not set (3.10.24).
        model.on_report(
            &mut tags,
            &report(effect.follow_up[0].0, answer(Layer::Bbr, vec![]), false),
        );
        assert_eq!(model.cell_text(Layer::Bbr, &keys::RATE_MEAS), "not set");
    }

    #[test]
    fn back_to_defaults_for_bbr_and_flash_builds_two_deletes() {
        let (mut model, mut tags) = loaded();
        model.ask_defaults();
        model.set_defaults_layers(true, true);
        let requests = model.confirm_ok(&mut tags);
        let layers: Vec<(bool, bool)> = requests
            .iter()
            .map(|(_, request)| match request {
                Request::User(UserRequest::Delete { bbr, flash, keys }) => {
                    assert_eq!(keys.len(), 41);
                    (*bbr, *flash)
                }
                other => panic!("not a delete: {other:?}"),
            })
            .collect();
        assert_eq!(layers, [(true, false), (false, true)]);
    }

    #[test]
    fn a_rejected_delete_starts_no_read_and_says_so() {
        let (mut model, mut tags) = loaded();
        model.ask_defaults();
        model.set_defaults_layers(false, true);
        let requests = model.confirm_ok(&mut tags);
        let effect = model
            .on_report(
                &mut tags,
                &report(
                    requests[0].0,
                    RequestOutcome::Ack(AckOutcome::Rejected),
                    false,
                ),
            )
            .unwrap();
        assert!(effect.follow_up.is_empty());
        assert_eq!(model.note(), "Delete from Flash rejected by the receiver");
        assert!(!model.restart_hint());
    }

    // N1/M5: a delete with no answer or with an uncertain rejection is read back; a
    // delete that was not sent, or a certain rejection, is not.
    #[test]
    fn the_delete_notes_and_follow_ups_after_every_end() {
        let all: Vec<KeyId> = keys::ALL.iter().map(|info| info.id).collect();
        let ack = |outcome| RequestOutcome::Ack(outcome);
        let cases: Vec<(RequestOutcome, bool, String, bool)> = vec![
            (
                ack(AckOutcome::NoAnswer),
                false,
                "Delete from BBR: no answer from the receiver".to_owned(),
                true,
            ),
            (
                RequestOutcome::NotSent("gone".to_owned()),
                false,
                "Delete from BBR was not sent: gone".to_owned(),
                false,
            ),
            (
                ack(AckOutcome::Rejected),
                true,
                format!("Delete from BBR: rejected, not certain{CLAUSE}"),
                true,
            ),
            (
                ack(AckOutcome::Rejected),
                false,
                "Delete from BBR rejected by the receiver".to_owned(),
                false,
            ),
            (
                ack(AckOutcome::Acked),
                true,
                format!("Delete from BBR acknowledged. The defaults act after a restart.{CLAUSE}"),
                true,
            ),
        ];
        for (outcome, uncertain, note, reads) in cases {
            let (mut model, mut tags) = loaded();
            model.ask_defaults();
            model.set_defaults_layers(true, false);
            let requests = model.confirm_ok(&mut tags);
            let effect = model
                .on_report(
                    &mut tags,
                    &report(requests[0].0, outcome.clone(), uncertain),
                )
                .unwrap();
            assert_eq!(model.note(), note, "{outcome:?} {uncertain}");
            if reads {
                assert_eq!(
                    effect
                        .follow_up
                        .iter()
                        .map(|(_, r)| r.clone())
                        .collect::<Vec<_>>(),
                    vec![Request::Read(ReadRequest {
                        layer: Layer::Bbr,
                        keys: all.clone()
                    })],
                    "{outcome:?} {uncertain}"
                );
            } else {
                assert!(effect.follow_up.is_empty(), "{outcome:?} {uncertain}");
            }
        }
    }

    #[test]
    fn the_confirm_text_of_a_delete_names_the_layers_and_the_keys() {
        let text = confirm_text(&Confirm::Defaults {
            bbr: true,
            flash: false,
        });
        assert!(
            text.starts_with("Delete 41 items from BBR: CFG-RATE-MEAS, CFG-RATE-NAV, "),
            "{text}"
        );
        assert!(
            text.ends_with("CFG-TMODE-MODE, CFG-ITFM-ENABLE. The defaults act after a restart."),
            "{text}"
        );
        let text = confirm_text(&Confirm::Defaults {
            bbr: true,
            flash: true,
        });
        assert!(
            text.starts_with("Delete 41 items from BBR and Flash: "),
            "{text}"
        );
    }

    #[test]
    fn a_reset_is_built_only_by_the_confirm_and_has_the_hand_written_bytes() {
        for (kind, bytes) in RESET_BYTES {
            let (mut model, mut tags) = loaded();
            model.ask_reset(kind);
            assert_eq!(model.confirm(), Some(&Confirm::Reset(kind)));
            let requests = model.confirm_ok(&mut tags);
            assert_eq!(requests.len(), 1, "{kind:?}");
            assert_eq!(requests[0].1, Request::User(UserRequest::Reset(kind)));
            assert_eq!(request_frame(&requests[0].1).unwrap().to_bytes(), bytes);
            // A second OK builds nothing: the dialog is closed.
            assert!(model.confirm_ok(&mut tags).is_empty());
            // The report `Sent` ends it.
            let effect = model
                .on_report(
                    &mut tags,
                    &report(requests[0].0, RequestOutcome::Sent, false),
                )
                .unwrap();
            assert!(effect.follow_up.is_empty());
            assert!(model.note().ends_with("was sent"), "{}", model.note());
        }
    }

    #[test]
    fn a_cancelled_reset_builds_nothing() {
        let (mut model, mut tags) = loaded();
        model.ask_reset(ResetKind::Cold);
        model.confirm_cancel();
        assert!(model.confirm_ok(&mut tags).is_empty());
    }

    #[test]
    fn the_reset_confirm_texts_name_the_mask_and_the_mode() {
        assert_eq!(
            confirm_text(&Confirm::Reset(ResetKind::Restart)),
            "Restart the receiver: navBbrMask 0x0000, resetMode 0x01. The port closes. Values only in RAM are lost. Connect again after the restart."
        );
        assert_eq!(
            confirm_text(&Confirm::Reset(ResetKind::Hot)),
            "Hot start of the GNSS part: navBbrMask 0x0000, resetMode 0x02. The port may close; this is not checked yet."
        );
        assert_eq!(
            confirm_text(&Confirm::Reset(ResetKind::Warm)),
            "Warm start of the GNSS part: navBbrMask 0x0001, resetMode 0x02. The port may close; this is not checked yet."
        );
        assert_eq!(
            confirm_text(&Confirm::Reset(ResetKind::Cold)),
            "Cold start of the GNSS part: navBbrMask 0xffff, resetMode 0x02. The port may close; this is not checked yet."
        );
    }

    // ---- presets ---------------------------------------------------------------------

    fn preset_edits(model: &ConfigModel) -> Vec<(KeyId, RawValue)> {
        keys::ALL
            .iter()
            .filter_map(|info| Some((info.id, *model.edited.get(&info.id)?)))
            .collect()
    }

    fn one(info: &KeyInfo) -> (KeyId, RawValue) {
        (info.id, raw(info, 1))
    }

    #[test]
    fn a_preset_is_not_active_before_a_ram_read() {
        let mut model = ConfigModel::new();
        for preset in Preset::ALL {
            assert!(!model.preset_active(preset));
            assert_eq!(
                model.inactive_reason(preset),
                Some("Press Read all layers first: a preset needs the RAM values.")
            );
            assert_eq!(model.apply_preset(preset), 0);
        }
        assert!(preset_edits(&model).is_empty());
    }

    #[test]
    fn p1_sets_the_six_gui_messages() {
        let (mut model, _) = loaded();
        assert_eq!(model.apply_preset(Preset::GuiMessages), 6);
        // CFG-MSGOUT-UBX_NAV_PVT_USB, _NAV_HPPOSLLH_USB, _NAV_DOP_USB, _NAV_SAT_USB,
        // _NAV_SIG_USB, _MON_RF_USB, each 1 (6.9.11).
        let expected = vec![
            one(&keys::MSGOUT_UBX_NAV_PVT_USB),
            one(&keys::MSGOUT_UBX_NAV_HPPOSLLH_USB),
            one(&keys::MSGOUT_UBX_NAV_DOP_USB),
            one(&keys::MSGOUT_UBX_NAV_SAT_USB),
            one(&keys::MSGOUT_UBX_NAV_SIG_USB),
            one(&keys::MSGOUT_UBX_MON_RF_USB),
        ];
        assert_eq!(preset_edits(&model), expected);
    }

    #[test]
    fn p2_sets_the_two_raw_messages() {
        let (mut model, _) = loaded();
        assert_eq!(model.apply_preset(Preset::RawForRecording), 2);
        let expected = vec![
            one(&keys::MSGOUT_UBX_RXM_SFRBX_USB),
            one(&keys::MSGOUT_UBX_RXM_RAWX_USB),
        ];
        let mut edits = preset_edits(&model);
        let mut expected_sorted = expected;
        edits.sort_by_key(|(id, _)| id.value());
        expected_sorted.sort_by_key(|(id, _)| id.value());
        assert_eq!(edits, expected_sorted);
    }

    #[test]
    fn p3_turns_nmea_off_on_usb() {
        let (mut model, _) = loaded();
        assert_eq!(model.apply_preset(Preset::NoNmeaOnUsb), 1);
        assert_eq!(
            preset_edits(&model),
            vec![(keys::USBOUTPROT_NMEA.id, raw(&keys::USBOUTPROT_NMEA, 0))]
        );
    }

    #[test]
    fn p4_is_inactive_without_the_connect_read_and_uses_its_values() {
        let (mut model, mut tags) = loaded();
        assert!(!model.preset_active(Preset::MessagesBeforeConnect));
        assert_eq!(model.apply_preset(Preset::MessagesBeforeConnect), 0);
        // The read at connect: eight values, the first of the GUI set is 5, the RAWX is 7.
        let eight: Vec<KeyInfo> = GUI_MESSAGE_ITEMS
            .iter()
            .chain(RAW_MESSAGE_ITEMS.iter())
            .copied()
            .collect();
        let tag = tags.issue();
        model.expect_connect_read(tag, eight.iter().map(|i| i.id).collect());
        let items: Vec<(KeyId, RawValue)> = eight
            .iter()
            .enumerate()
            .map(|(n, info)| (info.id, raw(info, n as u64 + 3)))
            .collect();
        model.on_report(
            &mut tags,
            &report(tag, answer(Layer::Ram, items.clone()), false),
        );
        assert!(model.preset_active(Preset::MessagesBeforeConnect));
        assert_eq!(model.apply_preset(Preset::MessagesBeforeConnect), 8);
        assert_eq!(preset_edits(&model).len(), 8);
        for (id, value) in items {
            assert_eq!(model.edited.get(&id), Some(&value));
        }
    }

    #[test]
    fn p4_stays_inactive_when_the_connect_read_failed_or_lacks_a_key() {
        for outcome in [
            read_end(AckOutcome::NoAnswer),
            read_end(AckOutcome::Rejected),
            answer(Layer::Ram, vec![one(&keys::MSGOUT_UBX_NAV_PVT_USB)]),
        ] {
            let (mut model, mut tags) = loaded();
            let tag = tags.issue();
            let eight: Vec<KeyId> = GUI_MESSAGE_ITEMS
                .iter()
                .chain(RAW_MESSAGE_ITEMS.iter())
                .map(|info| info.id)
                .collect();
            model.expect_connect_read(tag, eight);
            model.on_report(&mut tags, &report(tag, outcome, false));
            assert!(!model.preset_active(Preset::MessagesBeforeConnect));
            assert_eq!(
                model.inactive_reason(Preset::MessagesBeforeConnect),
                Some(
                    "The read at connect did not give all eight message outputs, so their old values are not known."
                )
            );
            // The other presets are not touched by it.
            assert_eq!(model.inactive_reason(Preset::GuiMessages), None);
        }
    }

    #[test]
    fn p5_sets_the_time_mode_to_disabled_although_it_is_not_editable() {
        let (mut model, _) = loaded();
        assert!(!model.is_editable(keys::TMODE_MODE.id));
        assert_eq!(model.apply_preset(Preset::TimeModeOff), 1);
        assert_eq!(
            preset_edits(&model),
            vec![(keys::TMODE_MODE.id, raw(&keys::TMODE_MODE, 0))]
        );
        assert_eq!(
            model.changes(),
            vec![(keys::TMODE_MODE.id, raw(&keys::TMODE_MODE, 0))]
        );
    }

    #[test]
    fn a_preset_sets_only_editable_items() {
        // RAM holds nothing for the message outputs: P1 sets none of them.
        let mut model = ConfigModel::new();
        let mut tags = TagIssuer::default();
        for (tag, request) in model.press_read(&mut tags) {
            let Request::Read(read) = request else {
                panic!("poll")
            };
            let items = if read.layer == Layer::Ram {
                ram_fixture()
                    .into_iter()
                    .filter(|(id, _)| Group::of(*id) != Some(Group::MessageOutput))
                    .collect()
            } else {
                Vec::new()
            };
            model.on_report(&mut tags, &report(tag, answer(read.layer, items), false));
        }
        assert!(model.has_ram_read());
        assert_eq!(model.apply_preset(Preset::GuiMessages), 0);
        assert!(preset_edits(&model).is_empty());
    }

    #[test]
    fn a_preset_then_write_sends_the_time_mode_bytes_of_the_record() {
        let (mut model, mut tags) = loaded();
        model.apply_preset(Preset::TimeModeOff);
        let requests = model.press_write(&mut tags);
        assert_eq!(requests.len(), 1);
        assert_eq!(
            request_frame(&requests[0].1).unwrap().to_bytes(),
            WRITE_RAM_TMODE_BYTES
        );
    }

    // ---- S4 --------------------------------------------------------------------------

    fn is_user(request: &Request) -> bool {
        matches!(request, Request::User(_))
    }

    // S4 (RR-25, D7 and rule 1): the model builds a request of a user action only for
    // the button Write (RAM and BBR) and the OK of a dialog. Every other path gives
    // polls only: a report of any kind, and the end of the connection, for every kind
    // of open job.

    /// The kinds of open jobs that the test opens, in the order of `open_job`.
    const S4_KINDS: [&str; 7] = [
        "column read",
        "write",
        "read-back",
        "delete",
        "read after a delete",
        "reset",
        "connect read",
    ];

    /// The user requests that the buttons of each kind build while the job is opened:
    /// the Write button, the OK of the defaults dialog (two layers) and the OK of the
    /// reset dialog.
    const S4_USER_REQUESTS: [usize; 7] = [0, 1, 1, 2, 2, 1, 0];

    /// The nine ends of a request that a report can carry.
    fn all_outcomes() -> [RequestOutcome; 9] {
        [
            RequestOutcome::Sent,
            RequestOutcome::Ack(AckOutcome::Acked),
            RequestOutcome::Ack(AckOutcome::Rejected),
            RequestOutcome::Ack(AckOutcome::NoAnswer),
            read_end(AckOutcome::Acked),
            read_end(AckOutcome::Rejected),
            read_end(AckOutcome::NoAnswer),
            RequestOutcome::NotSent("x".to_owned()),
            answer(Layer::Ram, ram_fixture()),
        ]
    }

    /// A model with a job of the kind `kind` open, every request built to open it, and
    /// the tags that have no report yet.
    fn open_job(kind: usize) -> (ConfigModel, TagIssuer, Vec<(Tag, Request)>, Vec<Tag>) {
        let (mut model, mut tags) = loaded();
        let mut built: Vec<(Tag, Request)>;
        let mut open: Vec<Tag>;
        match kind {
            0 => {
                built = model.press_read(&mut tags);
                open = built.iter().map(|(tag, _)| *tag).collect();
            }
            1 | 2 => {
                model.set_named(keys::NAVSPG_DYNMODEL.id, 2).unwrap();
                built = model.press_write(&mut tags);
                open = vec![built[0].0];
                if kind == 2 {
                    let reads =
                        answer_write(&mut model, &mut tags, open[0], AckOutcome::Acked, false);
                    open = reads.iter().map(|(tag, _)| *tag).collect();
                    built.extend(reads);
                }
            }
            3 | 4 => {
                model.ask_defaults();
                model.set_defaults_layers(true, true);
                built = model.confirm_ok(&mut tags);
                open = built.iter().map(|(tag, _)| *tag).collect();
                if kind == 4 {
                    let mut reads = Vec::new();
                    for tag in open {
                        let ack = report(tag, RequestOutcome::Ack(AckOutcome::Acked), false);
                        reads.extend(model.on_report(&mut tags, &ack).unwrap().follow_up);
                    }
                    open = reads.iter().map(|(tag, _)| *tag).collect();
                    built.extend(reads);
                }
            }
            5 => {
                model.ask_reset(ResetKind::Restart);
                built = model.confirm_ok(&mut tags);
                open = vec![built[0].0];
            }
            _ => {
                let tag = tags.issue();
                let eight: Vec<KeyId> = GUI_MESSAGE_ITEMS
                    .iter()
                    .chain(RAW_MESSAGE_ITEMS.iter())
                    .map(|info| info.id)
                    .collect();
                model.expect_connect_read(tag, eight);
                built = Vec::new();
                open = vec![tag];
            }
        }
        (model, tags, built, open)
    }

    /// Gives every tag a report of `outcome` and returns the requests that follow, as
    /// pairs of tag and request.
    fn feed(
        model: &mut ConfigModel,
        tags: &mut TagIssuer,
        open: &[Tag],
        outcome: &RequestOutcome,
        uncertain: bool,
        fed: &mut usize,
    ) -> Vec<(Tag, Request)> {
        let mut follow_up = Vec::new();
        for tag in open {
            *fed += 1;
            let effect = model
                .on_report(tags, &report(*tag, outcome.clone(), uncertain))
                .expect("the tag is open");
            follow_up.extend(effect.follow_up);
        }
        follow_up
    }

    #[test]
    fn s4_nothing_builds_a_user_request_except_the_write_button_and_the_confirm() {
        let outcomes = all_outcomes();
        assert_eq!(outcomes.len(), 9);
        let mut fed = 0;
        for (kind, name) in S4_KINDS.iter().enumerate() {
            // The setup: only the buttons build a user request, as many as expected.
            let (_, _, built, open) = open_job(kind);
            let users = built.iter().filter(|(_, request)| is_user(request)).count();
            assert_eq!(users, S4_USER_REQUESTS[kind], "setup of {name}");
            assert!(!open.is_empty(), "{name}");
            // The full product: two reports in a row, each of the 9 ends with
            // `uncertain` true and false. The follow-ups of each are polls only.
            for first in &outcomes {
                for first_uncertain in [false, true] {
                    for second in &outcomes {
                        for second_uncertain in [false, true] {
                            let (mut model, mut tags, _, open) = open_job(kind);
                            let step1 = feed(
                                &mut model,
                                &mut tags,
                                &open,
                                first,
                                first_uncertain,
                                &mut fed,
                            );
                            let again: Vec<Tag> = step1.iter().map(|(tag, _)| *tag).collect();
                            let step2 = feed(
                                &mut model,
                                &mut tags,
                                &again,
                                second,
                                second_uncertain,
                                &mut fed,
                            );
                            for (_, request) in step1.iter().chain(step2.iter()) {
                                assert!(
                                    matches!(request, Request::Read(_)),
                                    "{name}: {first:?} {first_uncertain} then {second:?}: {request:?}"
                                );
                            }
                        }
                    }
                }
            }
            // The end of the connection with the job open builds nothing and leaves no
            // job open.
            let (mut model, mut tags, _, _) = open_job(kind);
            model.on_disconnect(&mut tags);
            assert!(!model.busy(), "{name}");
        }
        // 7 kinds, 18 first reports, and the second reports of the follow-ups. The
        // count proves that the loops ran.
        assert!(fed >= S4_KINDS.len() * 18, "{fed}");
    }

    #[test]
    fn s4_a_disconnect_with_jobs_of_every_kind_open_builds_nothing() {
        // The buttons do not allow a write and a delete together, so three models hold
        // the kinds that can be open at one time.
        let (mut model, mut tags) = loaded();
        model.set_named(keys::NAVSPG_DYNMODEL.id, 2).unwrap();
        let mut built = model.press_write(&mut tags);
        model.ask_reset(ResetKind::Hot);
        built.extend(model.confirm_ok(&mut tags));
        built.extend(model.press_read(&mut tags));
        let connect = tags.issue();
        model.expect_connect_read(connect, vec![keys::MSGOUT_UBX_NAV_PVT_USB.id]);
        assert_eq!(built.iter().filter(|(_, r)| is_user(r)).count(), 2);
        model.on_disconnect(&mut tags);
        assert!(!model.busy());
        assert_eq!(status_of(&model).state, ItemState::Interrupted);

        let (mut model, mut tags) = loaded();
        model.ask_defaults();
        model.set_defaults_layers(true, true);
        let deletes = model.confirm_ok(&mut tags);
        assert_eq!(deletes.len(), 2);
        let _ = model.press_read(&mut tags);
        model.on_disconnect(&mut tags);
        assert!(!model.busy());
        assert!(model.note().contains("may hold the change"));

        // Read-backs and a reset open at the same time.
        let (mut model, mut tags) = loaded();
        model.set_named(keys::NAVSPG_DYNMODEL.id, 2).unwrap();
        model.choose_bbr(true);
        let write = model.press_write(&mut tags);
        let reads = answer_write(&mut model, &mut tags, write[0].0, AckOutcome::Acked, false);
        assert_eq!(reads.len(), 2);
        model.on_disconnect(&mut tags);
        assert!(!model.busy());
        let status = status_of(&model);
        assert_eq!(status.state, ItemState::Acknowledged);
        assert!(!status.text().contains("not sent"));
    }

    // Edits and presets return counts and results, never a request. The dialogs open
    // and are cancelled without a request.
    #[test]
    fn s4_edits_presets_and_dialogs_build_no_request() {
        let (mut model, mut tags) = loaded();
        for preset in Preset::ALL {
            model.apply_preset(preset);
        }
        for info in keys::ALL {
            let _ = model.set_bool(info.id, true);
            let _ = model.set_named(info.id, 1);
            let _ = model.set_number(info.id, 3.0);
        }
        model.ask_defaults();
        model.set_defaults_layers(true, true);
        model.ask_reset(ResetKind::Restart);
        model.confirm_cancel();
        assert!(model.confirm().is_none());
        assert!(!model.busy(), "nothing was built, so no job is open");
        assert!(model.confirm_ok(&mut tags).is_empty());
    }
}
