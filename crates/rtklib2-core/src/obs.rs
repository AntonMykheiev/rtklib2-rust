// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Observation records of one epoch.
//!
//! The C type `obsd_t` (`src/rtklib.h`) holds fixed arrays per frequency slot
//! (`P[NFREQ+NEXOBS]`). Here a satellite has a list of signals, each with its code,
//! and a value that is not in the file is `None`, not `0.0`. A reader keeps every
//! signal; the choice of a signal is made by the user of the data. There are two
//! rules. [`SatObs::best_pseudorange`] takes the best code of each satellite. The
//! [`CodeSelection`] of an epoch (C `set_index`) names one code for each system and
//! frequency index, and [`SatObs::pseudorange`] and [`SatObs::transmission_pseudorange`]
//! use it when the epoch has one ([`ObsEpoch::code_selection`]).

use crate::sat::{Satellite, System};
use crate::signal::Code;
use crate::time::Time;
use alloc::vec::Vec;

/// The number of systems that a [`CodeSelection`] holds (all of [`System`]). The test
/// `every_system_has_a_row_of_the_selection` checks that each system has a row below it.
const SELECTION_SYSTEMS: usize = 7;

/// The bits of the loss of lock indicator that a RINEX file gives to a slot. C: `&3`,
/// `src/rinex.c:834`.
const RINEX_LLI_MASK: u8 = 0x03;

/// For each system and frequency index, the one observation code whose values count as
/// the signal of that index.
///
/// C: the code of the slot. `set_index` (`src/rinex.c:990-1063`) gives the slot `i` of
/// each system to the code with the highest priority among the codes of the type list
/// that have the frequency index `i` (`src/rinex.c:1026-1032`; a code counts only with a
/// priority above 0, `:1028`). The first `NEXOBS` of the other codes with a priority go
/// to extra slots in list order (`NFREQ+i`, `for (i=0;i<NEXOBS;i++)`,
/// `src/rinex.c:1039-1048`); `NEXOBS` is 0 in `src/rtklib.h:164` and 3 in the reference
/// build. C `satposs` reads only the slots below `NFREQ` (`src/ephemeris.c:797`) and
/// `prange` only the slot 0 (`src/pntpos.c:118`) and, in the iono-free mode, the slot
/// `f2` (`P2=obs->P[f2];`, `:120`, needed at `:123`; `f2` is below `NFREQ`), so a
/// satellite that has a value only in a code that is not selected has no pseudorange at
/// that index. This type holds only the indexes 0 to 3, not the extra slots.
///
/// The RINEX reader of `rtklib2-formats` makes one selection for each epoch of a file
/// of a version later than 2.11, from the type list that is valid for that epoch (all
/// kinds of type count: pseudorange, phase, Doppler and strength). For a file of
/// version 2.11 or earlier C uses the per-satellite rule of [`SatObs::best_pseudorange`]
/// (`src/rinex.c:850`, `:858-910`), and the reader sets no selection.
///
/// A selection that selects nothing (`CodeSelection::default()`, `Some` in
/// [`ObsEpoch::code_selection`]) gives no pseudorange for any satellite.
///
/// What C does for a decoder of receiver data: it has no type list and no priority;
/// `decode_rxmrawx` puts each signal into a slot with `sig_idx` (`src/rcv/ublox.c:284-300`,
/// used at `:534-541`). `sig_idx` sends some codes to extra slots (GPS L2S, Galileo L1B
/// and L7I, QZSS L2S and L1Z, `:289`, `:292-293`, `:296-297`) and drops a code whose
/// index is 4 or more (`return (idx<NFREQ)?idx:-1;`, `:299`). Which codes a signal has
/// depends on the option `-MULTICODE` (`:433`, `:476-479`): without it
/// `ubx_sig_combined` gives one code for each frequency index. A user who wants the
/// best code of each satellite sets [`ObsEpoch::code_selection`] to `None`.
///
/// The selection covers the frequency indexes 0 to 3 ([`CodeSelection::FREQUENCY_INDEXES`]).
///
/// ```
/// use rtklib2_core::obs::CodeSelection;
/// use rtklib2_core::sat::System;
/// use rtklib2_core::signal::Code;
///
/// let mut selection = CodeSelection::default();
/// selection.select(System::Gps, &[Code::L1W, Code::L1C, Code::L2W]);
/// assert_eq!(selection.code(System::Gps, 0), Some(Code::L1C));
/// assert_eq!(selection.code(System::Gps, 1), Some(Code::L2W));
/// assert_eq!(selection.code(System::Gps, 2), None);
/// assert_eq!(selection.code(System::Galileo, 0), None);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CodeSelection {
    codes: [[Option<Code>; CodeSelection::FREQUENCY_INDEXES]; SELECTION_SYSTEMS],
}

impl CodeSelection {
    /// Frequency indexes that a selection covers: 0 to 3 (`NFREQ=4` of the reference
    /// build, `testdata/reference/commands.txt`, build command).
    pub const FREQUENCY_INDEXES: usize = 4;

    /// The place of a system in the table: the order of [`System`].
    fn row(system: System) -> usize {
        match system {
            System::Gps => 0,
            System::Glonass => 1,
            System::Galileo => 2,
            System::Qzss => 3,
            System::BeiDou => 4,
            System::Navic => 5,
            System::Sbas => 6,
        }
    }

    /// Sets the codes of `system` by the rule of C `set_index` from the codes of a type
    /// list (all kinds, in list order). Replaces the earlier codes of `system`.
    ///
    /// For each index below [`CodeSelection::FREQUENCY_INDEXES`], among the listed codes
    /// that have this frequency index for the system ([`Code::frequency_index`]) and a
    /// priority ([`Code::priority`]), the highest priority wins; of two equal priorities
    /// the first in the list wins (C: `>`, `src/rinex.c:1028`). A code without a
    /// priority is never selected (`ind->pri[j]` must be above 0, `src/rinex.c:1028`).
    pub fn select(&mut self, system: System, listed: &[Code]) {
        let mut chosen = [None; CodeSelection::FREQUENCY_INDEXES];
        for (index, slot) in chosen.iter_mut().enumerate() {
            let mut best: Option<(u8, Code)> = None;
            for &code in listed {
                if code.frequency_index(system) != Some(index) {
                    continue;
                }
                let Some(priority) = code.priority(system) else {
                    continue;
                };
                if best.is_none_or(|(best_priority, _)| priority > best_priority) {
                    best = Some((priority, code));
                }
            }
            *slot = best.map(|(_, code)| code);
        }
        if let Some(row) = self.codes.get_mut(Self::row(system)) {
            *row = chosen;
        }
    }

    /// The selected code of the system and frequency index. `None` when there is none, or
    /// when `frequency_index` is 4 or more.
    pub fn code(&self, system: System, frequency_index: usize) -> Option<Code> {
        *self.codes.get(Self::row(system))?.get(frequency_index)?
    }
}

/// All observations of one epoch.
#[derive(Clone, Debug, PartialEq)]
pub struct ObsEpoch {
    /// Receiver time of the epoch.
    pub time: Time,
    /// Observations of each satellite.
    pub satellites: Vec<SatObs>,
    /// The code selection of the data source for this epoch, or `None`.
    ///
    /// `None` means the best code of each satellite ([`SatObs::best_pseudorange`]). A
    /// decoder of receiver data sets `None`. The RINEX reader sets `Some` for each epoch
    /// of a file of a version later than 2.11 (C `set_index`, `src/rinex.c:990-1063`; the
    /// test is `ver<=2.11` for the old rule, `src/rinex.c:850`, `:858`) and `None` for
    /// version 2.11 or earlier. `Some(CodeSelection::default())` selects nothing and so
    /// gives no pseudorange for any satellite. [`SatObs::pseudorange`] and
    /// [`SatObs::transmission_pseudorange`] take the field as their argument.
    pub code_selection: Option<CodeSelection>,
}

/// The observations of one satellite in one epoch.
#[derive(Clone, Debug, PartialEq)]
pub struct SatObs {
    /// The satellite.
    pub satellite: Satellite,
    /// One record for each observed signal.
    pub signals: Vec<SignalObs>,
}

/// The observation of one signal. A value that is not in the data is `None`.
#[derive(Clone, Debug, PartialEq)]
pub struct SignalObs {
    /// The observation code of the signal.
    pub code: Code,
    /// Pseudorange (m).
    pub pseudorange: Option<f64>,
    /// Carrier phase (cycles).
    pub phase: Option<f64>,
    /// Doppler frequency (Hz).
    pub doppler: Option<f64>,
    /// Signal strength (dB-Hz).
    pub snr: Option<f64>,
    /// Loss of lock indicator with the bits of RTKLIB (`src/rtklib.h:528-532`): 0x01
    /// cycle slip, 0x02 half-cycle not resolved, 0x04 BOC tracking, 0x40 half-cycle
    /// added, 0x80 half-cycle subtracted. A file reader gives the digit of the file (0
    /// when blank). A decoder of receiver data sets the bits as C does: UBX-RXM-RAWX
    /// sets 0x01, 0x02 and 0x40 (`src/rcv/ublox.c:505-516`).
    pub lli: u8,
}

impl SatObs {
    /// The pseudorange of the best signal of one frequency index.
    ///
    /// Among the signals whose code has `frequency_index` for the system of the
    /// satellite ([`Code::frequency_index`]) and that have a pseudorange, the signal
    /// with the highest [`Code::priority`] wins. A code without a priority ranks
    /// below every code with one; among codes of equal rank the first in `signals`
    /// wins. Returns `None` when no signal qualifies.
    ///
    /// This is the rule of the C RINEX 2 reader ("if multiple codes (C1/P1,C2/P2),
    /// select higher priority", `decode_obsdata`, `src/rinex.c:857`), moved from the
    /// reader to the user of the data: the reader keeps all signals.
    ///
    /// ```
    /// use rtklib2_core::obs::{SatObs, SignalObs};
    /// use rtklib2_core::sat::{Satellite, System};
    /// use rtklib2_core::signal::Code;
    ///
    /// let signal = |code, pseudorange| SignalObs {
    ///     code,
    ///     pseudorange: Some(pseudorange),
    ///     phase: None,
    ///     doppler: None,
    ///     snr: None,
    ///     lli: 0,
    /// };
    /// let sat = SatObs {
    ///     satellite: Satellite::new(System::Gps, 5)?,
    ///     signals: vec![signal(Code::L1W, 2.0e7), signal(Code::L1C, 2.0e7 + 1.0)],
    /// };
    /// assert_eq!(sat.best_pseudorange(0), Some((Code::L1C, 2.0e7 + 1.0)));
    /// assert_eq!(sat.best_pseudorange(1), None);
    /// # Ok::<(), rtklib2_core::Error>(())
    /// ```
    pub fn best_pseudorange(&self, frequency_index: usize) -> Option<(Code, f64)> {
        self.best_value(frequency_index, |signal| signal.pseudorange)
    }

    /// The best signal of one frequency index among the signals that have the value that
    /// `value` gives: the highest [`Code::priority`] wins, a code without a priority ranks
    /// last, and among equal ranks the first in `signals` wins. One owner of this rule for
    /// the pseudorange, the Doppler, the phase, the SNR and the LLI.
    fn best_value(
        &self,
        frequency_index: usize,
        value: impl Fn(&SignalObs) -> Option<f64>,
    ) -> Option<(Code, f64)> {
        let system = self.satellite.system();
        let mut best: Option<(Option<u8>, Code, f64)> = None;
        for signal in &self.signals {
            let Some(found) = value(signal) else {
                continue;
            };
            if signal.code.frequency_index(system) != Some(frequency_index) {
                continue;
            }
            // `None` is smaller than any `Some`, so a code without priority ranks last.
            let rank = signal.code.priority(system);
            if best.is_none_or(|(best_rank, _, _)| rank > best_rank) {
                best = Some((rank, signal.code, found));
            }
        }
        best.map(|(_, code, found)| (code, found))
    }

    /// The value of the code that a selection gives for one frequency index: `None` when no
    /// code is selected or that code has no value, even when another code of the index has
    /// one. One owner of this rule for the pseudorange, the Doppler, the phase, the SNR and
    /// the LLI.
    fn selected_value(
        &self,
        frequency_index: usize,
        selection: &CodeSelection,
        value: impl Fn(&SignalObs) -> Option<f64>,
    ) -> Option<(Code, f64)> {
        let code = selection.code(self.satellite.system(), frequency_index)?;
        self.signals
            .iter()
            .filter(|signal| signal.code == code)
            .find_map(value)
            .map(|found| (code, found))
    }

    /// The Doppler frequency (Hz) of one frequency index, as stored.
    ///
    /// With `Some`: the Doppler of the code that the selection gives for the index
    /// ([`CodeSelection::code`]); `None` when no code is selected or that code has no
    /// Doppler, even when another code of the index has one (C: the slot of the index
    /// holds only the types of the selected code, `src/rinex.c:1034-1036`). With `None`: the
    /// Doppler of the signal of the index with the highest [`Code::priority`] among the
    /// signals that have a Doppler (C for RINEX 2.11 and earlier: every type of the index
    /// goes to the slot, `src/rinex.c:850` and `913-926`). The value is returned as stored,
    /// also 0.0 and values that are not finite.
    ///
    /// ```
    /// use rtklib2_core::obs::{SatObs, SignalObs};
    /// use rtklib2_core::sat::{Satellite, System};
    /// use rtklib2_core::signal::Code;
    ///
    /// let sat = SatObs {
    ///     satellite: Satellite::new(System::Gps, 5)?,
    ///     signals: vec![SignalObs {
    ///         code: Code::L1C,
    ///         pseudorange: None,
    ///         phase: None,
    ///         doppler: Some(-1200.5),
    ///         snr: None,
    ///         lli: 0,
    ///     }],
    /// };
    /// assert_eq!(sat.doppler(0, None), Some((Code::L1C, -1200.5)));
    /// assert_eq!(sat.doppler(1, None), None);
    /// # Ok::<(), rtklib2_core::Error>(())
    /// ```
    pub fn doppler(
        &self,
        frequency_index: usize,
        selection: Option<&CodeSelection>,
    ) -> Option<(Code, f64)> {
        self.value(frequency_index, selection, |signal| signal.doppler)
    }

    /// The carrier phase (cycles) of one frequency index, as stored.
    ///
    /// The choice of the signal is the one of [`SatObs::doppler`]: with `Some`, the phase
    /// of the selected code only; with `None`, the phase of the signal of the index with
    /// the highest [`Code::priority`] among the signals that have a phase. C: the slot
    /// `L[p]` gets the phase type of the slot's index, `src/rinex.c:920` (the choice of
    /// the index: `src/rinex.c:850`, `1034-1036`).
    pub fn phase(
        &self,
        frequency_index: usize,
        selection: Option<&CodeSelection>,
    ) -> Option<(Code, f64)> {
        self.value(frequency_index, selection, |signal| signal.phase)
    }

    /// The signal strength (dB-Hz) of one frequency index, as stored.
    ///
    /// The choice of the signal is the one of [`SatObs::doppler`]. C: `SNR[p]`,
    /// `src/rinex.c:925`.
    pub fn snr(
        &self,
        frequency_index: usize,
        selection: Option<&CodeSelection>,
    ) -> Option<(Code, f64)> {
        self.value(frequency_index, selection, |signal| signal.snr)
    }

    /// The loss of lock indicator of one frequency index: the bits 0 and 1 of `lli` (0 to
    /// 3), or 0 when the slot has nothing.
    ///
    /// C: `LLI[p]=lli[i]` with `lli[i]=...&3` (`src/rinex.c:921` and `834`). The slot has
    /// the LLI of the signal that has the phase of [`SatObs::phase`]. When no signal of the
    /// index (with a selection: the selected code) has a phase, C still keeps a type whose
    /// value is 0 but whose LLI is not 0 (`src/rinex.c:914`, the LLI is stored with the
    /// phase type, `:920-921`); then this is the LLI of the signal of the index with the
    /// highest [`Code::priority`] whose bits 0 and 1 are not 0.
    ///
    /// Known difference D14: only the bits 0 and 1 are read. C keeps more bits of a decoder
    /// in the slip flags of the RTK engine (`slip=obs[i].LLI[f]`, `src/rtkpos.c:698`;
    /// `slip[f]|=(uint8_t)slip`, `src/rtkpos.c:719`). RINEX input is equal because the C
    /// reader masks with 3 (`src/rinex.c:834`).
    pub fn lli(&self, frequency_index: usize, selection: Option<&CodeSelection>) -> u8 {
        if let Some((code, _)) = self.phase(frequency_index, selection) {
            return self
                .signals
                .iter()
                .find(|signal| signal.code == code && signal.phase.is_some())
                .map_or(0, |signal| signal.lli & RINEX_LLI_MASK);
        }
        let blank_with_lli = |signal: &SignalObs| {
            (signal.phase.is_none() && signal.lli & RINEX_LLI_MASK != 0)
                .then_some(f64::from(signal.lli & RINEX_LLI_MASK))
        };
        self.value(frequency_index, selection, blank_with_lli)
            .map_or(0, |(_, lli)| lli as u8)
    }

    /// The one rule that chooses the signal of a slot for the value that `value` gives
    /// (see [`SatObs::doppler`]).
    fn value(
        &self,
        frequency_index: usize,
        selection: Option<&CodeSelection>,
        value: impl Fn(&SignalObs) -> Option<f64>,
    ) -> Option<(Code, f64)> {
        match selection {
            Some(selection) => self.selected_value(frequency_index, selection, value),
            None => self.best_value(frequency_index, value),
        }
    }

    /// The pseudorange of one frequency index by a code selection.
    ///
    /// With `Some`: the selected code of the system of the satellite and the index
    /// ([`CodeSelection::code`]) and its pseudorange; `None` when no code is selected or
    /// that code has no value, even when another code of the index has one (C: the slot
    /// of the index is empty). With `None`: [`SatObs::best_pseudorange`].
    pub fn pseudorange(
        &self,
        frequency_index: usize,
        selection: Option<&CodeSelection>,
    ) -> Option<(Code, f64)> {
        let Some(selection) = selection else {
            return self.best_pseudorange(frequency_index);
        };
        self.selected_value(frequency_index, selection, |signal| signal.pseudorange)
    }

    /// The pseudorange that C `satposs` uses for the transmission time: the first
    /// available over the slots 0, 1, 2, ... (`src/ephemeris.c:797-802`).
    ///
    /// With `Some`: the value of [`SatObs::pseudorange`] for the lowest index below
    /// [`CodeSelection::FREQUENCY_INDEXES`] that has one. With `None`:
    /// [`SatObs::first_pseudorange`].
    pub fn transmission_pseudorange(&self, selection: Option<&CodeSelection>) -> Option<f64> {
        if selection.is_none() {
            return self.first_pseudorange();
        }
        (0..CodeSelection::FREQUENCY_INDEXES)
            .find_map(|index| self.pseudorange(index, selection))
            .map(|(_, pseudorange)| pseudorange)
    }

    /// The first available pseudorange: [`SatObs::best_pseudorange`] of the lowest
    /// frequency index that has one. Returns `None` when no signal has a
    /// pseudorange on a frequency of the system.
    ///
    /// This is the search of `satposs` for the transmission time (the first non-zero
    /// pseudorange over the slots 0, 1, 2, ..., `src/ephemeris.c:797`) only for data
    /// without a selection. It can return a pseudorange of a frequency index of 4 or
    /// more (for example Galileo 8X of a RINEX 2.11 file, `convcode`, `src/rinex.c:346-347`),
    /// which C never searches (`j<NFREQ`). Use [`SatObs::transmission_pseudorange`] for
    /// the rule of C.
    pub fn first_pseudorange(&self) -> Option<f64> {
        let system = self.satellite.system();
        let index = self
            .signals
            .iter()
            .filter(|s| s.pseudorange.is_some())
            .filter_map(|s| s.code.frequency_index(system))
            .min()?;
        self.best_pseudorange(index)
            .map(|(_, pseudorange)| pseudorange)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sat::System;

    fn signal(code: Code, pseudorange: Option<f64>) -> SignalObs {
        SignalObs {
            code,
            pseudorange,
            phase: None,
            doppler: None,
            snr: None,
            lli: 0,
        }
    }

    fn gps5(signals: Vec<SignalObs>) -> SatObs {
        SatObs {
            satellite: Satellite::new(System::Gps, 5).unwrap(),
            signals,
        }
    }

    // Rule source: src/rinex.c:857 (higher priority wins), priorities of
    // src/rtkcmn.c:271 (GPS: C=14 > P=13 > W=11) and src/ephemeris.c:797
    // (first non-zero pseudorange over the slots). The values are test inputs.

    #[test]
    fn best_pseudorange_prefers_higher_priority() {
        // C1 (L1C, 14) and P1 (L1W, 11) both present: L1C wins, in either order.
        let a = gps5(vec![
            signal(Code::L1W, Some(2.0e7)),
            signal(Code::L1C, Some(2.1e7)),
        ]);
        assert_eq!(a.best_pseudorange(0), Some((Code::L1C, 2.1e7)));
        let b = gps5(vec![
            signal(Code::L1C, Some(2.1e7)),
            signal(Code::L1W, Some(2.0e7)),
        ]);
        assert_eq!(b.best_pseudorange(0), Some((Code::L1C, 2.1e7)));
    }

    #[test]
    fn best_pseudorange_single_and_missing_values() {
        // Only L1W present.
        let a = gps5(vec![signal(Code::L1W, Some(2.0e7))]);
        assert_eq!(a.best_pseudorange(0), Some((Code::L1W, 2.0e7)));
        // L1C has no pseudorange, L1W has one: L1W.
        let b = gps5(vec![
            signal(Code::L1C, None),
            signal(Code::L1W, Some(2.0e7)),
        ]);
        assert_eq!(b.best_pseudorange(0), Some((Code::L1W, 2.0e7)));
        // Phase only does not count as a pseudorange.
        let mut only_phase = signal(Code::L1C, None);
        only_phase.phase = Some(1.0e8);
        assert_eq!(gps5(vec![only_phase]).best_pseudorange(0), None);
    }

    #[test]
    fn best_pseudorange_without_signal_of_the_index() {
        assert_eq!(gps5(vec![]).best_pseudorange(0), None);
        // Only L2W: nothing on index 0, a value on index 1, nothing on index 2.
        let a = gps5(vec![signal(Code::L2W, Some(2.2e7))]);
        assert_eq!(a.best_pseudorange(0), None);
        assert_eq!(a.best_pseudorange(1), Some((Code::L2W, 2.2e7)));
        assert_eq!(a.best_pseudorange(2), None);
        // A code of another band (L7Q has no GPS index) is never chosen.
        let b = gps5(vec![signal(Code::L7Q, Some(2.3e7))]);
        assert_eq!(b.best_pseudorange(0), None);
        assert_eq!(b.best_pseudorange(1), None);
        assert_eq!(b.best_pseudorange(2), None);
    }

    #[test]
    fn best_pseudorange_unlisted_code_ranks_last_and_first_wins_ties() {
        // L1Z has no priority; L1X has 6: L1X wins although L1Z comes first.
        let a = gps5(vec![
            signal(Code::L1Z, Some(2.0e7)),
            signal(Code::L1X, Some(2.1e7)),
        ]);
        assert_eq!(a.best_pseudorange(0), Some((Code::L1X, 2.1e7)));
        // Two codes without priority: the first in `signals` wins.
        let b = gps5(vec![
            signal(Code::L1Z, Some(2.0e7)),
            signal(Code::L1E, Some(2.1e7)),
        ]);
        assert_eq!(b.best_pseudorange(0), Some((Code::L1Z, 2.0e7)));
        // A lone code without priority is still returned.
        let c = gps5(vec![signal(Code::L1Z, Some(2.0e7))]);
        assert_eq!(c.best_pseudorange(0), Some((Code::L1Z, 2.0e7)));
    }

    /// The rules hold for every system, with the table of that system: the Galileo string
    /// of band 1 is "CABXZ" (src/rtkcmn.c:273), so C=14, A=13, X=11 and P is not listed.
    /// The GPS string "CPYWMNSLX" (src/rtkcmn.c:271) would rank P above X.
    #[test]
    fn best_pseudorange_uses_the_table_of_the_system() {
        let galileo = |signals| SatObs {
            satellite: Satellite::new(System::Galileo, 1).unwrap(),
            signals,
        };
        let sat = galileo(vec![
            signal(Code::L1P, Some(2.0e7)),
            signal(Code::L1X, Some(2.1e7)),
            signal(Code::L1A, Some(2.2e7)),
        ]);
        assert_eq!(sat.best_pseudorange(0), Some((Code::L1A, 2.2e7)));
        let sat = galileo(vec![
            signal(Code::L1P, Some(2.0e7)),
            signal(Code::L1X, Some(2.1e7)),
        ]);
        assert_eq!(sat.best_pseudorange(0), Some((Code::L1X, 2.1e7)));
        assert_eq!(sat.first_pseudorange(), Some(2.1e7));
        // Galileo E5b (band 7) is index 1 (src/rtkcmn.c:649), not index 0.
        let sat = galileo(vec![signal(Code::L7Q, Some(2.3e7))]);
        assert_eq!(sat.best_pseudorange(0), None);
        assert_eq!(sat.best_pseudorange(1), Some((Code::L7Q, 2.3e7)));
        assert_eq!(sat.first_pseudorange(), Some(2.3e7));
    }

    #[test]
    fn first_pseudorange_takes_the_lowest_frequency_index() {
        // Only L2W: its value.
        let a = gps5(vec![signal(Code::L2W, Some(2.2e7))]);
        assert_eq!(a.first_pseudorange(), Some(2.2e7));
        // L1C and L2W: the L1C value, in either order.
        let b = gps5(vec![
            signal(Code::L1C, Some(2.1e7)),
            signal(Code::L2W, Some(2.2e7)),
        ]);
        assert_eq!(b.first_pseudorange(), Some(2.1e7));
        let c = gps5(vec![
            signal(Code::L2W, Some(2.2e7)),
            signal(Code::L1C, Some(2.1e7)),
        ]);
        assert_eq!(c.first_pseudorange(), Some(2.1e7));
        // L1C without a pseudorange: index 0 has none, so L2W.
        let d = gps5(vec![
            signal(Code::L1C, None),
            signal(Code::L2W, Some(2.2e7)),
        ]);
        assert_eq!(d.first_pseudorange(), Some(2.2e7));
        // The best code of the lowest index is used: L1C beats L1W.
        let e = gps5(vec![
            signal(Code::L1W, Some(2.0e7)),
            signal(Code::L1C, Some(2.1e7)),
            signal(Code::L5Q, Some(2.3e7)),
        ]);
        assert_eq!(e.first_pseudorange(), Some(2.1e7));
        assert_eq!(gps5(vec![]).first_pseudorange(), None);
        assert_eq!(
            gps5(vec![signal(Code::L1C, None)]).first_pseudorange(),
            None
        );
    }

    // Source of the rule: `set_index`, `src/rinex.c:1025-1037` (the code with the highest
    // priority above 0 gets the slot; `>` keeps the first of two equal priorities; every
    // type of every kind counts) and `getcodepri`, `src/rtkcmn.c:814-839`. GPS band 1 is
    // "CPYWMNSLX" (C 14, W 11, X 6; Z is not listed), GLONASS band 1 and 4 have the index
    // 0 and the string "CPABX" (`src/rtkcmn.c:272`: L1X and L4X are both priority 10).

    fn selection(system: System, listed: &[Code]) -> CodeSelection {
        let mut selection = CodeSelection::default();
        selection.select(system, listed);
        selection
    }

    #[test]
    fn select_the_higher_priority_wins_in_both_orders() {
        for listed in [[Code::L1W, Code::L1C], [Code::L1C, Code::L1W]] {
            let s = selection(System::Gps, &listed);
            assert_eq!(s.code(System::Gps, 0), Some(Code::L1C), "{listed:?}");
            assert_eq!(s.code(System::Gps, 1), None);
        }
    }

    #[test]
    fn select_counts_a_code_that_only_a_phase_type_lists() {
        // The list of a GPS file `C1W L1C` has the codes 1W and 1C; the code of the
        // phase type is selected, although it has no pseudorange of this satellite.
        let s = selection(System::Gps, &[Code::L1W, Code::L1C]);
        assert_eq!(s.code(System::Gps, 0), Some(Code::L1C));
        let sat = gps5(vec![signal(Code::L1W, Some(2.0e7))]);
        assert_eq!(sat.pseudorange(0, Some(&s)), None);
        assert_eq!(sat.pseudorange(0, None), Some((Code::L1W, 2.0e7)));
        assert_eq!(sat.transmission_pseudorange(Some(&s)), None);
        assert_eq!(sat.transmission_pseudorange(None), Some(2.0e7));
    }

    #[test]
    fn select_never_takes_a_code_without_priority() {
        let s = selection(System::Gps, &[Code::L1Z]);
        assert_eq!(s.code(System::Gps, 0), None);
        let sat = gps5(vec![signal(Code::L1Z, Some(2.0e7))]);
        assert_eq!(sat.pseudorange(0, Some(&s)), None);
        // The per-satellite rule still returns the lone code (S2 behavior).
        assert_eq!(sat.pseudorange(0, None), Some((Code::L1Z, 2.0e7)));
        // A code with a priority beats it in the list.
        let s = selection(System::Gps, &[Code::L1Z, Code::L1X]);
        assert_eq!(s.code(System::Gps, 0), Some(Code::L1X));
    }

    #[test]
    fn select_of_two_equal_priorities_the_first_wins() {
        let a = selection(System::Glonass, &[Code::L4X, Code::L1X]);
        assert_eq!(a.code(System::Glonass, 0), Some(Code::L4X));
        let b = selection(System::Glonass, &[Code::L1X, Code::L4X]);
        assert_eq!(b.code(System::Glonass, 0), Some(Code::L1X));
        // The two priorities are really equal.
        assert_eq!(
            Code::L4X.priority(System::Glonass),
            Code::L1X.priority(System::Glonass)
        );
    }

    #[test]
    fn select_replaces_the_codes_of_one_system_only() {
        let mut s = CodeSelection::default();
        s.select(System::Gps, &[Code::L1C, Code::L2W]);
        s.select(System::Galileo, &[Code::L1C]);
        s.select(System::Gps, &[Code::L5Q]);
        assert_eq!(s.code(System::Gps, 0), None);
        assert_eq!(s.code(System::Gps, 1), None);
        assert_eq!(s.code(System::Gps, 2), Some(Code::L5Q));
        assert_eq!(s.code(System::Galileo, 0), Some(Code::L1C));
        // An empty list clears the system.
        s.select(System::Galileo, &[]);
        assert_eq!(s.code(System::Galileo, 0), None);
    }

    #[test]
    fn every_system_has_a_row_of_the_selection() {
        let systems = [
            System::Gps,
            System::Glonass,
            System::Galileo,
            System::Qzss,
            System::BeiDou,
            System::Navic,
            System::Sbas,
        ];
        let mut rows: Vec<usize> = systems.iter().map(|s| CodeSelection::row(*s)).collect();
        assert!(rows.iter().all(|row| *row < SELECTION_SYSTEMS));
        rows.sort_unstable();
        rows.dedup();
        assert_eq!(rows.len(), systems.len());
    }

    #[test]
    fn select_of_index_4_or_more_is_none() {
        // BeiDou band 1 (C1P) is index 4: not covered by NFREQ=4.
        let s = selection(System::BeiDou, &[Code::L1P, Code::L2I]);
        assert_eq!(s.code(System::BeiDou, 0), Some(Code::L2I));
        assert_eq!(s.code(System::BeiDou, 4), None);
        assert_eq!(s.code(System::BeiDou, 5), None);
        assert_eq!(s.code(System::BeiDou, usize::MAX), None);
        let sat = SatObs {
            satellite: Satellite::new(System::BeiDou, 3).unwrap(),
            signals: vec![signal(Code::L1P, Some(2.0e7))],
        };
        assert_eq!(sat.transmission_pseudorange(Some(&s)), None);
        // The per-satellite rule reads index 4.
        assert_eq!(sat.transmission_pseudorange(None), Some(2.0e7));
    }

    #[test]
    fn transmission_pseudorange_takes_the_indexes_in_order() {
        // The G24 case of the STR1 file: selected 1C, 2W and 5Q; the satellite has 2L and
        // 5Q only, so the first value over the slots is the 5Q value.
        let s = selection(System::Gps, &[Code::L1C, Code::L2W, Code::L5Q, Code::L2L]);
        let sat = gps5(vec![
            signal(Code::L2L, Some(2.478e7)),
            signal(Code::L5Q, Some(2.477e7)),
        ]);
        assert_eq!(sat.pseudorange(0, Some(&s)), None);
        assert_eq!(sat.pseudorange(1, Some(&s)), None);
        assert_eq!(sat.pseudorange(2, Some(&s)), Some((Code::L5Q, 2.477e7)));
        assert_eq!(sat.transmission_pseudorange(Some(&s)), Some(2.477e7));
        // The per-satellite rule takes 2L at index 1 (it has a priority).
        assert_eq!(sat.transmission_pseudorange(None), Some(2.478e7));
        // With a value at index 0 the lowest index wins.
        let both = gps5(vec![
            signal(Code::L5Q, Some(2.477e7)),
            signal(Code::L1C, Some(2.1e7)),
        ]);
        assert_eq!(both.transmission_pseudorange(Some(&s)), Some(2.1e7));
        // A selection of another system does not apply.
        let other = selection(System::Galileo, &[Code::L1C]);
        assert_eq!(both.transmission_pseudorange(Some(&other)), None);
    }

    /// A signal with a pseudorange and a Doppler, each possibly missing.
    fn signal_with_doppler(
        code: Code,
        pseudorange: Option<f64>,
        doppler: Option<f64>,
    ) -> SignalObs {
        SignalObs {
            doppler,
            ..signal(code, pseudorange)
        }
    }

    // Rule O1 source: `set_index` puts only the types of the selected code into the slot of
    // the index (`src/rinex.c:1034-1036`, printed 2026-12-06), so `D[0]` of a record is the
    // Doppler of the selected code only (the pseudorange rule is the same). Values are inputs.
    #[test]
    fn o1_doppler_with_a_selection_is_the_one_of_the_selected_code() {
        let s = selection(System::Gps, &[Code::L1C, Code::L1W]);
        // Premise: L1C is the selected code of the index 0 (priority 14 above 11).
        assert_eq!(s.code(System::Gps, 0), Some(Code::L1C));
        // The selected code has a pseudorange and no Doppler; L1W (not selected) has one.
        let sat = gps5(vec![
            signal_with_doppler(Code::L1C, Some(2.0e7), None),
            signal_with_doppler(Code::L1W, None, Some(-500.25)),
        ]);
        assert_eq!(sat.pseudorange(0, Some(&s)), Some((Code::L1C, 2.0e7)));
        assert_eq!(sat.doppler(0, Some(&s)), None);
        // The selected code has a Doppler: its value, not the one of the other code.
        let both = gps5(vec![
            signal_with_doppler(Code::L1W, None, Some(-500.25)),
            signal_with_doppler(Code::L1C, Some(2.0e7), Some(100.5)),
        ]);
        assert_eq!(both.pseudorange(0, Some(&s)), Some((Code::L1C, 2.0e7)));
        assert_eq!(both.doppler(0, Some(&s)), Some((Code::L1C, 100.5)));
        // A value 0.0 is returned as stored (the engine skips it).
        let zero = gps5(vec![signal_with_doppler(Code::L1C, Some(2.0e7), Some(0.0))]);
        assert_eq!(zero.doppler(0, Some(&s)), Some((Code::L1C, 0.0)));
        // Another index has no Doppler.
        assert_eq!(both.doppler(1, Some(&s)), None);
    }

    // Rule O2 source: for RINEX 2.11 and earlier every type of the index goes to the slot
    // (`src/rinex.c:850`, `913-926`); `D1` is converted to code 1C (`convcode`,
    // `src/rinex.c:318-324`) and `P1` to 1W (`src/rinex.c:270-273`). A record with `C1` blank,
    // `P1` and `D1` has the code of `P1` and the Doppler of `D1`.
    #[test]
    fn o2_doppler_without_a_selection_is_the_one_of_the_best_code() {
        // L1C has a Doppler only, L1W a pseudorange only.
        let sat = gps5(vec![
            signal_with_doppler(Code::L1W, Some(2.0e7), None),
            signal_with_doppler(Code::L1C, None, Some(100.5)),
        ]);
        assert_eq!(sat.pseudorange(0, None), Some((Code::L1W, 2.0e7)));
        assert_eq!(sat.doppler(0, None), Some((Code::L1C, 100.5)));
        // Two Dopplers: the higher priority wins, in either order of the list.
        let system = System::Gps;
        assert!(Code::L1C.priority(system) > Code::L1W.priority(system));
        let low_first = gps5(vec![
            signal_with_doppler(Code::L1W, None, Some(-500.25)),
            signal_with_doppler(Code::L1C, None, Some(100.5)),
        ]);
        assert_eq!(low_first.doppler(0, None), Some((Code::L1C, 100.5)));
        let high_first = gps5(vec![
            signal_with_doppler(Code::L1C, None, Some(100.5)),
            signal_with_doppler(Code::L1W, None, Some(-500.25)),
        ]);
        assert_eq!(high_first.doppler(0, None), Some((Code::L1C, 100.5)));
        // No Doppler at all.
        assert_eq!(
            gps5(vec![signal(Code::L1C, Some(2.0e7))]).doppler(0, None),
            None
        );
    }

    fn full_signal(code: Code, phase: Option<f64>, snr: Option<f64>, lli: u8) -> SignalObs {
        SignalObs {
            phase,
            snr,
            lli,
            ..signal(code, None)
        }
    }

    // Slot rules, C `decode_obsdata`: the phase and `LLI` go to the slot of the type's
    // index (`src/rinex.c:920-921`), `LLI` is the digit `&3` (`:834`), a type with the value
    // 0.0 and `LLI` 0 is skipped (`:914`), a type with `LLI` not 0 is kept. Values are inputs.

    /// With a selection: the phase of the selected code only (`src/rinex.c:1034-1036`).
    #[test]
    fn phase_with_a_selection_is_the_one_of_the_selected_code() {
        let mut selection = CodeSelection::default();
        selection.select(System::Gps, &[Code::L1W, Code::L1C]);
        // L1C (priority 14) is selected; only L1W has a phase.
        let only_w = gps5(vec![
            full_signal(Code::L1W, Some(1.0e8), None, 0),
            full_signal(Code::L1C, None, None, 0),
        ]);
        assert_eq!(only_w.phase(0, Some(&selection)), None);
        assert_eq!(only_w.phase(0, None), Some((Code::L1W, 1.0e8)));
        let both = gps5(vec![
            full_signal(Code::L1W, Some(1.0e8), None, 0),
            full_signal(Code::L1C, Some(2.0e8), None, 0),
        ]);
        assert_eq!(both.phase(0, Some(&selection)), Some((Code::L1C, 2.0e8)));
    }

    /// Without a selection: the highest priority among the signals that have a phase
    /// (`src/rinex.c:850`, as the Doppler), in either order of the list.
    #[test]
    fn phase_without_a_selection_is_the_one_of_the_best_code() {
        let w = full_signal(Code::L1W, Some(1.0e8), None, 0);
        let c = full_signal(Code::L1C, Some(2.0e8), None, 0);
        assert!(Code::L1C.priority(System::Gps) > Code::L1W.priority(System::Gps));
        assert_eq!(
            gps5(vec![w.clone(), c.clone()]).phase(0, None),
            Some((Code::L1C, 2.0e8))
        );
        assert_eq!(gps5(vec![c, w]).phase(0, None), Some((Code::L1C, 2.0e8)));
        assert_eq!(gps5(vec![]).phase(0, None), None);
    }

    /// `snr` follows the rule of `doppler` (`src/rinex.c:925`).
    #[test]
    fn snr_follows_the_rule_of_doppler() {
        let mut selection = CodeSelection::default();
        selection.select(System::Gps, &[Code::L1W, Code::L1C]);
        let sat = gps5(vec![
            full_signal(Code::L1W, None, Some(40.5), 0),
            full_signal(Code::L1C, None, None, 0),
        ]);
        assert_eq!(sat.snr(0, None), Some((Code::L1W, 40.5)));
        assert_eq!(sat.snr(0, Some(&selection)), None);
        assert_eq!(sat.snr(1, None), None);
    }

    /// `lli` keeps the bits 0 and 1 (`src/rinex.c:834`): the digit 5 gives 1, 4 gives 0,
    /// 3 gives 3 and 7 gives 3.
    #[test]
    fn lli_masks_bit_2_and_up() {
        for (lli, expected) in [(5, 1), (4, 0), (3, 3), (7, 3), (2, 2)] {
            let sat = gps5(vec![full_signal(Code::L1C, Some(1.0e8), None, lli)]);
            assert_eq!(sat.lli(0, None), expected, "lli {lli}");
        }
    }

    /// The `lli` of the signal that has the phase counts, not the one of a higher
    /// priority signal without a phase (`src/rinex.c:921`).
    #[test]
    fn lli_is_the_one_of_the_signal_with_the_phase() {
        let sat = gps5(vec![
            full_signal(Code::L1C, None, None, 1),
            full_signal(Code::L1W, Some(1.0e8), None, 2),
        ]);
        assert_eq!(sat.lli(0, None), 2);
    }

    /// A blank phase with `LLI` 1 is kept (`src/rinex.c:914`): the slot has `LLI` 1. A
    /// blank phase with `LLI` 0 or 4 gives 0, and so does an index with no signal.
    #[test]
    fn lli_of_a_blank_phase_is_kept() {
        let blank = |lli| gps5(vec![full_signal(Code::L1C, None, None, lli)]);
        assert_eq!(blank(1).lli(0, None), 1);
        assert_eq!(blank(0).lli(0, None), 0);
        assert_eq!(blank(4).lli(0, None), 0);
        assert_eq!(blank(1).lli(1, None), 0);
        assert_eq!(gps5(vec![]).lli(0, None), 0);
        // Two blank signals with an LLI: the higher priority one decides.
        let two = gps5(vec![
            full_signal(Code::L1W, None, None, 2),
            full_signal(Code::L1C, None, None, 1),
        ]);
        assert_eq!(two.lli(0, None), 1);
    }

    /// With a selection the `lli` is the one of the selected code only.
    #[test]
    fn lli_with_a_selection_is_the_one_of_the_selected_code() {
        let mut selection = CodeSelection::default();
        selection.select(System::Gps, &[Code::L1W, Code::L1C]);
        let sat = gps5(vec![
            full_signal(Code::L1W, Some(1.0e8), None, 2),
            full_signal(Code::L1C, None, None, 1),
        ]);
        assert_eq!(sat.lli(0, Some(&selection)), 1);
        assert_eq!(sat.lli(0, None), 2);
    }

    /// D14: the decoder bits 0x40 (half cycle added) and 0x80 (half cycle subtracted) are not
    /// part of the result; the bits 0 and 1 stay (`src/rinex.c:834` mask 3). A mask such as
    /// 0x43 would give 0x40 and 0x41.
    #[test]
    fn lli_drops_the_decoder_bits() {
        for (lli, expected) in [(0x40, 0), (0x80, 0), (0xC1, 1), (0x42, 2), (0x83, 3)] {
            let sat = gps5(vec![full_signal(Code::L1C, Some(1.0e8), None, lli)]);
            assert_eq!(sat.lli(0, None), expected, "lli {lli:#x}");
            let blank = gps5(vec![full_signal(Code::L1C, None, None, lli)]);
            assert_eq!(blank.lli(0, None), expected, "blank {lli:#x}");
        }
    }
}
