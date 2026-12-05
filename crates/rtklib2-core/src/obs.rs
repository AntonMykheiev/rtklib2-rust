// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Observation records of one epoch.
//!
//! The C type `obsd_t` (`src/rtklib.h`) holds fixed arrays per frequency slot
//! (`P[NFREQ+NEXOBS]`). Here a satellite has a list of signals, each with its code,
//! and a value that is not in the file is `None`, not `0.0`. A reader keeps every
//! signal; the choice of a signal is made by the user of the data
//! ([`SatObs::best_pseudorange`]).

use crate::sat::Satellite;
use crate::signal::Code;
use crate::time::Time;
use alloc::vec::Vec;

/// All observations of one epoch.
#[derive(Clone, Debug, PartialEq)]
pub struct ObsEpoch {
    /// Receiver time of the epoch.
    pub time: Time,
    /// Observations of each satellite.
    pub satellites: Vec<SatObs>,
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
        let system = self.satellite.system();
        let mut best: Option<(Option<u8>, Code, f64)> = None;
        for signal in &self.signals {
            let Some(pseudorange) = signal.pseudorange else {
                continue;
            };
            if signal.code.frequency_index(system) != Some(frequency_index) {
                continue;
            }
            // `None` is smaller than any `Some`, so a code without priority ranks last.
            let rank = signal.code.priority(system);
            if best.is_none_or(|(best_rank, _, _)| rank > best_rank) {
                best = Some((rank, signal.code, pseudorange));
            }
        }
        best.map(|(_, code, pseudorange)| (code, pseudorange))
    }

    /// The first available pseudorange: [`SatObs::best_pseudorange`] of the lowest
    /// frequency index that has one. Returns `None` when no signal has a
    /// pseudorange on a frequency of the system.
    ///
    /// This is the search of `satposs` for the transmission time: the first
    /// non-zero pseudorange over the slots 0, 1, 2, ... (`src/ephemeris.c:797`).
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
}
