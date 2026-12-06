// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Decoder of the BeiDou D1 and D2 navigation messages.
//!
//! [`BeidouNav`] keeps the subframes of every BeiDou satellite. [`BeidouNav::push`] takes the
//! ten words of one subframe (30 bits each) as a receiver delivers them and gives a
//! [`NavEvent::Ephemeris`] when the last subframe of a new ephemeris arrives. The satellites
//! of the IGSO and MEO orbits send the message D1, the GEO satellites send D2
//! ([`is_geo`]). The signals B1I and B2I carry the same data, and the decoder does not ask
//! which signal a subframe came from.
//!
//! It ports these functions of the reference commit (RTKLIB-EX `62d4677`):
//!
//! - `decode_cnav` (`src/rcv/ublox.c:1047-1108`): the ten words go, 30 bits each, into a
//!   buffer of 38 bytes (`src/rcv/ublox.c:1058-1060`); the subframe id (3 bits at bit 15)
//!   must be 1 to 5 (`src/rcv/ublox.c:1061-1065`). A satellite with the PRN 6 to 58 sends D1
//!   (`src/rcv/ublox.c:1068`): subframes 1 to 3 are stored in the row `id - 1` of the buffer
//!   of the satellite and subframe 3 starts the decoder (`src/rcv/ublox.c:1069-1073`). Any
//!   other satellite is a GEO and sends D2 (`src/rcv/ublox.c:1082-1099`): a subframe 1 holds
//!   the page number (4 bits at bit 42); it must be 1 to 10, the subframe is stored in the
//!   row `page - 1`, and only the page 10 starts the decoder. A new record is made only when
//!   its `toe` differs from the `toe` of the last record of the satellite
//!   (`src/rcv/ublox.c:1100-1107`, C without the receiver option `-EPHALL`);
//! - `decode_bds_d1_eph` (`src/rcvraw.c:551-623`) and `decode_bds_d2_eph`
//!   (`src/rcvraw.c:694-811`): the fields, the checks and the times. The readers of split
//!   fields are `get_bitu_parts` and `get_bits_parts` of the module `bits`, which port
//!   `getbitu2`, `getbitu3`, `getbits2`, `getbits3`, `merge_two_u` and `merge_two_s`
//!   (`src/rcvraw.c:73-108`).
//!
//! `SfrbxDecoder` also takes the signals of BeiDou in C order: `sigId` 6 (B-CNAV1) and 8
//! (B-CNAV2) give nothing (`src/rcv/ublox.c:1231-1240`), every other `sigId` goes here
//! (`src/rcv/ublox.c:1241`). The message UBX-TRK-SFRBX (`src/rcv/ublox.c:1270`) has no
//! decoder in this library.
//!
//! # Sources of the layout
//!
//! The layout is the one of the C code (`src/rcvraw.c:551-623` and `694-811`, the table of
//! the unit tests cites the line of each field). The BeiDou interface control document was
//! not read for this decoder: a layout error that C and this port share is not found by a
//! check, and the section and table numbers of the document are `unknown`.
//!
//! # Differences from C
//!
//! - KB1: the week of `toe`. When `toes` and the time of week of the transmission `sow1`
//!   are more than half a week apart, C gives `week - 1` where this port gives `week + 1`
//!   (and the other way): C adds a week when `toes>sow1+302400.0` and subtracts one when
//!   `toes<sow1-302400.0` (`src/rcvraw.c:615-616`, `803-804`), the opposite of its own GPS
//!   rule (`src/rcvraw.c:1086-1087`). Example: `sow1` 604000 and `toes` 0: the toe is 800 s
//!   after the transmission, in the next week; the GPS rule and this port give `week + 1`, C
//!   gives `week - 1`. `toe`, `toc` and `week` then differ by two weeks, `ttr` is equal
//!   (C makes `ttr` from the week of the message before the change, `src/rcvraw.c:614`,
//!   `802`). The port follows the time: it uses the one function `week_of_toe` of the module
//!   `bits`, as GPS, QZSS and Galileo do.
//! - KB2: the eccentricity of D2 is read as an unsigned number. C reads its high part signed
//!   (`src/rcvraw.c:736`) and joins it with `merge_two_s` (`src/rcvraw.c:796`), while D1 reads
//!   it unsigned (`src/rcvraw.c:578`). The two differ only when the top bit of the 32 bits is
//!   set, that is for an eccentricity of 0.25 or more (`2^31` times `2^-33`), which no
//!   satellite has.
//! - KB3: the ionosphere and UTC parameters are not given (`src/rcvraw.c:625-665`, `813-834`):
//!   no [`NavEvent`] carries BeiDou values, and C SPP reads no BeiDou ionosphere
//!   (`src/pntpos.c:225-235` reads `ion_gps` and `ion_qzs`). So D1 subframes 4 and 5 and every
//!   D2 subframe 5 give `None` and are not stored. C stores them (`src/rcv/ublox.c:1069`), and
//!   for the D2 page 102 it writes 38 bytes after the end of the row of the satellite
//!   (`src/rcv/ublox.c:1093`, the row has 380 bytes, `src/rtklib.h:1259`), into the row of the
//!   next satellite number. This is not ported.
//! - KB4: a subframe id outside 1 to 5 gives `None` here (`Ok(None)` in `SfrbxDecoder`). C
//!   returns -1, an error (`src/rcv/ublox.c:1062-1065`). `convbin` skips both.
//! - KB5: the scale factors are exact powers of two, not the decimal literals of C (rule X1
//!   of the epic). `P2_33` (`src/rtklib.h:549`) is 1 ulp below `2^-33`, `P2_43`
//!   (`src/rtklib.h:554`) 2 ulp below `2^-43`, and `P2_66` (`src/rcvraw.c:62`) 2 ulp above
//!   `2^-66`; `P2_6`, `P2_19`, `P2_31` and `P2_50` are exact. So `f0`, `e`, `deln`, `omgd`,
//!   `idot` and `f2` can differ from C by a few ulp. A check against the RINEX text of C
//!   compares numbers within half a unit of the last printed digit. The group delays are the
//!   integer times 0.1 times 1E-9 in this order, as C (`src/rcvraw.c:566-567`, `713-714`).
//! - KB6: the receiver option `-EPHALL` (`src/rcv/ublox.c:1100`) is not ported. The decoder
//!   works as C without it: a record with the `toe` of the last record gives `None`, also when
//!   other values changed.
//!
//! Not a difference: the subframes of B1I and B2I of one satellite share one buffer (C has one
//! row set for each satellite); the new-record rule uses the `toe` only (the GPS rule uses more
//! values); the D1 rows 4 and 5 are not used.
//!
//! # Time
//!
//! The decoder needs no receiver time: the BeiDou week of the message has 13 bits and needs no
//! rollover. `week` of the record is the BeiDou week of `toe` (as the core type says) and
//! `toes` is the time of week in BDT. `ttr`, `toe` and `toc` are GPS times: the BDT value plus
//! 14 s (`bdt2gpst`, `src/rtkcmn.c:1958-1961`).
//!
//! # Memory
//!
//! For each BeiDou satellite that sent a message the decoder keeps a buffer of 380 bytes (ten
//! rows of 38 bytes, as the C row `src/rtklib.h:1259`), the last record, and one node of a
//! `BTreeMap`. There are at most 50 BeiDou satellites.
//!
//! # Example
//!
//! ```
//! use rtklib2_core::sat::{Satellite, System};
//! use rtklib2_formats::navmsg::beidou::{BeidouNav, WORDS_PER_SUBFRAME};
//!
//! let mut decoder = BeidouNav::new();
//! let sat = Satellite::new(System::BeiDou, 8)?;
//! // Ten words that are all zero: the subframe id is 0, so nothing is made.
//! assert!(decoder.push(sat, &[0; WORDS_PER_SUBFRAME]).is_none());
//! # Ok::<(), rtklib2_core::Error>(())
//! ```

use alloc::collections::BTreeMap;

use rtklib2_core::ephemeris::{Ephemeris, GroupDelay};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::time::Time;

use super::NavEvent;
use super::bits::{
    SC2RAD, get_bits_parts, get_bitu, get_bitu_parts, p2_neg, set_bitu, week_of_toe,
};

/// Number of words of a subframe (C: the loop `i<10`, `src/rcv/ublox.c:1058`; the length test
/// `raw->len<48+off`, `src/rcv/ublox.c:1054`).
pub const WORDS_PER_SUBFRAME: usize = 10;

/// Number of bits of a word of the subframe that the buffer keeps: 30 (C:
/// `setbitu(buff,30*i,30,U4(p))`, `src/rcv/ublox.c:1059`). The two top bits of the 32-bit word
/// of the message are not kept.
const PACKED_WORD_BITS: usize = 30;

/// Number of bytes of the subframe buffer and of a row of the satellite buffer (C: `buff[38]`,
/// `src/rcv/ublox.c:1051`; `(id-1)*38`, `src/rcv/ublox.c:1069`).
const ROW_BYTES: usize = 38;

/// Number of bits of a row (C: `i=8*38*k`, `src/rcvraw.c:558`).
const ROW_BITS: usize = 8 * ROW_BYTES;

/// Number of rows of the buffer of a satellite: the D2 pages 1 to 10 (C: the page number is
/// at most 10, `src/rcv/ublox.c:1085`; the row of the satellite has 380 bytes,
/// `src/rtklib.h:1259`).
const ROW_COUNT: usize = 10;

/// Size of the buffer of a satellite in bytes (380).
const BUFFER_BYTES: usize = ROW_COUNT * ROW_BYTES;

/// The buffer of a satellite: the rows of the D1 subframes 1 to 3 or of the D2 pages 1 to 10.
type Buffer = [u8; BUFFER_BYTES];

/// Bit position and width of the subframe id (C: `getbitu(buff,15,3)`,
/// `src/rcv/ublox.c:1061`).
const SUBFRAME_ID_AT: usize = 15;
const SUBFRAME_ID_BITS: usize = 3;

/// The subframe ids that C accepts (C: `id<1||5<id`, `src/rcv/ublox.c:1062`).
const MIN_SUBFRAME_ID: u32 = 1;
const MAX_SUBFRAME_ID: u32 = 5;

/// The D1 subframe that starts the decoder (C: `id==3`, `src/rcv/ublox.c:1071`). The D1
/// subframes 1 to 3 are stored; this one is also the last stored.
const D1_LAST_ID: u32 = 3;

/// The D2 subframe id that holds the pages 1 to 10 (C: `id == 1`, `src/rcv/ublox.c:1083`).
const D2_EPHEMERIS_ID: u32 = 1;

/// Bit position and width of the D2 page number (C: `getbitu(buff, 42, 4)`,
/// `src/rcv/ublox.c:1084`).
const D2_PAGE_AT: usize = 42;
const D2_PAGE_BITS: usize = 4;

/// The pages of D2 that are stored (C: `pgn < 1 || pgn > 10`, `src/rcv/ublox.c:1085`) and the
/// page that starts the decoder (C: `pgn!=10`, `src/rcv/ublox.c:1087`).
const D2_FIRST_PAGE: u32 = 1;
const D2_LAST_PAGE: u32 = 10;

/// A BeiDou satellite with a PRN up to this value is a GEO. C: `prn<=5`,
/// `src/rcv/ublox.c:495`, and `src/ephemeris.c:265`.
const GEO_LAST_LOW_PRN: u8 = 5;

/// A BeiDou satellite with a PRN from this value is a GEO. C: `prn>=59`,
/// `src/rcv/ublox.c:495`, and `src/ephemeris.c:265`.
const GEO_FIRST_HIGH_PRN: u8 = 59;

/// Whether a BeiDou satellite is a GEO (it sends D2) by its PRN. C: `prn<=5||prn>=59`,
/// `src/rcv/ublox.c:495`; its complement, `prn>=6&&prn<=58`, is the test of D1 at
/// `src/rcv/ublox.c:1068`.
///
/// The library has this rule twice: here and as private constants of `rtklib2-core`
/// (`crates/rtklib2-core/src/ephemeris.rs:50`, `54` and `401`; C `src/ephemeris.c:265`). A later
/// task can join them when the core has a public function.
///
/// The decoder cannot see a PRN above 50, because the PRN range of BeiDou stops there
/// (`src/rtklib.h:210-211`); the upper rule is here for the day that range changes.
pub(crate) fn is_geo(prn: u8) -> bool {
    prn <= GEO_LAST_LOW_PRN || prn >= GEO_FIRST_HIGH_PRN
}

/// A part of a field: the row of the buffer, the bit position in the row and the width.
type Part = (usize, usize, usize);

/// The position of a part in the bits of the buffer.
fn absolute((row, pos, len): Part) -> (usize, usize) {
    (row * ROW_BITS + pos, len)
}

/// A field that is split in `N` parts as an unsigned number, the most significant part first.
fn unsigned<const N: usize>(buff: &Buffer, parts: [Part; N]) -> Option<u32> {
    get_bitu_parts(buff, &parts.map(absolute))
}

/// A field that is split in `N` parts as a two's complement number.
fn signed<const N: usize>(buff: &Buffer, parts: [Part; N]) -> Option<i32> {
    get_bits_parts(buff, &parts.map(absolute))
}

// ----- The rows (C: `i=8*38*k`) -----

/// The rows of the D1 subframes 1, 2 and 3 (`src/rcvraw.c:558`, `572`, `586`).
const D1_SF1: usize = 0;
const D1_SF2: usize = 1;
const D1_SF3: usize = 2;

/// The rows of the D2 pages 1, 3, 4, 5, 6, 7, 8, 9 and 10 (`src/rcvraw.c:705`, `716`, `722`,
/// `730`, `738`, `746`, `754`, `762`, `769`). The page 2 is not read.
const D2_P1: usize = 0;
const D2_P3: usize = 2;
const D2_P4: usize = 3;
const D2_P5: usize = 4;
const D2_P6: usize = 5;
const D2_P7: usize = 6;
const D2_P8: usize = 7;
const D2_P9: usize = 8;
const D2_P10: usize = 9;

// ----- Fields that every D1 subframe and D2 page has -----

/// The time of week of the transmission `sow` (8 and 12 bits) in the row `row`
/// (`src/rcvraw.c:560`, `574`, `588`, `707`, `718`, `724`, `732`, `740`, `748`, `756`, `764`,
/// `771`).
const fn sow_parts(row: usize) -> [Part; 2] {
    [(row, 18, 8), (row, 30, 12)]
}

/// The D1 subframe number `frn` (3 bits) in the row `row` (`src/rcvraw.c:559`, `573`, `587`).
const fn frn_part(row: usize) -> [Part; 1] {
    [(row, 15, 3)]
}

/// The D2 page number `pgn` (4 bits) in the row `row` (`src/rcvraw.c:706`, `717`, `723`, `731`,
/// `739`, `747`, `755`, `763`, `770`).
const fn pgn_part(row: usize) -> [Part; 1] {
    [(row, 42, 4)]
}

// ----- D1 fields (C `decode_bds_d1_eph`, `src/rcvraw.c:551-623`) -----

/// D1 subframe 1.
const D1_SVH: [Part; 1] = [(D1_SF1, 42, 1)]; // src/rcvraw.c:561
const D1_AODC: [Part; 1] = [(D1_SF1, 43, 5)]; // src/rcvraw.c:562
const D1_URAI: [Part; 1] = [(D1_SF1, 48, 4)]; // src/rcvraw.c:563
const D1_WEEK: [Part; 1] = [(D1_SF1, 60, 13)]; // src/rcvraw.c:564
const D1_TOC: [Part; 2] = [(D1_SF1, 73, 9), (D1_SF1, 90, 8)]; // src/rcvraw.c:565
const D1_TGD1: [Part; 1] = [(D1_SF1, 98, 10)]; // src/rcvraw.c:566
const D1_TGD2: [Part; 2] = [(D1_SF1, 108, 4), (D1_SF1, 120, 6)]; // src/rcvraw.c:567
const D1_F2: [Part; 1] = [(D1_SF1, 214, 11)]; // src/rcvraw.c:568
const D1_F0: [Part; 2] = [(D1_SF1, 225, 7), (D1_SF1, 240, 17)]; // src/rcvraw.c:569
const D1_F1: [Part; 2] = [(D1_SF1, 257, 5), (D1_SF1, 270, 17)]; // src/rcvraw.c:570

/// D1 subframe 2.
const D1_DELN: [Part; 2] = [(D1_SF2, 42, 10), (D1_SF2, 60, 6)]; // src/rcvraw.c:575
const D1_CUC: [Part; 2] = [(D1_SF2, 66, 16), (D1_SF2, 90, 2)]; // src/rcvraw.c:576
const D1_M0: [Part; 2] = [(D1_SF2, 92, 20), (D1_SF2, 120, 12)]; // src/rcvraw.c:577
const D1_E: [Part; 2] = [(D1_SF2, 132, 10), (D1_SF2, 150, 22)]; // src/rcvraw.c:578
const D1_CUS: [Part; 1] = [(D1_SF2, 180, 18)]; // src/rcvraw.c:579
const D1_CRC: [Part; 2] = [(D1_SF2, 198, 4), (D1_SF2, 210, 14)]; // src/rcvraw.c:580
const D1_CRS: [Part; 2] = [(D1_SF2, 224, 8), (D1_SF2, 240, 10)]; // src/rcvraw.c:581
const D1_SQRT_A: [Part; 2] = [(D1_SF2, 250, 12), (D1_SF2, 270, 20)]; // src/rcvraw.c:582

/// D1 subframe 2 and 3: `toe` is the 2 most significant bits of subframe 2 (`toe1`,
/// `src/rcvraw.c:583`) joined with the 15 least significant bits of subframe 3 (`toe2`,
/// `src/rcvraw.c:589`) by `merge_two_u(toe1,toe2,15)` (`src/rcvraw.c:597`).
const D1_TOE: [Part; 3] = [(D1_SF2, 290, 2), (D1_SF3, 42, 10), (D1_SF3, 60, 5)];

/// D1 subframe 3.
const D1_I0: [Part; 2] = [(D1_SF3, 65, 17), (D1_SF3, 90, 15)]; // src/rcvraw.c:590
const D1_CIC: [Part; 2] = [(D1_SF3, 105, 7), (D1_SF3, 120, 11)]; // src/rcvraw.c:591
const D1_OMGD: [Part; 2] = [(D1_SF3, 131, 11), (D1_SF3, 150, 13)]; // src/rcvraw.c:592
const D1_CIS: [Part; 2] = [(D1_SF3, 163, 9), (D1_SF3, 180, 9)]; // src/rcvraw.c:593
const D1_IDOT: [Part; 2] = [(D1_SF3, 189, 13), (D1_SF3, 210, 1)]; // src/rcvraw.c:594
const D1_OMG0: [Part; 2] = [(D1_SF3, 211, 21), (D1_SF3, 240, 11)]; // src/rcvraw.c:595
const D1_OMG: [Part; 2] = [(D1_SF3, 251, 11), (D1_SF3, 270, 21)]; // src/rcvraw.c:596

/// The step of the time of week from one D1 subframe to the next: 6 s (C: `sow1+6`,
/// `sow2+6`, `src/rcvraw.c:604`).
const D1_SOW_STEP: u32 = 6;

// ----- D2 fields (C `decode_bds_d2_eph`, `src/rcvraw.c:694-811`) -----

/// D2 page 1.
const D2_SVH: [Part; 1] = [(D2_P1, 46, 1)]; // src/rcvraw.c:708
const D2_AODC: [Part; 1] = [(D2_P1, 47, 5)]; // src/rcvraw.c:709
const D2_URAI: [Part; 1] = [(D2_P1, 60, 4)]; // src/rcvraw.c:710
const D2_WEEK: [Part; 1] = [(D2_P1, 64, 13)]; // src/rcvraw.c:711
const D2_TOC: [Part; 2] = [(D2_P1, 77, 5), (D2_P1, 90, 12)]; // src/rcvraw.c:712
const D2_TGD1: [Part; 1] = [(D2_P1, 102, 10)]; // src/rcvraw.c:713
const D2_TGD2: [Part; 1] = [(D2_P1, 120, 10)]; // src/rcvraw.c:714

/// D2 fields that are split over two pages: the first part is the most significant (the
/// `merge_two_s` of `src/rcvraw.c:794-800`, which C joins as `(high<<n)+low`; `e` is read
/// unsigned, KB2), with the C line of the high part and of the low part.
///
/// `f1`: page 3 (`src/rcvraw.c:720`) and page 4 (`src/rcvraw.c:725`), `src/rcvraw.c:794`.
const D2_F1: [Part; 3] = [(D2_P3, 132, 4), (D2_P4, 46, 6), (D2_P4, 60, 12)];
/// `cuc`: page 4 (`src/rcvraw.c:728`) and page 5 (`src/rcvraw.c:733`), `src/rcvraw.c:795`.
const D2_CUC: [Part; 2] = [(D2_P4, 120, 14), (D2_P5, 46, 4)];
/// `e`: page 5 (`src/rcvraw.c:736`) and page 6 (`src/rcvraw.c:741`), `src/rcvraw.c:796`.
const D2_E: [Part; 3] = [(D2_P5, 124, 10), (D2_P6, 46, 6), (D2_P6, 60, 16)];
/// `cic`: page 6 (`src/rcvraw.c:743`) and page 7 (`src/rcvraw.c:749`), `src/rcvraw.c:797`.
const D2_CIC: [Part; 3] = [(D2_P6, 124, 10), (D2_P7, 46, 6), (D2_P7, 60, 2)];
/// `i0`: page 7 (`src/rcvraw.c:752`) and page 8 (`src/rcvraw.c:757`), `src/rcvraw.c:798`.
const D2_I0: [Part; 4] = [
    (D2_P7, 105, 7),
    (D2_P7, 120, 14),
    (D2_P8, 46, 6),
    (D2_P8, 60, 5),
];
/// `OMGd`: page 8 (`src/rcvraw.c:760`) and page 9 (`src/rcvraw.c:765`), `src/rcvraw.c:799`.
const D2_OMGD: [Part; 3] = [(D2_P8, 109, 3), (D2_P8, 120, 16), (D2_P9, 46, 5)];
/// `omg`: page 9 (`src/rcvraw.c:767`) and page 10 (`src/rcvraw.c:772`), `src/rcvraw.c:800`.
const D2_OMG: [Part; 3] = [(D2_P9, 99, 13), (D2_P9, 120, 14), (D2_P10, 46, 5)];

/// D2 fields of one page.
const D2_F0: [Part; 2] = [(D2_P3, 100, 12), (D2_P3, 120, 12)]; // src/rcvraw.c:719
const D2_F2: [Part; 2] = [(D2_P4, 72, 10), (D2_P4, 90, 1)]; // src/rcvraw.c:726
const D2_DELN: [Part; 1] = [(D2_P4, 96, 16)]; // src/rcvraw.c:727
const D2_M0: [Part; 3] = [(D2_P5, 50, 2), (D2_P5, 60, 22), (D2_P5, 90, 8)]; // src/rcvraw.c:734
const D2_CUS: [Part; 2] = [(D2_P5, 98, 14), (D2_P5, 120, 4)]; // src/rcvraw.c:735
const D2_SQRT_A: [Part; 3] = [(D2_P6, 76, 6), (D2_P6, 90, 22), (D2_P6, 120, 4)]; // src/rcvraw.c:742
const D2_CIS: [Part; 1] = [(D2_P7, 62, 18)]; // src/rcvraw.c:750
const D2_TOE: [Part; 2] = [(D2_P7, 80, 2), (D2_P7, 90, 15)]; // src/rcvraw.c:751
const D2_CRC: [Part; 2] = [(D2_P8, 65, 17), (D2_P8, 90, 1)]; // src/rcvraw.c:758
const D2_CRS: [Part; 1] = [(D2_P8, 91, 18)]; // src/rcvraw.c:759
const D2_OMG0: [Part; 3] = [(D2_P9, 51, 1), (D2_P9, 60, 22), (D2_P9, 90, 9)]; // src/rcvraw.c:766
const D2_IDOT: [Part; 2] = [(D2_P10, 51, 1), (D2_P10, 60, 13)]; // src/rcvraw.c:773

/// The step of the time of week from the page 1 to the page 3: 6 s, and from each page to the
/// next one after it: 3 s (C: `sow3!=sow1+6`, `sow4!=sow3+3` and so on, `src/rcvraw.c:782-783`).
const D2_SOW_STEP_FIRST: u32 = 6;
const D2_SOW_STEP: u32 = 3;

/// The pages of D2 after the page 1, in the order of the checks (C: `src/rcvraw.c:776-783`):
/// the row of the page and its number.
const D2_LATER_PAGES: [(usize, u32); 8] = [
    (D2_P3, 3),
    (D2_P4, 4),
    (D2_P5, 5),
    (D2_P6, 6),
    (D2_P7, 7),
    (D2_P8, 8),
    (D2_P9, 9),
    (D2_P10, 10),
];

// ----- Units and scales -----

/// Unit of `toc` and `toe` (s): `*8.0` (C: `src/rcvraw.c:565`, `597`, `712`, `751`).
const TOC_TOE_UNIT_S: u32 = 8;

/// The unit of a raw group delay: 0.1 ns, in the C order `raw*0.1*1E-9` (C:
/// `src/rcvraw.c:566-567`, `713-714`).
const TGD_UNIT_NS: f64 = 0.1;

/// Seconds in a nanosecond (C: `1E-9`, `src/rcvraw.c:566-567`, `713-714`).
const NS_TO_S: f64 = 1E-9;

/// Seconds of `toc` for one step of the issue of data: `iode=((int)(toc_bds/720.0))%240`
/// (C: `src/rcvraw.c:613`, `793`), the step and the modulus.
const IODE_STEP_S: u32 = 720;
const IODE_MODULUS: u32 = 240;

/// The `flag` of a record of D1 (IGSO and MEO: C `eph_bds.flag=1`, `src/rcvraw.c:620`) and of
/// D2 (GEO: C `eph_bds.flag=2`, `src/rcvraw.c:808`).
const FLAG_D1: i32 = 1;
const FLAG_D2: i32 = 2;

/// The `code` of a record: 0, the data source is unknown (C: `src/rcvraw.c:619`, `807`).
const CODE_UNKNOWN: i32 = 0;

/// The `fit` of a record: 0 (C: `eph_bds={0}`, `src/rcvraw.c:553`, `696`).
const FIT_NOT_USED: f64 = 0.0;

const P2_6: f64 = p2_neg(6);
const P2_19: f64 = p2_neg(19);
const P2_31: f64 = p2_neg(31);
const P2_33: f64 = p2_neg(33);
const P2_43: f64 = p2_neg(43);
const P2_50: f64 = p2_neg(50);
const P2_66: f64 = p2_neg(66);

/// The raw group delay (an integer of 0.1 ns) in s, in the C order `raw*0.1*1E-9`.
fn group_delay_s(raw: i32) -> f64 {
    f64::from(raw) * TGD_UNIT_NS * NS_TO_S
}

/// The values of a D1 or D2 message that the two decoders read; the rest of the record is
/// made by [`assemble`], so the two messages share the rules of the times.
struct Fields {
    /// `sow1`: the time of week of the first subframe (s).
    sow1: u32,
    /// `week`: the BeiDou week of the message.
    week: u32,
    svh: u32,
    iodc: u32,
    sva: u32,
    /// `toc` and `toe` as raw numbers of 8 s.
    toc_raw: u32,
    toe_raw: u32,
    tgd1: f64,
    tgd2: f64,
    f0: f64,
    f1: f64,
    f2: f64,
    deln: f64,
    cuc: f64,
    m0: f64,
    e: f64,
    cus: f64,
    crc: f64,
    crs: f64,
    sqrt_a: f64,
    i0: f64,
    cic: f64,
    omgd: f64,
    cis: f64,
    idot: f64,
    omg0: f64,
    omg: f64,
    flag: i32,
}

/// Makes the record from the fields: the check of `toc` against `toe`, `iode`, and the times.
///
/// C: `src/rcvraw.c:608-621` (D1) and `788-809` (D2). Gives `None` where C returns 0 (`toc`
/// is not `toe`).
fn assemble(fields: &Fields, satellite: Satellite) -> Option<Ephemeris> {
    // C: `toc_bds!=eph_bds.toes` (`src/rcvraw.c:608`, `788`); both are the raw number times 8.
    if fields.toc_raw != fields.toe_raw {
        return None;
    }
    let toc_s = fields.toc_raw * TOC_TOE_UNIT_S;
    let toes = f64::from(fields.toe_raw * TOC_TOE_UNIT_S);
    // C: `((int)(toc_bds/720.0))%240` (`src/rcvraw.c:613`): `toc` is a whole number of
    // seconds, so the integer division is the same.
    let iode = i32::try_from(toc_s / IODE_STEP_S % IODE_MODULUS).ok()?;
    // C: `ttr` from the week of the message, then the week of `toe` (`src/rcvraw.c:614-618`).
    let week = i32::try_from(fields.week).ok()?;
    let sow1 = f64::from(fields.sow1);
    let ttr = Time::from_bdt_week(week, sow1).ok()?.bdt_to_gps();
    let week = i32::try_from(week_of_toe(i64::from(week), sow1, toes)).ok()?;
    let toe = Time::from_bdt_week(week, toes).ok()?.bdt_to_gps();
    let toc = Time::from_bdt_week(week, f64::from(toc_s))
        .ok()?
        .bdt_to_gps();
    Some(Ephemeris {
        satellite,
        iode,
        iodc: i32::try_from(fields.iodc).ok()?,
        sva: u8::try_from(fields.sva).ok()?,
        svh: fields.svh,
        week,
        code: CODE_UNKNOWN,
        flag: fields.flag,
        toe,
        toc,
        ttr,
        a: fields.sqrt_a * fields.sqrt_a,
        e: fields.e,
        i0: fields.i0,
        omg0: fields.omg0,
        omg: fields.omg,
        m0: fields.m0,
        deln: fields.deln,
        omgd: fields.omgd,
        idot: fields.idot,
        crc: fields.crc,
        crs: fields.crs,
        cuc: fields.cuc,
        cus: fields.cus,
        cic: fields.cic,
        cis: fields.cis,
        toes,
        fit: FIT_NOT_USED,
        f0: fields.f0,
        f1: fields.f1,
        f2: fields.f2,
        group_delay: GroupDelay::BeiDou {
            tgd1: fields.tgd1,
            tgd2: fields.tgd2,
        },
    })
}

/// Reads the D1 subframes 1 to 3 of the buffer and makes the record.
///
/// C: `decode_bds_d1_eph`, `src/rcvraw.c:551-623`. Gives `None` where C returns 0: a
/// subframe number that is not the number of its row (`src/rcvraw.c:600`), a time of week that
/// is not 6 s after the one before (`src/rcvraw.c:604`), and `toc` that is not `toe`.
fn decode_d1(buff: &Buffer, satellite: Satellite) -> Option<Ephemeris> {
    // Subframe 1 (`src/rcvraw.c:558-570`).
    let frn1 = unsigned(buff, frn_part(D1_SF1))?;
    let sow1 = unsigned(buff, sow_parts(D1_SF1))?;
    let svh = unsigned(buff, D1_SVH)?;
    let iodc = unsigned(buff, D1_AODC)?;
    let sva = unsigned(buff, D1_URAI)?;
    let week = unsigned(buff, D1_WEEK)?;
    let toc_raw = unsigned(buff, D1_TOC)?;
    let tgd1 = group_delay_s(signed(buff, D1_TGD1)?);
    let tgd2 = group_delay_s(signed(buff, D1_TGD2)?);
    let f2 = f64::from(signed(buff, D1_F2)?) * P2_66;
    let f0 = f64::from(signed(buff, D1_F0)?) * P2_33;
    let f1 = f64::from(signed(buff, D1_F1)?) * P2_50;

    // Subframe 2 (`src/rcvraw.c:572-584`).
    let frn2 = unsigned(buff, frn_part(D1_SF2))?;
    let sow2 = unsigned(buff, sow_parts(D1_SF2))?;
    let deln = f64::from(signed(buff, D1_DELN)?) * P2_43 * SC2RAD;
    let cuc = f64::from(signed(buff, D1_CUC)?) * P2_31;
    let m0 = f64::from(signed(buff, D1_M0)?) * P2_31 * SC2RAD;
    let e = f64::from(unsigned(buff, D1_E)?) * P2_33;
    let cus = f64::from(signed(buff, D1_CUS)?) * P2_31;
    let crc = f64::from(signed(buff, D1_CRC)?) * P2_6;
    let crs = f64::from(signed(buff, D1_CRS)?) * P2_6;
    let sqrt_a = f64::from(unsigned(buff, D1_SQRT_A)?) * P2_19;

    // Subframe 3 (`src/rcvraw.c:586-597`).
    let frn3 = unsigned(buff, frn_part(D1_SF3))?;
    let sow3 = unsigned(buff, sow_parts(D1_SF3))?;
    let toe_raw = unsigned(buff, D1_TOE)?;
    let i0 = f64::from(signed(buff, D1_I0)?) * P2_31 * SC2RAD;
    let cic = f64::from(signed(buff, D1_CIC)?) * P2_31;
    let omgd = f64::from(signed(buff, D1_OMGD)?) * P2_43 * SC2RAD;
    let cis = f64::from(signed(buff, D1_CIS)?) * P2_31;
    let idot = f64::from(signed(buff, D1_IDOT)?) * P2_43 * SC2RAD;
    let omg0 = f64::from(signed(buff, D1_OMG0)?) * P2_31 * SC2RAD;
    let omg = f64::from(signed(buff, D1_OMG)?) * P2_31 * SC2RAD;

    // The subframe numbers and the times of week (`src/rcvraw.c:600-607`).
    if (frn1, frn2, frn3) != (1, 2, 3) {
        return None;
    }
    if sow2 != sow1 + D1_SOW_STEP || sow3 != sow2 + D1_SOW_STEP {
        return None;
    }
    assemble(
        &Fields {
            sow1,
            week,
            svh,
            iodc,
            sva,
            toc_raw,
            toe_raw,
            tgd1,
            tgd2,
            f0,
            f1,
            f2,
            deln,
            cuc,
            m0,
            e,
            cus,
            crc,
            crs,
            sqrt_a,
            i0,
            cic,
            omgd,
            cis,
            idot,
            omg0,
            omg,
            flag: FLAG_D1,
        },
        satellite,
    )
}

/// Reads the D2 pages 1 and 3 to 10 of the buffer and makes the record.
///
/// C: `decode_bds_d2_eph`, `src/rcvraw.c:694-811`. Gives `None` where C returns 0: a page
/// number that is not the number of its row (`src/rcvraw.c:776-781`), a time of week that is
/// not 6 s after the page 1 for the page 3 and 3 s after the page before for the others
/// (`src/rcvraw.c:782-787`), and `toc` that is not `toe`. The page 2 is not read.
fn decode_d2(buff: &Buffer, satellite: Satellite) -> Option<Ephemeris> {
    // The page numbers and the times of week (`src/rcvraw.c:776-787`), page 1 first.
    if unsigned(buff, pgn_part(D2_P1))? != D2_FIRST_PAGE {
        return None;
    }
    let sow1 = unsigned(buff, sow_parts(D2_P1))?;
    let mut sow = sow1;
    let mut step = D2_SOW_STEP_FIRST;
    for (row, page) in D2_LATER_PAGES {
        if unsigned(buff, pgn_part(row))? != page {
            return None;
        }
        let next = unsigned(buff, sow_parts(row))?;
        if next != sow + step {
            return None;
        }
        sow = next;
        step = D2_SOW_STEP;
    }

    // Page 1 (`src/rcvraw.c:705-714`).
    let svh = unsigned(buff, D2_SVH)?;
    let iodc = unsigned(buff, D2_AODC)?;
    let sva = unsigned(buff, D2_URAI)?;
    let week = unsigned(buff, D2_WEEK)?;
    let toc_raw = unsigned(buff, D2_TOC)?;
    let tgd1 = group_delay_s(signed(buff, D2_TGD1)?);
    let tgd2 = group_delay_s(signed(buff, D2_TGD2)?);

    // Pages 3 to 10 (`src/rcvraw.c:716-773`), with the joins of `src/rcvraw.c:794-800`.
    let f0 = f64::from(signed(buff, D2_F0)?) * P2_33;
    let f1 = f64::from(signed(buff, D2_F1)?) * P2_50;
    let f2 = f64::from(signed(buff, D2_F2)?) * P2_66;
    let deln = f64::from(signed(buff, D2_DELN)?) * P2_43 * SC2RAD;
    let cuc = f64::from(signed(buff, D2_CUC)?) * P2_31;
    let m0 = f64::from(signed(buff, D2_M0)?) * P2_31 * SC2RAD;
    let cus = f64::from(signed(buff, D2_CUS)?) * P2_31;
    let e = f64::from(unsigned(buff, D2_E)?) * P2_33;
    let sqrt_a = f64::from(unsigned(buff, D2_SQRT_A)?) * P2_19;
    let cic = f64::from(signed(buff, D2_CIC)?) * P2_31;
    let cis = f64::from(signed(buff, D2_CIS)?) * P2_31;
    let toe_raw = unsigned(buff, D2_TOE)?;
    let i0 = f64::from(signed(buff, D2_I0)?) * P2_31 * SC2RAD;
    let crc = f64::from(signed(buff, D2_CRC)?) * P2_6;
    let crs = f64::from(signed(buff, D2_CRS)?) * P2_6;
    let omgd = f64::from(signed(buff, D2_OMGD)?) * P2_43 * SC2RAD;
    let omg0 = f64::from(signed(buff, D2_OMG0)?) * P2_31 * SC2RAD;
    let omg = f64::from(signed(buff, D2_OMG)?) * P2_31 * SC2RAD;
    let idot = f64::from(signed(buff, D2_IDOT)?) * P2_43 * SC2RAD;
    assemble(
        &Fields {
            sow1,
            week,
            svh,
            iodc,
            sva,
            toc_raw,
            toe_raw,
            tgd1,
            tgd2,
            f0,
            f1,
            f2,
            deln,
            cuc,
            m0,
            e,
            cus,
            crc,
            crs,
            sqrt_a,
            i0,
            cic,
            omgd,
            cis,
            idot,
            omg0,
            omg,
            flag: FLAG_D2,
        },
        satellite,
    )
}

/// The state of one satellite: the rows and the last record (C: `raw->subfrm[sat-1]` and
/// `raw->nav.eph[sat-1]`; `None` is the zero `toe` of C that no record has).
#[derive(Clone, Debug)]
struct SatelliteState {
    buffer: Buffer,
    last: Option<Ephemeris>,
}

impl SatelliteState {
    fn new() -> SatelliteState {
        SatelliteState {
            buffer: [0; BUFFER_BYTES],
            last: None,
        }
    }
}

/// Decoder state of the BeiDou D1 and D2 messages: the rows and the last ephemeris of every
/// satellite.
#[derive(Clone, Debug, Default)]
pub struct BeidouNav {
    /// Indexed by the PRN.
    satellites: BTreeMap<u8, SatelliteState>,
}

impl BeidouNav {
    /// A decoder with no data.
    pub fn new() -> BeidouNav {
        BeidouNav::default()
    }

    /// Takes the ten words of one subframe of `satellite`.
    ///
    /// Each word is a 32-bit value as UBX-RXM-SFRBX delivers it: the low 30 bits are the bits
    /// of the message word, the two top bits are not used. C: `decode_cnav`,
    /// `src/rcv/ublox.c:1047-1108`, in this order:
    ///
    /// - `None` for a satellite that is not a BeiDou satellite;
    /// - a subframe id (3 bits at bit 15) outside 1 to 5 gives `None` (KB4);
    /// - a satellite that is not a GEO ([`is_geo`]) sends D1: the subframes 1 to 3 are stored
    ///   in the row `id - 1`, only the subframe 3 can give a result, and the subframes 4 and 5
    ///   give `None` and are not stored (KB3);
    /// - a GEO satellite sends D2: only the subframe 1 is used, its page number (4 bits at bit
    ///   42) must be 1 to 10 (else `None` and nothing is stored), the subframe is stored in
    ///   the row `page - 1`, and only the page 10 can give a result; the other subframes give
    ///   `None` and are not stored (KB3);
    /// - the result is a [`NavEvent::Ephemeris`] when the subframes or pages are consistent
    ///   (their numbers, their times of week and `toc` equal to `toe`, see the module
    ///   documentation) and the `toe` of the record differs from the `toe` of the last record
    ///   of the satellite (`src/rcv/ublox.c:1100-1107`, KB6).
    ///
    /// The rows that no subframe replaced stay in the buffer. This is the C memory of earlier
    /// messages, and the decoder keeps it as C does.
    pub fn push(
        &mut self,
        satellite: Satellite,
        words: &[u32; WORDS_PER_SUBFRAME],
    ) -> Option<NavEvent> {
        if satellite.system() != System::BeiDou {
            return None;
        }
        // The ten words, 30 bits each (`src/rcv/ublox.c:1058-1060`).
        let mut subframe = [0_u8; ROW_BYTES];
        for (index, word) in words.iter().enumerate() {
            set_bitu(
                &mut subframe,
                PACKED_WORD_BITS * index,
                PACKED_WORD_BITS,
                *word,
            )?;
        }
        let id = get_bitu(&subframe, SUBFRAME_ID_AT, SUBFRAME_ID_BITS)?;
        if !(MIN_SUBFRAME_ID..=MAX_SUBFRAME_ID).contains(&id) {
            return None;
        }
        let geo = is_geo(satellite.prn());
        // The row of the subframe and whether it starts the decoder.
        let (row, decode) = if geo {
            if id != D2_EPHEMERIS_ID {
                return None;
            }
            let page = get_bitu(&subframe, D2_PAGE_AT, D2_PAGE_BITS)?;
            if !(D2_FIRST_PAGE..=D2_LAST_PAGE).contains(&page) {
                return None;
            }
            (page - D2_FIRST_PAGE, page == D2_LAST_PAGE)
        } else {
            if id > D1_LAST_ID {
                return None;
            }
            (id - MIN_SUBFRAME_ID, id == D1_LAST_ID)
        };
        let at = usize::try_from(row).ok()? * ROW_BYTES;
        let state = self
            .satellites
            .entry(satellite.prn())
            .or_insert_with(SatelliteState::new);
        state.buffer[at..at + ROW_BYTES].copy_from_slice(&subframe);
        if !decode {
            return None;
        }
        let eph = if geo {
            decode_d2(&state.buffer, satellite)?
        } else {
            decode_d1(&state.buffer, satellite)?
        };
        // C: `timediff(eph.toe,raw->nav.eph[sat-1].toe)==0.0` (`src/rcv/ublox.c:1101`).
        if let Some(last) = &state.last
            && eph.toe - last.toe == 0.0
        {
            return None;
        }
        state.last = Some(eph.clone());
        Some(NavEvent::Ephemeris(eph))
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::navmsg::bits::test_support::{PI_IS, scaled};

    // The test frames are made by an encoder that is written from the layout of the C code
    // (`src/rcvraw.c:551-623` for D1 and `694-811` for D2), as a row, a bit position and a width
    // for each part of each field (the row k is `i=8*38*k`), and from the packing of C
    // `decode_cnav` (the ten words of 30 bits, `src/rcv/ublox.c:1058-1060`). It uses no
    // constant of the decoder. Layout from C only: the BeiDou interface control document was
    // not read (see the module documentation).
    //
    // The expected values of a record are the chosen integers times the exact power of two of
    // the C code (`src/rtklib.h:534-557`, `src/rcvraw.c:57-62`), times the pi of `SC2RAD`
    // (`src/rtklib.h:90`) for a semi-circle, in the order of C; the group delays are the
    // integer times 0.1 times 1E-9 (`src/rcvraw.c:566-567`). The times are worked out by hand
    // below.
    //
    // The integers of the record A are bit patterns (see `D1_TABLE` and `D2_TABLE`). Every
    // signed field has its sign bit set, every unsigned field its top bit, every part of a
    // split field is non-zero and parts of equal width have other values. The record B has
    // the complement of every pattern: the sign and the top bit are clear and the parts have
    // other values.

    /// The weeks from the GPS origin (1980-01-06) to the BeiDou origin (2006-01-01): 9492 days
    /// of 7 per week (C: `gpst0` and `bdt0`, `src/rtkcmn.c:167`, `169`).
    const GPS_WEEK_OF_BDT_ORIGIN: i32 = 1356;

    /// BDT is 14 s behind GPS time (C: `src/rtkcmn.c:1950`, `1960`).
    const GPS_MINUS_BDT_S: f64 = 14.0;

    /// The time of a BDT week and time of week, by hand, as the GPS time of the record.
    fn gps_time(bdt_week: i64, bdt_sow: f64) -> Time {
        Time::from_gps_week(
            i32::try_from(bdt_week).unwrap() + GPS_WEEK_OF_BDT_ORIGIN,
            bdt_sow + GPS_MINUS_BDT_S,
        )
        .unwrap()
    }

    /// Which of the two records.
    #[derive(Clone, Copy, PartialEq)]
    enum Variant {
        A,
        B,
    }

    /// The integer of a field of `width` bits: the pattern in the record A, its complement in
    /// the record B; two's complement for a signed field.
    fn pick(variant: Variant, width: u32, signed: bool, pattern: u64) -> i64 {
        let mask = (1_u64 << width) - 1;
        let bits = if variant == Variant::A {
            pattern
        } else {
            !pattern & mask
        };
        if signed && bits >> (width - 1) == 1 {
            bits as i64 - (1_i64 << width)
        } else {
            bits as i64
        }
    }

    /// One part of a field of the encoder: the row, the bit position in the row, the width.
    type TestPart = (usize, usize, usize);

    /// A field that the encoder wrote: the widths of its parts, its width and its integer.
    struct Put {
        widths: Vec<usize>,
        width: usize,
        raw: i64,
    }

    /// The 10 rows of 300 bits (30 bits of 10 words), as C keeps the rows. A bit that no field
    /// covers (the parity bits too) holds junk.
    struct Rows {
        bits: [[bool; 300]; 10],
        log: Vec<Put>,
    }

    impl Rows {
        fn new() -> Rows {
            let mut bits = [[false; 300]; 10];
            for (row, row_bits) in bits.iter_mut().enumerate() {
                for (index, bit) in row_bits.iter_mut().enumerate() {
                    *bit = (row + index) % 3 == 0;
                }
            }
            Rows {
                bits,
                log: Vec::new(),
            }
        }

        /// Writes the low bits of `raw` (two's complement) over the parts, the most significant
        /// part first.
        fn write(&mut self, parts: &[TestPart], raw: i64) -> usize {
            let width: usize = parts.iter().map(|part| part.2).sum();
            assert!((-(1_i64 << width)..(1_i64 << width)).contains(&raw));
            let mut k = 0;
            for (row, pos, len) in parts {
                for bit in 0..*len {
                    self.bits[*row][pos + bit] = (raw as u64 >> (width - 1 - k)) & 1 == 1;
                    k += 1;
                }
            }
            width
        }

        /// A field of the record: it is also logged for the check of the design of the data.
        fn put(&mut self, parts: &[TestPart], raw: i64) {
            let width = self.write(parts, raw);
            let widths = parts.iter().map(|part| part.2).collect();
            self.log.push(Put { widths, width, raw });
        }

        /// A field that has a fixed value (a number or a time of week of a chain).
        fn put_fixed(&mut self, parts: &[TestPart], raw: i64) {
            self.write(parts, raw);
        }

        /// The ten words of a row as a receiver delivers them: the 30 bits and two junk bits
        /// on top.
        fn words(&self, row: usize) -> [u32; 10] {
            let mut words = [0_u32; 10];
            for (n, word) in words.iter_mut().enumerate() {
                let mut data = 0_u32;
                for k in 0..30 {
                    data = (data << 1) | u32::from(self.bits[row][n * 30 + k]);
                }
                let top = if n % 2 == 0 { 0b11 } else { 0b10 };
                *word = (top << 30) | data;
            }
            words
        }
    }

    /// The part of a time of week (8 and 12 bits) of a row.
    fn sow(row: usize) -> [TestPart; 2] {
        [(row, 18, 8), (row, 30, 12)]
    }

    /// The integers of a D1 message (the fields of `decode_bds_d1_eph`).
    #[derive(Clone)]
    struct D1Raw {
        sow1: i64,
        week: i64,
        svh: i64,
        aodc: i64,
        urai: i64,
        toc: i64,
        tgd1: i64,
        tgd2: i64,
        f2: i64,
        f0: i64,
        f1: i64,
        deln: i64,
        cuc: i64,
        m0: i64,
        e: i64,
        cus: i64,
        crc: i64,
        crs: i64,
        sqrt_a: i64,
        toe: i64,
        i0: i64,
        cic: i64,
        omgd: i64,
        cis: i64,
        idot: i64,
        omg0: i64,
        omg: i64,
    }

    /// The patterns of the record A of D1: `(width, signed, pattern)`.
    fn d1_raw(v: Variant) -> D1Raw {
        let p = |width, signed, pattern| pick(v, width, signed, pattern);
        D1Raw {
            sow1: p(20, false, 0x8C4A5),
            week: p(13, false, 0x15A3),
            svh: p(1, false, 1),
            aodc: p(5, false, 0b10110),
            urai: p(4, false, 0b1010),
            toc: p(17, false, 0x12345),
            tgd1: p(10, true, 0x2B5),
            tgd2: p(10, true, 0x2D3),
            f2: p(11, true, 0x5A7),
            f0: p(24, true, 0x9A_3C5E),
            f1: p(22, true, 0x2B_4D79),
            deln: p(16, true, 0xA5C3),
            cuc: p(18, true, 0x2_B7E1),
            m0: p(32, true, 0xB2C4_5E19),
            e: p(32, false, 0x8C3A_71D5),
            cus: p(18, true, 0x2_C5A3),
            crc: p(18, true, 0x3_A5C7),
            crs: p(18, true, 0x2_E1B9),
            sqrt_a: p(32, false, 0xA1B2_C3D4),
            toe: p(17, false, 0x12345),
            i0: p(32, true, 0x9C3E_5A71),
            cic: p(18, true, 0x2_A4D1),
            omgd: p(24, true, 0xC5_A3E7),
            cis: p(18, true, 0x2_D6B5),
            idot: p(14, true, 0x2A55),
            omg0: p(32, true, 0xE3A5_91C7),
            omg: p(32, true, 0xD4B6_1F2A),
        }
    }

    /// The three D1 subframes of a record as rows 0 to 2 (the layout of `src/rcvraw.c:558-597`:
    /// the row, the bit position and the width of every part).
    fn d1_rows(raw: &D1Raw) -> Rows {
        let mut r = Rows::new();
        // The subframe numbers (559, 573, 587) and the times of week (560, 574, 588).
        for (row, number) in [(0, 1), (1, 2), (2, 3)] {
            r.put_fixed(&[(row, 15, 3)], number);
        }
        r.put(&sow(0), raw.sow1);
        r.put_fixed(&sow(1), raw.sow1 + 6);
        r.put_fixed(&sow(2), raw.sow1 + 12);
        // Subframe 1 (561-570).
        r.put(&[(0, 42, 1)], raw.svh);
        r.put(&[(0, 43, 5)], raw.aodc);
        r.put(&[(0, 48, 4)], raw.urai);
        r.put(&[(0, 60, 13)], raw.week);
        r.put(&[(0, 73, 9), (0, 90, 8)], raw.toc);
        r.put(&[(0, 98, 10)], raw.tgd1);
        r.put(&[(0, 108, 4), (0, 120, 6)], raw.tgd2);
        r.put(&[(0, 214, 11)], raw.f2);
        r.put(&[(0, 225, 7), (0, 240, 17)], raw.f0);
        r.put(&[(0, 257, 5), (0, 270, 17)], raw.f1);
        // Subframe 2 (575-583); `toe` is the 2 high bits here and 15 low bits in subframe 3.
        r.put(&[(1, 42, 10), (1, 60, 6)], raw.deln);
        r.put(&[(1, 66, 16), (1, 90, 2)], raw.cuc);
        r.put(&[(1, 92, 20), (1, 120, 12)], raw.m0);
        r.put(&[(1, 132, 10), (1, 150, 22)], raw.e);
        r.put(&[(1, 180, 18)], raw.cus);
        r.put(&[(1, 198, 4), (1, 210, 14)], raw.crc);
        r.put(&[(1, 224, 8), (1, 240, 10)], raw.crs);
        r.put(&[(1, 250, 12), (1, 270, 20)], raw.sqrt_a);
        r.put(&[(1, 290, 2), (2, 42, 10), (2, 60, 5)], raw.toe);
        // Subframe 3 (589-596).
        r.put(&[(2, 65, 17), (2, 90, 15)], raw.i0);
        r.put(&[(2, 105, 7), (2, 120, 11)], raw.cic);
        r.put(&[(2, 131, 11), (2, 150, 13)], raw.omgd);
        r.put(&[(2, 163, 9), (2, 180, 9)], raw.cis);
        r.put(&[(2, 189, 13), (2, 210, 1)], raw.idot);
        r.put(&[(2, 211, 21), (2, 240, 11)], raw.omg0);
        r.put(&[(2, 251, 11), (2, 270, 21)], raw.omg);
        r
    }

    /// The integers of a D2 message (the fields of `decode_bds_d2_eph`).
    #[derive(Clone)]
    struct D2Raw {
        sow1: i64,
        week: i64,
        svh: i64,
        aodc: i64,
        urai: i64,
        toc: i64,
        tgd1: i64,
        tgd2: i64,
        f0: i64,
        f1: i64,
        f2: i64,
        deln: i64,
        cuc: i64,
        m0: i64,
        cus: i64,
        e: i64,
        sqrt_a: i64,
        cic: i64,
        cis: i64,
        toe: i64,
        i0: i64,
        crc: i64,
        crs: i64,
        omgd: i64,
        omg0: i64,
        omg: i64,
        idot: i64,
    }

    fn d2_raw(v: Variant) -> D2Raw {
        let p = |width, signed, pattern| pick(v, width, signed, pattern);
        D2Raw {
            sow1: p(20, false, 0x8C4A5),
            week: p(13, false, 0x15A3),
            svh: p(1, false, 1),
            aodc: p(5, false, 0b10110),
            urai: p(4, false, 0b1010),
            toc: p(17, false, 0x12345),
            tgd1: p(10, true, 0x2B5),
            tgd2: p(10, true, 0x2D3),
            f0: p(24, true, 0x9A_3C5E),
            f1: p(22, true, 0x2B_4D79),
            f2: p(11, true, 0x5A7),
            deln: p(16, true, 0xA5C3),
            cuc: p(18, true, 0x2_B7E1),
            m0: p(32, true, 0xB2C4_5E19),
            cus: p(18, true, 0x2_C5A3),
            e: p(32, false, 0x8C3A_71D5),
            sqrt_a: p(32, false, 0xA1B2_C3D4),
            cic: p(18, true, 0x2_A4D1),
            cis: p(18, true, 0x2_D6B5),
            toe: p(17, false, 0x12345),
            i0: p(32, true, 0x9C3E_5A71),
            crc: p(18, true, 0x3_A5C7),
            crs: p(18, true, 0x2_E1B9),
            omgd: p(24, true, 0xC5_A3E7),
            omg0: p(32, true, 0xE3A5_91C7),
            omg: p(32, true, 0xD4B6_1F2A),
            idot: p(14, true, 0x2A55),
        }
    }

    /// The D2 pages of a record as rows 0 to 9 (the layout of `src/rcvraw.c:705-773`). Every
    /// row has the subframe number 1 and its page number; the page 2 (row 1) is not read and
    /// holds junk apart from these two.
    fn d2_rows(raw: &D2Raw) -> Rows {
        let mut r = Rows::new();
        for row in 0..10 {
            r.put_fixed(&[(row, 15, 3)], 1);
            r.put_fixed(&[(row, 42, 4)], row as i64 + 1);
        }
        // Times of week: page 1, then page 3 at +6 s and each next page at +3 s (782-783).
        r.put(&sow(0), raw.sow1);
        for (row, step) in [
            (2, 6),
            (3, 9),
            (4, 12),
            (5, 15),
            (6, 18),
            (7, 21),
            (8, 24),
            (9, 27),
        ] {
            r.put_fixed(&sow(row), raw.sow1 + step);
        }
        // Page 1 (706-714).
        r.put(&[(0, 46, 1)], raw.svh);
        r.put(&[(0, 47, 5)], raw.aodc);
        r.put(&[(0, 60, 4)], raw.urai);
        r.put(&[(0, 64, 13)], raw.week);
        r.put(&[(0, 77, 5), (0, 90, 12)], raw.toc);
        r.put(&[(0, 102, 10)], raw.tgd1);
        r.put(&[(0, 120, 10)], raw.tgd2);
        // Page 3 (719-720), page 4 (725-728), page 5 (733-736).
        r.put(&[(2, 100, 12), (2, 120, 12)], raw.f0);
        r.put(&[(2, 132, 4), (3, 46, 6), (3, 60, 12)], raw.f1);
        r.put(&[(3, 72, 10), (3, 90, 1)], raw.f2);
        r.put(&[(3, 96, 16)], raw.deln);
        r.put(&[(3, 120, 14), (4, 46, 4)], raw.cuc);
        r.put(&[(4, 50, 2), (4, 60, 22), (4, 90, 8)], raw.m0);
        r.put(&[(4, 98, 14), (4, 120, 4)], raw.cus);
        // Page 5 high part and page 6 (741-743): `e` over two pages.
        r.put(&[(4, 124, 10), (5, 46, 6), (5, 60, 16)], raw.e);
        r.put(&[(5, 76, 6), (5, 90, 22), (5, 120, 4)], raw.sqrt_a);
        // Page 6 high part and page 7 (743, 749-752).
        r.put(&[(5, 124, 10), (6, 46, 6), (6, 60, 2)], raw.cic);
        r.put(&[(6, 62, 18)], raw.cis);
        r.put(&[(6, 80, 2), (6, 90, 15)], raw.toe);
        // Page 7 high part and page 8 (752-760).
        r.put(&[(6, 105, 7), (6, 120, 14), (7, 46, 6), (7, 60, 5)], raw.i0);
        r.put(&[(7, 65, 17), (7, 90, 1)], raw.crc);
        r.put(&[(7, 91, 18)], raw.crs);
        r.put(&[(7, 109, 3), (7, 120, 16), (8, 46, 5)], raw.omgd);
        // Page 9 (766-767) and page 10 (772-773).
        r.put(&[(8, 51, 1), (8, 60, 22), (8, 90, 9)], raw.omg0);
        r.put(&[(8, 99, 13), (8, 120, 14), (9, 46, 5)], raw.omg);
        r.put(&[(9, 51, 1), (9, 60, 13)], raw.idot);
        r
    }

    /// The words of the D1 subframes 1 to 3 of the record A, for the tests of the UBX dispatch.
    pub(crate) fn d1_sample() -> [[u32; 10]; 3] {
        let rows = d1_rows(&d1_raw(Variant::A));
        [rows.words(0), rows.words(1), rows.words(2)]
    }

    /// The words of the D2 pages 1 to 10 of the record A, for the tests of the UBX dispatch.
    pub(crate) fn d2_sample() -> [[u32; 10]; 10] {
        let rows = d2_rows(&d2_raw(Variant::A));
        std::array::from_fn(|row| rows.words(row))
    }

    fn sat(prn: u8) -> Satellite {
        Satellite::new(System::BeiDou, prn).unwrap()
    }

    /// Pushes the words and gives the event.
    fn push(decoder: &mut BeidouNav, prn: u8, words: &[u32; 10]) -> Option<NavEvent> {
        decoder.push(sat(prn), words)
    }

    fn ephemeris(event: Option<NavEvent>) -> Ephemeris {
        match event {
            Some(NavEvent::Ephemeris(eph)) => eph,
            other => panic!("expected an ephemeris, got {other:?}"),
        }
    }

    /// Pushes the three D1 subframes of the rows in order; the first two give nothing.
    fn push_d1(decoder: &mut BeidouNav, prn: u8, rows: &Rows) -> Option<NavEvent> {
        assert!(push(decoder, prn, &rows.words(0)).is_none());
        assert!(push(decoder, prn, &rows.words(1)).is_none());
        push(decoder, prn, &rows.words(2))
    }

    /// Pushes the D2 pages 1 to 10 in order; the first nine give nothing (page 2 included).
    fn push_d2(decoder: &mut BeidouNav, prn: u8, rows: &Rows) -> Option<NavEvent> {
        for row in 0..9 {
            assert!(
                push(decoder, prn, &rows.words(row)).is_none(),
                "page {}",
                row + 1
            );
        }
        push(decoder, prn, &rows.words(9))
    }

    /// The group delay as C prints it: the integer times 0.1 times 1E-9 (`src/rcvraw.c:566`).
    fn tgd(raw: i64) -> f64 {
        raw as f64 * 0.1 * 1E-9
    }

    /// A semi-circle field: the scaled integer times pi (`getbits*P2_n*SC2RAD`).
    fn semicircles(raw: i64, n: i32) -> f64 {
        scaled(raw, n) * PI_IS
    }

    /// Checks the fields that D1 and D2 have in common against the integers, by the C lines
    /// of the two functions. The times are checked apart.
    #[allow(
        clippy::too_many_arguments,
        reason = "the integers of the record, one by one"
    )]
    fn assert_common(
        eph: &Ephemeris,
        flag: i32,
        iodc_svh_sva_week: [i64; 4],
        tgds: [i64; 2],
        toe_raw: i64,
        sqrt_a: i64,
    ) {
        let [aodc, svh, urai, _week] = iodc_svh_sva_week;
        assert_eq!(eph.iodc, aodc as i32);
        assert_eq!(eph.svh, svh as u32);
        assert_eq!(eph.sva, urai as u8);
        assert_eq!(eph.code, 0);
        assert_eq!(eph.flag, flag);
        assert_eq!(eph.fit, 0.0);
        assert_eq!(
            eph.group_delay,
            GroupDelay::BeiDou {
                tgd1: tgd(tgds[0]),
                tgd2: tgd(tgds[1]),
            }
        );
        assert_eq!(eph.toes, (toe_raw * 8) as f64);
        let root = scaled(sqrt_a, -19);
        assert_eq!(eph.a, root * root);
    }

    /// The times of a record: `week` is the BDT week of the message and `shift` the change of
    /// the week of `toe` (by hand). `ttr` is in the week of the message.
    fn assert_times(eph: &Ephemeris, week: i64, sow1: i64, toe_raw: i64, shift: i64) {
        let toes = (toe_raw * 8) as f64;
        assert_eq!(eph.ttr, gps_time(week, sow1 as f64));
        assert_eq!(eph.toe, gps_time(week + shift, toes));
        assert_eq!(eph.toc, gps_time(week + shift, toes));
        assert_eq!(i64::from(eph.week), week + shift);
    }

    /// The `iode` of C 613: `((int)(toc/720.0))%240` by hand.
    fn iode(toc_raw: i64) -> i32 {
        (toc_raw * 8 / 720 % 240) as i32
    }

    /// Checks every field of a D1 record against the integers (`src/rcvraw.c:559-620`).
    fn assert_d1(eph: &Ephemeris, raw: &D1Raw, prn: u8) {
        assert_eq!(eph.satellite, sat(prn));
        assert_common(
            eph,
            1,
            [raw.aodc, raw.svh, raw.urai, raw.week],
            [raw.tgd1, raw.tgd2],
            raw.toe,
            raw.sqrt_a,
        );
        assert_times(eph, raw.week, raw.sow1, raw.toe, 0);
        assert_eq!(eph.iode, iode(raw.toc));
        assert_eq!(eph.f2, scaled(raw.f2, -66));
        assert_eq!(eph.f0, scaled(raw.f0, -33));
        assert_eq!(eph.f1, scaled(raw.f1, -50));
        assert_eq!(eph.deln, semicircles(raw.deln, -43));
        assert_eq!(eph.cuc, scaled(raw.cuc, -31));
        assert_eq!(eph.m0, semicircles(raw.m0, -31));
        assert_eq!(eph.e, scaled(raw.e, -33));
        assert_eq!(eph.cus, scaled(raw.cus, -31));
        assert_eq!(eph.crc, scaled(raw.crc, -6));
        assert_eq!(eph.crs, scaled(raw.crs, -6));
        assert_eq!(eph.i0, semicircles(raw.i0, -31));
        assert_eq!(eph.cic, scaled(raw.cic, -31));
        assert_eq!(eph.omgd, semicircles(raw.omgd, -43));
        assert_eq!(eph.cis, scaled(raw.cis, -31));
        assert_eq!(eph.idot, semicircles(raw.idot, -43));
        assert_eq!(eph.omg0, semicircles(raw.omg0, -31));
        assert_eq!(eph.omg, semicircles(raw.omg, -31));
    }

    /// Checks every field of a D2 record against the integers (`src/rcvraw.c:706-808`).
    fn assert_d2(eph: &Ephemeris, raw: &D2Raw, prn: u8) {
        assert_eq!(eph.satellite, sat(prn));
        assert_common(
            eph,
            2,
            [raw.aodc, raw.svh, raw.urai, raw.week],
            [raw.tgd1, raw.tgd2],
            raw.toe,
            raw.sqrt_a,
        );
        assert_times(eph, raw.week, raw.sow1, raw.toe, 0);
        assert_eq!(eph.iode, iode(raw.toc));
        assert_eq!(eph.f0, scaled(raw.f0, -33));
        assert_eq!(eph.f1, scaled(raw.f1, -50));
        assert_eq!(eph.f2, scaled(raw.f2, -66));
        assert_eq!(eph.deln, semicircles(raw.deln, -43));
        assert_eq!(eph.cuc, scaled(raw.cuc, -31));
        assert_eq!(eph.m0, semicircles(raw.m0, -31));
        assert_eq!(eph.cus, scaled(raw.cus, -31));
        // KB2: `e` is unsigned although the high part is signed in C (736, 796).
        assert_eq!(eph.e, scaled(raw.e, -33));
        assert_eq!(eph.cic, scaled(raw.cic, -31));
        assert_eq!(eph.cis, scaled(raw.cis, -31));
        assert_eq!(eph.i0, semicircles(raw.i0, -31));
        assert_eq!(eph.crc, scaled(raw.crc, -6));
        assert_eq!(eph.crs, scaled(raw.crs, -6));
        assert_eq!(eph.omgd, semicircles(raw.omgd, -43));
        assert_eq!(eph.omg0, semicircles(raw.omg0, -31));
        assert_eq!(eph.omg, semicircles(raw.omg, -31));
        assert_eq!(eph.idot, semicircles(raw.idot, -43));
    }

    /// The design of the data: the integers of the record A and B of a field have the same
    /// parts; in A every part is non-zero, in A and B the parts of equal width differ, and the
    /// sign bit (signed) or the top bit (unsigned) is set in A and clear in B.
    fn assert_design(a: &[Put], b: &[Put]) {
        assert_eq!(a.len(), b.len());
        for (a, b) in a.iter().zip(b) {
            assert_eq!(a.widths, b.widths);
            for put in [a, b] {
                let bits = put.raw as u64 & ((1_u64 << put.width) - 1);
                let mut shift = put.width;
                let mut seen = Vec::new();
                for width in &put.widths {
                    shift -= width;
                    let part = (bits >> shift) & ((1_u64 << width) - 1);
                    if std::ptr::eq(put, a) {
                        assert_ne!(part, 0, "a zero part in A");
                    }
                    assert!(!seen.contains(&(*width, part)), "equal parts");
                    seen.push((*width, part));
                }
            }
            let top = |put: &Put| (put.raw as u64 >> (put.width - 1)) & 1;
            assert_eq!((top(a), top(b)), (1, 0));
        }
    }

    /// The patterns cover the sign and the top bit, and every part of every split field
    /// (the design of the data, see the top of the module).
    #[test]
    fn the_two_records_have_the_designed_integers() {
        assert_design(
            &d1_rows(&d1_raw(Variant::A)).log,
            &d1_rows(&d1_raw(Variant::B)).log,
        );
        assert_design(
            &d2_rows(&d2_raw(Variant::A)).log,
            &d2_rows(&d2_raw(Variant::B)).log,
        );
    }

    /// Every part of every field lies in the data bits of one word: the bits 0 to 25 of word 1
    /// and the bits 0 to 21 of words 2 to 10 (the other bits of a word are parity bits that hold
    /// junk), so a decoder that reads parity bits fails the value checks.
    #[test]
    fn no_part_covers_a_parity_bit() {
        // A decoder result with the parity bits flipped must stay the same.
        for variant in [Variant::A, Variant::B] {
            let rows = d1_rows(&d1_raw(variant));
            let mut flipped = Rows {
                bits: rows.bits,
                log: Vec::new(),
            };
            for row in flipped.bits.iter_mut() {
                for (index, bit) in row.iter_mut().enumerate() {
                    let in_word = index % 30;
                    let data_bits = if index < 30 { 26 } else { 22 };
                    if in_word >= data_bits {
                        *bit = !*bit;
                    }
                }
            }
            let mut a = BeidouNav::new();
            let mut b = BeidouNav::new();
            let first = ephemeris(push_d1(&mut a, 8, &rows));
            let second = ephemeris(push_d1(&mut b, 8, &flipped));
            assert_eq!(first, second);
            let rows = d2_rows(&d2_raw(variant));
            let mut flipped = Rows {
                bits: rows.bits,
                log: Vec::new(),
            };
            for row in flipped.bits.iter_mut() {
                for (index, bit) in row.iter_mut().enumerate() {
                    let data_bits = if index < 30 { 26 } else { 22 };
                    if index % 30 >= data_bits {
                        *bit = !*bit;
                    }
                }
            }
            let first = ephemeris(push_d2(&mut BeidouNav::new(), 3, &rows));
            let second = ephemeris(push_d2(&mut BeidouNav::new(), 3, &flipped));
            assert_eq!(first, second);
        }
    }

    /// Outcome rule A1: every field of D1 equals the integer times the scale of C, for the
    /// record A (signs and top bits set) and the record B (the complement), with `assert_eq!`
    /// (both sides make the exact product, and one product with pi).
    #[test]
    fn d1_fields_are_integers_times_scale() {
        for variant in [Variant::A, Variant::B] {
            let raw = d1_raw(variant);
            let eph = ephemeris(push_d1(&mut BeidouNav::new(), 8, &d1_rows(&raw)));
            assert_d1(&eph, &raw, 8);
        }
    }

    /// Outcome rule A2: every field of D2, over the pages 1 and 3 to 10; the joins over two
    /// pages have other values in each part. `e` has its top bit set in the record A: the
    /// value is unsigned (KB2; C reads the high part signed, `src/rcvraw.c:736`, `796`).
    #[test]
    fn d2_fields_are_integers_times_scale() {
        for variant in [Variant::A, Variant::B] {
            let raw = d2_raw(variant);
            let eph = ephemeris(push_d2(&mut BeidouNav::new(), 3, &d2_rows(&raw)));
            assert_d2(&eph, &raw, 3);
        }
        // the unsigned `e` of the record A is above 0.25 (the top bit of 32 bits is `2^31`
        // times `2^-33`)
        let eph = ephemeris(push_d2(
            &mut BeidouNav::new(),
            3,
            &d2_rows(&d2_raw(Variant::A)),
        ));
        assert!(eph.e > 0.25);
    }

    /// The BeiDou week of D1 or D2 with the toe, the time of transmission and `toc` of the
    /// case; `toe` and `toc` are the same raw number. The expected values are by hand.
    fn d1_case(week: i64, sow1: i64, toe_raw: i64) -> D1Raw {
        D1Raw {
            week,
            sow1,
            toe: toe_raw,
            toc: toe_raw,
            ..d1_raw(Variant::A)
        }
    }

    fn d2_case(week: i64, sow1: i64, toe_raw: i64) -> D2Raw {
        D2Raw {
            week,
            sow1,
            toe: toe_raw,
            toc: toe_raw,
            ..d2_raw(Variant::A)
        }
    }

    /// Outcome rule A3: the week of `toe` (KB1) and the times, for D1 and D2. The week of the
    /// message is 40 (BDT). `ttr` is made from the week of the message before the change
    /// (`src/rcvraw.c:614`, `802`), `toe` and `toc` from the new week (`617-618`, `805-806`).
    ///
    /// - T1: `toes` 4000 s, `sow1` 5000 s: a little before: no change.
    /// - T2: `toes` 0, `sow1` 604000: `toes - sow1` is -604000, below -302400: the toe is 800 s
    ///   after the transmission, in the next week: week + 1 for `toe`, `toc` and `week`
    ///   (C gives week - 1, KB1).
    /// - T3: `toes` 604000 (raw 75500), `sow1` 100: `toes - sow1` above 302400: week - 1.
    /// - T4: `toes` 306400 (raw 38300), `sow1` 4000: exactly +302400: no change.
    /// - T5: `toes` 4000 (raw 500), `sow1` 306400: exactly -302400: no change.
    ///
    /// The expected times are `Time::from_gps_week(w + 1356, s + 14)` (the BDT origin is 1356
    /// weeks after the GPS origin and BDT is 14 s behind GPS time).
    #[test]
    fn the_week_of_toe_follows_the_time() {
        const WEEK: i64 = 40;
        for (sow1, toe_raw, shift) in [
            (5000, 500, 0),
            (604_000, 0, 1),
            (100, 75_500, -1),
            (4000, 38_300, 0),
            (306_400, 500, 0),
        ] {
            let raw = d1_case(WEEK, sow1, toe_raw);
            let eph = ephemeris(push_d1(&mut BeidouNav::new(), 8, &d1_rows(&raw)));
            assert_times(&eph, WEEK, sow1, toe_raw, shift);
            assert_eq!(eph.toes, (toe_raw * 8) as f64);
            let raw = d2_case(WEEK, sow1, toe_raw);
            let eph = ephemeris(push_d2(&mut BeidouNav::new(), 3, &d2_rows(&raw)));
            assert_times(&eph, WEEK, sow1, toe_raw, shift);
        }
    }

    /// `iode` by hand from C 613 (`((int)(toc/720.0))%240`): `toc` 0 gives 0; `toc` 7200 s (raw
    /// 900) gives 7200 / 720 = 10; `toc` 172800 s (raw 21600) gives 240 % 240 = 0; the largest
    /// `toc` of 17 bits, raw 131071, is 1048568 s: 1048568 / 720 = 1456 (1456 * 720 = 1048320,
    /// the rest is 248), and 1456 % 240 = 1456 - 6 * 240 = 16.
    #[test]
    fn iode_is_the_toc_over_720_modulo_240() {
        for (toe_raw, expected) in [(0, 0), (900, 10), (21_600, 0), (131_071, 16)] {
            // `sow1` 1000000 is in the range of a 20-bit field and within half a week of the
            // largest toe, so the week stays.
            let sow1 = if toe_raw == 131_071 { 1_000_000 } else { 5000 };
            let raw = d1_case(40, sow1, toe_raw);
            let eph = ephemeris(push_d1(&mut BeidouNav::new(), 8, &d1_rows(&raw)));
            assert_eq!(eph.iode, expected);
            let raw = d2_case(40, sow1, toe_raw);
            let eph = ephemeris(push_d2(&mut BeidouNav::new(), 3, &d2_rows(&raw)));
            assert_eq!(eph.iode, expected);
        }
    }

    /// The buffer of the rows of the record A as the decoder keeps it, for the checks of the
    /// decode functions.
    fn buffer_of(rows: &Rows, count: usize) -> Buffer {
        let mut buffer = [0_u8; BUFFER_BYTES];
        for row in 0..count {
            let words = rows.words(row);
            let mut bits = [0_u8; ROW_BYTES];
            for (n, word) in words.iter().enumerate() {
                set_bitu(&mut bits, 30 * n, 30, *word).unwrap();
            }
            buffer[row * ROW_BYTES..(row + 1) * ROW_BYTES].copy_from_slice(&bits);
        }
        buffer
    }

    /// Outcome rule A4, D1 (C 600-612): each wrong subframe number, a time of week that is not
    /// 6 s after the one before (twice), and `toc` that is not `toe` give `None` from the
    /// decoder; the good rows give the record. Rows that came through `push` always have the
    /// number of their subframe, so the decoder is called with a changed row.
    #[test]
    fn d1_checks_give_none() {
        let raw = d1_raw(Variant::A);
        let good = d1_rows(&raw);
        assert!(decode_d1(&buffer_of(&good, 3), sat(8)).is_some());
        for row in 0..3 {
            let mut rows = d1_rows(&raw);
            rows.put_fixed(&[(row, 15, 3)], 5);
            assert!(
                decode_d1(&buffer_of(&rows, 3), sat(8)).is_none(),
                "frn {row}"
            );
        }
        for (row, step) in [(1, 5), (1, 7), (2, 11), (2, 13)] {
            let mut rows = d1_rows(&raw);
            rows.put_fixed(&sow(row), raw.sow1 + step);
            assert!(
                decode_d1(&buffer_of(&rows, 3), sat(8)).is_none(),
                "sow {row} {step}"
            );
        }
        // sow3 is 6 s after sow2 but sow2 is not 6 s after sow1
        let mut rows = d1_rows(&raw);
        rows.put_fixed(&sow(1), raw.sow1 + 7);
        rows.put_fixed(&sow(2), raw.sow1 + 13);
        assert!(decode_d1(&buffer_of(&rows, 3), sat(8)).is_none());
        // toc is not toe: one count of 8 s
        let other = D1Raw {
            toc: raw.toe + 1,
            ..raw.clone()
        };
        assert!(decode_d1(&buffer_of(&d1_rows(&other), 3), sat(8)).is_none());
        // through push: a missing row has the number 0
        let mut decoder = BeidouNav::new();
        assert!(push(&mut decoder, 8, &good.words(2)).is_none());
        assert!(push(&mut decoder, 8, &good.words(0)).is_none());
        assert!(push(&mut decoder, 8, &good.words(2)).is_none());
        assert!(push(&mut decoder, 8, &good.words(1)).is_none());
        assert_d1(&ephemeris(push(&mut decoder, 8, &good.words(2))), &raw, 8);
    }

    /// Outcome rule A4, D2 (C 776-792): each wrong page number in a row, each break of the
    /// chain of the times of week (the +6 and each +3) and `toc` that is not `toe` give `None`.
    #[test]
    fn d2_checks_give_none() {
        let raw = d2_raw(Variant::A);
        assert!(decode_d2(&buffer_of(&d2_rows(&raw), 10), sat(3)).is_some());
        for row in [0, 2, 3, 4, 5, 6, 7, 8, 9] {
            let mut rows = d2_rows(&raw);
            rows.put_fixed(&[(row, 42, 4)], 11);
            assert!(
                decode_d2(&buffer_of(&rows, 10), sat(3)).is_none(),
                "pgn {row}"
            );
            // the page number of another row
            let mut rows = d2_rows(&raw);
            rows.put_fixed(&[(row, 42, 4)], if row == 9 { 3 } else { 10 });
            assert!(
                decode_d2(&buffer_of(&rows, 10), sat(3)).is_none(),
                "pgn {row}"
            );
        }
        for (row, step) in [
            (2, 6),
            (3, 9),
            (4, 12),
            (5, 15),
            (6, 18),
            (7, 21),
            (8, 24),
            (9, 27),
        ] {
            for wrong in [step - 1, step + 1] {
                let mut rows = d2_rows(&raw);
                rows.put_fixed(&sow(row), raw.sow1 + wrong);
                assert!(
                    decode_d2(&buffer_of(&rows, 10), sat(3)).is_none(),
                    "sow {row} {wrong}"
                );
            }
        }
        let other = D2Raw {
            toc: raw.toe - 1,
            ..raw.clone()
        };
        assert!(decode_d2(&buffer_of(&d2_rows(&other), 10), sat(3)).is_none());
        // the page 2 is not read: its time of week and page content are junk, the record is
        // the same as with another junk row
        let mut rows = d2_rows(&raw);
        rows.put_fixed(&sow(1), 3);
        rows.put_fixed(&[(1, 100, 10)], 5);
        assert_d2(&decode_d2(&buffer_of(&rows, 10), sat(3)).unwrap(), &raw, 3);
        // through push: a page that came late and a missing page give None, then the record
        let rows = d2_rows(&raw);
        let mut decoder = BeidouNav::new();
        for row in [9, 0, 2, 3, 4, 5, 6, 7, 9] {
            assert!(push(&mut decoder, 3, &rows.words(row)).is_none());
        }
        assert!(push(&mut decoder, 3, &rows.words(8)).is_none());
        assert_d2(&ephemeris(push(&mut decoder, 3, &rows.words(9))), &raw, 3);
    }

    /// The words of a row with another subframe number or page number: the content of the
    /// record B, so a decoder that stored the frame would change the record.
    fn polluter_d1(number: i64) -> [u32; 10] {
        let mut rows = d1_rows(&d1_raw(Variant::B));
        rows.put_fixed(&[(1, 15, 3)], number);
        rows.words(1)
    }

    /// Outcome rule A5, D1 (C 1061-1073): subframes 1 to 3 give one event, at subframe 3 only;
    /// subframe 3 before 1 and 2 gives `None` until the next subframe 3; ids 4 and 5 give `None`
    /// and change no row; ids 0, 6 and 7 give `None` and change no row (the frames hold the
    /// content of the record B in the place of subframe 2, so a stored frame would show).
    #[test]
    fn d1_buffer_and_trigger() {
        let raw = d1_raw(Variant::A);
        let rows = d1_rows(&raw);
        let mut decoder = BeidouNav::new();
        assert_d1(&ephemeris(push_d1(&mut decoder, 8, &rows)), &raw, 8);

        // the subframe 3 first, then 1 and 2: nothing until the next subframe 3
        let mut decoder = BeidouNav::new();
        assert!(push(&mut decoder, 8, &rows.words(2)).is_none());
        assert!(push(&mut decoder, 8, &rows.words(0)).is_none());
        assert!(push(&mut decoder, 8, &rows.words(1)).is_none());
        assert_d1(&ephemeris(push(&mut decoder, 8, &rows.words(2))), &raw, 8);

        for number in [0, 4, 5, 6, 7] {
            let mut decoder = BeidouNav::new();
            assert!(push(&mut decoder, 8, &rows.words(0)).is_none());
            assert!(push(&mut decoder, 8, &rows.words(1)).is_none());
            assert!(
                push(&mut decoder, 8, &polluter_d1(number)).is_none(),
                "id {number}"
            );
            assert_d1(&ephemeris(push(&mut decoder, 8, &rows.words(2))), &raw, 8);
        }
        // a frame with the number 1 or 2 and the content of B does replace the row
        let mut decoder = BeidouNav::new();
        let other = d1_raw(Variant::B);
        let other_rows = d1_rows(&other);
        assert!(push(&mut decoder, 8, &rows.words(0)).is_none());
        assert!(push(&mut decoder, 8, &other_rows.words(1)).is_none());
        assert!(push(&mut decoder, 8, &rows.words(2)).is_none());
    }

    /// The page of the record B with another page number, for the tests of the page numbers.
    fn polluter_d2(number: i64) -> [u32; 10] {
        let mut rows = d2_rows(&d2_raw(Variant::B));
        rows.put_fixed(&[(2, 42, 4)], number);
        rows.words(2)
    }

    /// Outcome rule A5, D2 (C 1083-1099): pages 1 and 3 to 9 give `None`, page 10 the event;
    /// page numbers 0 and 11 to 15 give `None` and change no row (the frames hold the page 3
    /// of the record B); a subframe 5 with the page 102 gives `None`, and the state of the
    /// next PRN is unchanged (C writes it into the row of the next satellite number,
    /// `src/rcv/ublox.c:1093`: KB3).
    #[test]
    fn d2_buffer_and_trigger() {
        let raw = d2_raw(Variant::A);
        let rows = d2_rows(&raw);
        assert_d2(
            &ephemeris(push_d2(&mut BeidouNav::new(), 3, &rows)),
            &raw,
            3,
        );

        for number in [0, 11, 12, 13, 14, 15] {
            let mut decoder = BeidouNav::new();
            for row in [0, 1, 2, 3, 4, 5] {
                assert!(push(&mut decoder, 3, &rows.words(row)).is_none());
            }
            assert!(
                push(&mut decoder, 3, &polluter_d2(number)).is_none(),
                "page {number}"
            );
            for row in [6, 7, 8] {
                assert!(push(&mut decoder, 3, &rows.words(row)).is_none());
            }
            assert_d2(&ephemeris(push(&mut decoder, 3, &rows.words(9))), &raw, 3);
        }

        // The subframe 5 page 102 of the PRN 3: subframe id 5 (3 bits at bit 15), page number
        // 102 (7 bits at bit 43), the other bits junk. The PRN 4 is the next satellite.
        let mut utc = d2_rows(&d2_raw(Variant::B));
        utc.put_fixed(&[(0, 15, 3)], 5);
        utc.put_fixed(&[(0, 43, 7)], 102);
        let mut decoder = BeidouNav::new();
        for row in 0..9 {
            assert!(push(&mut decoder, 4, &rows.words(row)).is_none());
        }
        assert!(push(&mut decoder, 3, &utc.words(0)).is_none());
        assert_d2(&ephemeris(push(&mut decoder, 4, &rows.words(9))), &raw, 4);
        // the PRN 3 got no record from it either
        assert!(push(&mut decoder, 3, &utc.words(0)).is_none());
    }

    /// Outcome rule A6 (C 1100-1102): the same frames again give `None`; a new `toe` (and
    /// `toc`) gives an event; a new `f0` with the same `toe` gives `None` (the rule of GPS
    /// uses more values and would give an event). Two satellites keep their own buffer and
    /// last record. A satellite of another system gives `None`.
    #[test]
    fn a_new_record_needs_a_new_toe() {
        let raw = d1_raw(Variant::A);
        let rows = d1_rows(&raw);
        let mut decoder = BeidouNav::new();
        assert_d1(&ephemeris(push_d1(&mut decoder, 8, &rows)), &raw, 8);
        assert!(push_d1(&mut decoder, 8, &rows).is_none());

        let newer = D1Raw {
            toe: raw.toe + 1,
            toc: raw.toc + 1,
            ..raw.clone()
        };
        assert_d1(
            &ephemeris(push_d1(&mut decoder, 8, &d1_rows(&newer))),
            &newer,
            8,
        );
        // the record A again has another toe than the last one: it is new
        assert_d1(&ephemeris(push_d1(&mut decoder, 8, &rows)), &raw, 8);

        // a new f0 with the same toe
        let changed = D1Raw {
            f0: raw.f0 + 1,
            ..raw.clone()
        };
        assert!(push_d1(&mut decoder, 8, &d1_rows(&changed)).is_none());

        // the same for D2
        let raw = d2_raw(Variant::A);
        let mut decoder = BeidouNav::new();
        assert_d2(
            &ephemeris(push_d2(&mut decoder, 3, &d2_rows(&raw))),
            &raw,
            3,
        );
        assert!(push_d2(&mut decoder, 3, &d2_rows(&raw)).is_none());
        let newer = D2Raw {
            toe: raw.toe + 1,
            toc: raw.toc + 1,
            ..raw.clone()
        };
        assert_d2(
            &ephemeris(push_d2(&mut decoder, 3, &d2_rows(&newer))),
            &newer,
            3,
        );
        let changed = D2Raw {
            f0: raw.f0 + 1,
            ..newer.clone()
        };
        assert!(push_d2(&mut decoder, 3, &d2_rows(&changed)).is_none());
    }

    /// Two satellites with the same record keep their own buffer and last record: the frames
    /// are pushed in turn, and each satellite gives its event once.
    #[test]
    fn satellites_keep_their_own_state() {
        let raw = d1_raw(Variant::A);
        let rows = d1_rows(&raw);
        let mut decoder = BeidouNav::new();
        for row in [0, 1] {
            for prn in [8, 9] {
                assert!(push(&mut decoder, prn, &rows.words(row)).is_none());
            }
        }
        for prn in [8, 9] {
            assert_d1(
                &ephemeris(push(&mut decoder, prn, &rows.words(2))),
                &raw,
                prn,
            );
        }
        for prn in [8, 9] {
            assert!(push(&mut decoder, prn, &rows.words(2)).is_none());
        }
        // a satellite of another system gives None
        for system in [System::Gps, System::Galileo, System::Qzss] {
            let other =
                Satellite::new(system, if system == System::Qzss { 193 } else { 8 }).unwrap();
            for row in 0..3 {
                assert!(decoder.push(other, &rows.words(row)).is_none());
            }
        }
    }

    /// Outcome rule A7 (C 1068, 495): the PRN 5 with D2 pages gives the event and with D1
    /// subframes `None`; the PRN 6 with D1 subframes gives the event and with D2 pages `None`.
    #[test]
    fn the_prn_chooses_d1_or_d2() {
        let d1 = d1_raw(Variant::A);
        let d1_rows = d1_rows(&d1);
        let d2 = d2_raw(Variant::A);
        let d2_rows = d2_rows(&d2);
        assert_d2(
            &ephemeris(push_d2(&mut BeidouNav::new(), 5, &d2_rows)),
            &d2,
            5,
        );
        assert_d1(
            &ephemeris(push_d1(&mut BeidouNav::new(), 6, &d1_rows)),
            &d1,
            6,
        );
        let mut decoder = BeidouNav::new();
        for row in 0..3 {
            assert!(push(&mut decoder, 5, &d1_rows.words(row)).is_none());
        }
        let mut decoder = BeidouNav::new();
        for row in 0..10 {
            assert!(push(&mut decoder, 6, &d2_rows.words(row)).is_none());
        }
    }

    /// The GEO rule (C `prn<=5||prn>=59`, `src/rcv/ublox.c:495`; the complement is the D1
    /// rule `prn>=6&&prn<=58` of `src/rcv/ublox.c:1068`).
    #[test]
    fn beidou_geo_rule_by_prn() {
        // Line 495, with the PRNs of the task: 5 and 59 yes, 6 and 58 no. The decoder
        // cannot reach PRN 59 (the C range stops at 50), so the rule is tested alone.
        assert!(is_geo(5));
        assert!(is_geo(59));
        assert!(is_geo(63));
        assert!(!is_geo(6));
        assert!(!is_geo(58));
        assert!(is_geo(1));
        assert!(is_geo(0));
    }
}
