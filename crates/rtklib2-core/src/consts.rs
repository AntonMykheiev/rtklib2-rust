// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Physical constants. Names and values are the ones of the C library.

/// Speed of light (m/s). C: `CLIGHT`, `src/rtklib.h:89`.
pub const CLIGHT: f64 = 299792458.0;

/// Earth angular velocity (IS-GPS) (rad/s). C: `OMGE`, `src/rtklib.h:94`.
pub const OMGE: f64 = 7.2921151467E-5;

/// Earth semimajor axis (WGS84) (m). C: `RE_WGS84`, `src/rtklib.h:96`.
pub const RE_WGS84: f64 = 6378137.0;

/// Earth flattening (WGS84). C: `FE_WGS84`, `src/rtklib.h:97`.
pub const FE_WGS84: f64 = 1.0 / 298.257223563;

/// Height of the ionosphere single layer (m). C: `HION`, `src/rtklib.h:99`.
pub const HION: f64 = 350000.0;

/// L1/E1 frequency (Hz). C: `FREQL1`, `src/rtklib.h:103`.
pub const FREQL1: f64 = 1.57542E9;

/// L2 frequency (Hz). C: `FREQL2`, `src/rtklib.h:104`.
pub const FREQL2: f64 = 1.22760E9;

/// E5b frequency (Hz). C: `FREQE5b`, `src/rtklib.h:105`.
pub const FREQE5B: f64 = 1.20714E9;

/// L5/E5a/B2a frequency (Hz). C: `FREQL5`, `src/rtklib.h:106`.
pub const FREQL5: f64 = 1.17645E9;

/// E6/L6 frequency (Hz). C: `FREQL6`, `src/rtklib.h:107`.
pub const FREQL6: f64 = 1.27875E9;

/// E5a+b frequency (Hz). C: `FREQE5ab`, `src/rtklib.h:108`.
pub const FREQE5AB: f64 = 1.191795E9;

/// NavIC S frequency (Hz). C: `FREQs`, `src/rtklib.h:109`.
pub const FREQS: f64 = 2.492028E9;

/// GLONASS G1 base frequency (Hz). C: `FREQ1_GLO`, `src/rtklib.h:110`.
pub const FREQ1_GLO: f64 = 1.60200E9;

/// GLONASS G1 bias frequency (Hz per channel number). C: `DFRQ1_GLO`, `src/rtklib.h:111`.
pub const DFRQ1_GLO: f64 = 0.56250E6;

/// GLONASS G2 base frequency (Hz). C: `FREQ2_GLO`, `src/rtklib.h:112`.
pub const FREQ2_GLO: f64 = 1.24600E9;

/// GLONASS G2 bias frequency (Hz per channel number). C: `DFRQ2_GLO`, `src/rtklib.h:113`.
pub const DFRQ2_GLO: f64 = 0.43750E6;

/// GLONASS G3 frequency (Hz). C: `FREQ3_GLO`, `src/rtklib.h:114`.
pub const FREQ3_GLO: f64 = 1.202025E9;

/// GLONASS G1a frequency (Hz). C: `FREQ1a_GLO`, `src/rtklib.h:115`.
pub const FREQ1A_GLO: f64 = 1.600995E9;

/// GLONASS G2a frequency (Hz). C: `FREQ2a_GLO`, `src/rtklib.h:116`.
pub const FREQ2A_GLO: f64 = 1.248060E9;

/// BeiDou B1I frequency (Hz). C: `FREQ1_CMP`, `src/rtklib.h:117`.
pub const FREQ1_CMP: f64 = 1.561098E9;

/// BeiDou B2I/B2b frequency (Hz). C: `FREQ2_CMP`, `src/rtklib.h:118`.
pub const FREQ2_CMP: f64 = 1.20714E9;

/// BeiDou B3 frequency (Hz). C: `FREQ3_CMP`, `src/rtklib.h:119`.
pub const FREQ3_CMP: f64 = 1.26852E9;
