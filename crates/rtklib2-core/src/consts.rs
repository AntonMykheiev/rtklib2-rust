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

/// L1/E1 frequency (Hz). C: `FREQL1`, `src/rtklib.h:103`.
pub const FREQL1: f64 = 1.57542E9;

/// L2 frequency (Hz). C: `FREQL2`, `src/rtklib.h:104`.
pub const FREQL2: f64 = 1.22760E9;

/// L5/E5a/B2a frequency (Hz). C: `FREQL5`, `src/rtklib.h:106`.
pub const FREQL5: f64 = 1.17645E9;
