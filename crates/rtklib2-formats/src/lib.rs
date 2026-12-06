//! File formats of the Rust rewrite of RTKLIB.
//!
//! This crate reads and writes GNSS data files. It has the RINEX 2 and RINEX 3 observation
//! reader ([`rinex::read_obs`]), the RINEX 2 and RINEX 3 navigation reader
//! ([`rinex::read_nav`]; SBAS records are not kept, D10) and the writer of the `.pos`
//! solution file ([`pos::PosWriter`]).
//! The module [`ubx`] has the frame codec of the u-blox UBX protocol.
//! The module [`navmsg`] decodes the navigation messages of the satellites (now GPS and QZSS
//! LNAV, GLONASS, Galileo I/NAV and BeiDou D1/D2); all receiver formats share it.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

// For the modules that use only core and alloc (ubx, navmsg).
extern crate alloc;

mod error;

pub mod pos;
pub mod rinex;

pub mod ubx;

pub mod navmsg;

pub use error::Error;
