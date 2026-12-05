//! File formats of the Rust rewrite of RTKLIB.
//!
//! This crate reads GNSS data files. Slice S2 has the RINEX 2 observation reader
//! ([`rinex::read_obs`]) and the RINEX 2 GPS navigation reader ([`rinex::read_nav`]).
//! The module [`ubx`] has the frame codec of the u-blox UBX protocol.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod error;

pub mod rinex;

pub mod ubx;

pub use error::Error;
