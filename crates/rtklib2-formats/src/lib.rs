//! File formats of the Rust rewrite of RTKLIB.
//!
//! This crate reads GNSS data files. Slice S2 has the RINEX 2 observation reader
//! ([`rinex::read_obs`]).

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod error;

pub mod rinex;

pub use error::Error;
