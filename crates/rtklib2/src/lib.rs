//! The main crate of `rtklib2`, a Rust rewrite of RTKLIB.
//!
//! This is the crate that users add to their projects. It re-exports the modules of
//! `rtklib2-core` and `rtklib2-formats`, so one dependency is enough.
//!
//! # What it can do now (slices S2 and S3)
//!
//! - Read RINEX 2 and RINEX 3 observation and navigation files
//!   ([`rinex::read_obs_file`], [`rinex::read_nav_file`]).
//! - Compute a single point position of each epoch with the pseudoranges of GPS,
//!   GLONASS, Galileo, BeiDou and QZSS, with an optional RAIM check, and the receiver
//!   velocity from the Doppler measurements ([`spp::Spp`]).
//! - Write the positions as a `.pos` file in the format of RTKLIB, without the velocity
//!   columns ([`pos::PosWriter`]).
//!
//! The solutions of the stored data sets (GPS data of slice S2, one hour of the station
//! STR1 with five systems) agree with the C program RTKLIB-EX epoch by epoch within the
//! tolerances of the tests. NavIC follows the rules of the C program, but no stored data
//! set checks it. RTK and the other file formats come in later slices.
//!
//! # Errors
//!
//! The readers return an error for a line or a field that C skips or reads as 0.0
//! (known difference K7); use `?` to pass it on. [`CoreError`] is the error of the
//! engine and [`FormatsError`] is the error of the readers and the writer. An epoch
//! that has no solution gives an `Err` from [`spp::Spp::solve`]; it is not a failure of
//! the run, the epoch gets no line in the `.pos` file (as in the C program).
//!
//! # Example
//!
//! Read the two files, solve every epoch and write a `.pos` file:
//!
//! ```no_run
//! use rtklib2::pos::{PosHeader, PosWriter};
//! use rtklib2::rinex::{read_nav_file, read_obs_file};
//! use rtklib2::spp::{Spp, SppOptions};
//! use std::io::{BufWriter, Write};
//!
//! fn main() -> Result<(), Box<dyn std::error::Error>> {
//!     let obs = read_obs_file("rover.05o")?;
//!     let nav = read_nav_file("brdc.05n")?;
//!     let (Some(first), Some(last)) = (obs.epochs.first(), obs.epochs.last()) else {
//!         return Ok(()); // no epoch, nothing to write
//!     };
//!
//!     let header = PosHeader {
//!         program: "my program".to_string(),
//!         inputs: vec!["rover.05o".to_string(), "brdc.05n".to_string()],
//!         first_epoch: first.time,
//!         last_epoch: last.time,
//!     };
//!     let file = BufWriter::new(std::fs::File::create("solution.pos")?);
//!     let mut writer = PosWriter::new(file, &header)?;
//!
//!     // One solver for the whole run: it keeps the last position as the start of the
//!     // next epoch.
//!     let mut spp = Spp::new(SppOptions::default());
//!     for epoch in &obs.epochs {
//!         match spp.solve(epoch, &nav) {
//!             Ok(solution) => writer.write(&solution)?,
//!             Err(_) => {} // this epoch has no solution
//!         }
//!     }
//!     // Flush the buffer and return the error: a drop of the `BufWriter` would lose it.
//!     writer.into_inner().flush()?;
//!     Ok(())
//! }
//! ```

#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub use rtklib2_core::Error as CoreError;
pub use rtklib2_core::{atmos, consts, coord, ephemeris, geometry, obs, sat, signal, spp, time};
pub use rtklib2_formats::Error as FormatsError;
pub use rtklib2_formats::{pos, rinex};
