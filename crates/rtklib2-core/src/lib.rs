//! Core of the Rust rewrite of RTKLIB: time, constants and the error type.
//!
//! This crate does no file or network input or output.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod error;

pub mod atmos;
pub mod consts;
pub mod coord;
pub mod ephemeris;
pub mod geometry;

pub mod obs;
pub mod sat;
pub mod signal;
pub mod spp;
pub mod time;

pub use error::Error;
