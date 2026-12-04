//! Core of the Rust rewrite of RTKLIB: time, constants and the error type.
//!
//! This crate does no file or network input or output.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod consts;
mod error;
pub mod time;

pub use error::Error;
