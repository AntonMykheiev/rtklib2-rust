//! Serial ports and other streams of the Rust rewrite of RTKLIB.
//!
//! This crate has the serial port ([`serial::SerialPort`]). The settings are typed
//! values; there is no port text like `port:brate:bsize:parity:stopb:fctr` of the C
//! function `openserial`.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod error;

pub mod serial;

pub use error::Error;
