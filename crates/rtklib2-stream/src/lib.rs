//! Serial ports and other streams of the Rust rewrite of RTKLIB.
//!
//! This crate has the serial port ([`serial::SerialPort`]). The settings are typed
//! values; there is no port text like `port:brate:bsize:parity:stopb:fctr` of the C
//! function `openserial`.
//!
//! It also has the live session of a u-blox byte stream
//! ([`session::UbxSppSession`]): it cuts the frames, decodes them and gives the result of
//! the SPP engine for each observation epoch. It does no input or output itself.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod error;

pub mod serial;
pub mod session;

pub use error::Error;
