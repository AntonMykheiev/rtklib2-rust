//! Core of the Rust rewrite of RTKLIB: time, constants, models, ephemerides and the
//! single point positioning engine.
//!
//! This crate does no file or network input or output.
//!
//! # Features
//!
//! * `std` (default): the crate uses the math of `std`. The checks against the
//!   stored output of the C program use this math. They compare within the bounds
//!   that each test states, not bit for bit. Another crate of the build that turns
//!   on `num-traits/libm` does not change this math: with `std` on, `nalgebra` and
//!   the crate use the `std` math.
//! * `libm`: the crate builds without `std`. It needs `alloc` and takes the float
//!   functions from the crate `libm`. When `std` and `libm` are both on, the `std`
//!   math is used. The results of the `libm` path can differ in the last bits from
//!   the `std` path. The tests of the core run on this path on the CI hosts.
//!
//! One of the two features must be on: with neither of them, the crate does not compile.
//!
//! # Embedded targets
//!
//! With `--no-default-features --features libm` the crate builds for
//! `thumbv7em-none-eabihf` (Cortex-M4F and Cortex-M7). CI checks that it builds
//! for this target. Nothing runs there: "builds for" does not say that the code
//! runs on a device or that the results are right there.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![cfg_attr(not(any(feature = "std", test)), no_std)]

#[cfg(not(any(feature = "std", feature = "libm")))]
compile_error!(
    "rtklib2-core needs the feature `std` (default) or the feature `libm`: \
     use `--features libm` together with `--no-default-features` to build without `std`"
);

extern crate alloc;

mod error;
mod math;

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

pub mod rtk;

pub use error::Error;
