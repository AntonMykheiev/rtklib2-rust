//! Navigation messages of the satellites, shared by all receiver formats.
//!
//! The modules hold the decoders of the messages that a satellite broadcasts. They
//! work on the bits of the message and know nothing of the receiver format that
//! delivered them (UBX now, RTCM 3 and other formats later). They take values and
//! byte slices and use only `core` and `alloc` items.
//!
//! - [`bits`] reads and writes bit fields (the one owner of this access);
//! - [`gps_lnav`] decodes the GPS legacy navigation message (LNAV) into an
//!   [`Ephemeris`] and the [`Klobuchar`] ionosphere parameters.

use rtklib2_core::atmos::Klobuchar;
use rtklib2_core::ephemeris::Ephemeris;

pub mod bits;
pub mod gps_lnav;

/// A result of a navigation message decoder.
#[derive(Clone, Debug, PartialEq)]
// The records are rare (a few per satellite and hour), so the size of the enum does
// not matter; a box would change the public type for no gain.
#[allow(clippy::large_enum_variant)]
pub enum NavEvent {
    /// A new broadcast ephemeris of one satellite.
    Ephemeris(Ephemeris),
    /// The ionosphere parameters of the Klobuchar model.
    Klobuchar(Klobuchar),
}
