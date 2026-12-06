//! Navigation messages of the satellites, shared by all receiver formats.
//!
//! The modules hold the decoders of the messages that a satellite broadcasts. They
//! work on the bits of the message and know nothing of the receiver format that
//! delivered them (UBX now, RTCM 3 and other formats later). They take values and
//! byte slices and use only `core` and `alloc` items.
//!
//! - `bits` reads and writes bit fields (the one owner of this access; private to
//!   the crate);
//! - [`gps_lnav`] decodes the GPS and QZSS legacy navigation message (LNAV) into an
//!   [`Ephemeris`] and the [`Klobuchar`] ionosphere parameters;
//! - [`glonass`] decodes the GLONASS navigation strings into a
//!   [`GlonassEphemeris`];
//! - [`galileo_inav`] decodes the Galileo I/NAV pages into an [`Ephemeris`];
//! - [`beidou`] decodes the BeiDou D1 and D2 subframes into an [`Ephemeris`].

use rtklib2_core::atmos::Klobuchar;
use rtklib2_core::ephemeris::{Ephemeris, GlonassEphemeris};

pub mod beidou;
pub(crate) mod bits;
pub mod galileo_inav;
pub mod glonass;
pub mod gps_lnav;

/// A result of a navigation message decoder.
///
/// New kinds of results can be added in a later version, so a `match` needs a wildcard
/// arm.
#[derive(Clone, Debug, PartialEq)]
#[allow(
    clippy::large_enum_variant,
    reason = "an event is moved once to the caller and not stored; a Box would add one allocation per ephemeris"
)]
#[non_exhaustive]
pub enum NavEvent {
    /// A new broadcast ephemeris of one satellite, in Kepler elements (GPS, QZSS, Galileo and
    /// BeiDou).
    Ephemeris(Ephemeris),
    /// The ionosphere parameters of the Klobuchar model.
    Klobuchar(Klobuchar),
    /// A new broadcast ephemeris of one GLONASS satellite.
    GlonassEphemeris(GlonassEphemeris),
}
