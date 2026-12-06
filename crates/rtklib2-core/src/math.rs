//! Float functions that `core` does not have.
//!
//! This module is the one owner of these functions in the crate. With the feature
//! `std` each function calls the `f64` method of `std`, so the default build gives
//! the same bits as a direct method call. Without `std` each function calls the
//! function of the crate `libm`; `powi` has its own loop, because `libm` has no
//! `powi`. Other modules call `math::name(x)` and have no `cfg` on `std` or `libm`.

/// Square root.
#[inline]
pub(crate) fn sqrt(x: f64) -> f64 {
    #[cfg(feature = "std")]
    return x.sqrt();
    #[cfg(not(feature = "std"))]
    return libm::sqrt(x);
}

/// Sine of an angle in radians.
#[inline]
pub(crate) fn sin(x: f64) -> f64 {
    #[cfg(feature = "std")]
    return x.sin();
    #[cfg(not(feature = "std"))]
    return libm::sin(x);
}

/// Tangent of an angle in radians.
#[inline]
pub(crate) fn tan(x: f64) -> f64 {
    #[cfg(feature = "std")]
    return x.tan();
    #[cfg(not(feature = "std"))]
    return libm::tan(x);
}

/// Cosine of an angle in radians.
#[inline]
pub(crate) fn cos(x: f64) -> f64 {
    #[cfg(feature = "std")]
    return x.cos();
    #[cfg(not(feature = "std"))]
    return libm::cos(x);
}

/// Arc sine, in radians.
#[inline]
pub(crate) fn asin(x: f64) -> f64 {
    #[cfg(feature = "std")]
    return x.asin();
    #[cfg(not(feature = "std"))]
    return libm::asin(x);
}

/// Arc tangent, in radians.
#[inline]
pub(crate) fn atan(x: f64) -> f64 {
    #[cfg(feature = "std")]
    return x.atan();
    #[cfg(not(feature = "std"))]
    return libm::atan(x);
}

/// Arc tangent of `y / x` that uses the signs of both to find the quadrant.
#[inline]
pub(crate) fn atan2(y: f64, x: f64) -> f64 {
    #[cfg(feature = "std")]
    return y.atan2(x);
    #[cfg(not(feature = "std"))]
    return libm::atan2(y, x);
}

/// `e` to the power `x`.
#[inline]
pub(crate) fn exp(x: f64) -> f64 {
    #[cfg(feature = "std")]
    return x.exp();
    #[cfg(not(feature = "std"))]
    return libm::exp(x);
}

/// `x` to a float power.
#[inline]
pub(crate) fn powf(x: f64, y: f64) -> f64 {
    #[cfg(feature = "std")]
    return x.powf(y);
    #[cfg(not(feature = "std"))]
    return libm::pow(x, y);
}

/// `x` to an integer power.
///
/// With `std` this is `f64::powi`. The crate `libm` has no `powi`, so without
/// `std` the function multiplies by repeated squaring, as the runtime function
/// `__powidf2` behind `f64::powi` does.
#[inline]
pub(crate) fn powi(x: f64, n: i32) -> f64 {
    #[cfg(feature = "std")]
    return x.powi(n);
    #[cfg(not(feature = "std"))]
    {
        let mut result = 1.0;
        let mut base = x;
        let mut rest = n.unsigned_abs();
        loop {
            if rest & 1 == 1 {
                result *= base;
            }
            rest >>= 1;
            if rest == 0 {
                break;
            }
            base *= base;
        }
        if n < 0 { 1.0 / result } else { result }
    }
}

/// Largest whole number that is not above `x`.
#[inline]
pub(crate) fn floor(x: f64) -> f64 {
    #[cfg(feature = "std")]
    return x.floor();
    #[cfg(not(feature = "std"))]
    return libm::floor(x);
}

/// Whole part of `x`, rounded toward zero.
#[inline]
pub(crate) fn trunc(x: f64) -> f64 {
    #[cfg(feature = "std")]
    return x.trunc();
    #[cfg(not(feature = "std"))]
    return libm::trunc(x);
}
