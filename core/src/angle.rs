//! Angle helpers shared by odometry and Ramsete.

use core::f64::consts::{PI, TAU};

/// Wrap to [-pi, pi). Inputs here are within a couple of turns, so a compare and an add
/// replace `fmod`. `a` must be finite; every caller checks this.
pub fn wrap_to_pi(mut a: f64) -> f64 {
    while a >= PI {
        a -= TAU;
    }
    while a < -PI {
        a += TAU;
    }
    a
}
