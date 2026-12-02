//! Phase 2: the Ramsete law plus the wheel velocity loop under it. Pure math, no hardware.
//!
//! Per tick that's one `sin_cos` (robot heading) and a few dozen multiplies. The Ramsete gain
//! `k` with its `sqrt` was precomputed per sample, and `cos`/`sinc` of the heading error use
//! short series.

use crate::angle::wrap_to_pi;
use crate::config::{IN_TO_M, RAMSETE_B, WHEEL_KA, WHEEL_KP, WHEEL_KS, WHEEL_KV};
use crate::localization::Pose;
use crate::math;

use super::trajectory::Sample;

/// Below this wheel speed target (m/s), skip the kS term so a stopped robot doesn't buzz.
const KS_DEADBAND: f64 = 0.005;

/// WPILib Ramsete: commanded `(v m/s, omega rad/s clockwise)` to track `r` from `pose` (inches).
///
/// WPILib's frame is x-forward, counter-clockwise. Ours is 0 = +Y, clockwise. Mirroring the
/// frame flips the sign of the heading error, the sideways error and omega together, so the
/// equations come out unchanged when written with (forward error, rightward error) and
/// clockwise angles. That's the same derivation rampage-v3's chase uses.
pub fn ramsete(r: &Sample, pose: Pose) -> (f64, f64) {
    let (x, y) = (pose.x * IN_TO_M, pose.y * IN_TO_M);
    let (sin_t, cos_t) = math::sin_cos(pose.theta);
    let (dx, dy) = (r.x - x, r.y - y);

    // Field error rotated into the robot frame.
    let e_fwd = dx * sin_t + dy * cos_t;
    let e_right = dx * cos_t - dy * sin_t;
    let e_theta = wrap_to_pi(r.theta - pose.theta);

    let (cos_e, sinc_e) = cos_and_sinc(e_theta);
    let v = r.v * cos_e + r.k * e_fwd;
    let omega = r.omega + r.k * e_theta + RAMSETE_B * r.v * sinc_e * e_right;
    (v, omega)
}

/// `(cos e, sin(e)/e)`. While tracking, |e| is small, so a 3-term series does it in about six
/// multiplies with no division (error < 3e-5 below 0.5 rad). Bigger errors use the exact form.
fn cos_and_sinc(e: f64) -> (f64, f64) {
    if e.abs() < 0.5 {
        let e2 = e * e;
        (
            1.0 - e2 * 0.5 + e2 * e2 * (1.0 / 24.0),
            1.0 - e2 * (1.0 / 6.0) + e2 * e2 * (1.0 / 120.0),
        )
    } else {
        let (s, c) = math::sin_cos(e);
        (c, s / e)
    }
}

/// Wheel velocity loop: feedforward (kS, kV, kA) plus P on the measured wheel speed.
/// `measured` is `None` if the motors couldn't be read, so then it runs on feedforward only.
pub fn wheel_volts(target: f64, accel: f64, measured: Option<f64>) -> f64 {
    let ks = if target > KS_DEADBAND {
        WHEEL_KS
    } else if target < -KS_DEADBAND {
        -WHEEL_KS
    } else {
        0.0
    };
    let feedback = measured.map_or(0.0, |m| WHEEL_KP * (target - m));
    ks + WHEEL_KV * target + WHEEL_KA * accel + feedback
}

/// If either side is past 12 V, scale both down by the same factor so the left/right ratio
/// (and so the curve being driven) is kept. Divides only when saturated.
pub fn limit_volts(left: f64, right: f64) -> (f64, f64) {
    let max = left.abs().max(right.abs());
    if max > 12.0 {
        let s = 12.0 / max;
        (left * s, right * s)
    } else {
        (left, right)
    }
}
