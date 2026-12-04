//! Phase 2: the Ramsete law plus the wheel velocity loop under it. Pure math, no hardware.
//!
//! Per tick that's one `sin_cos` (robot heading) and a few dozen multiplies. The Ramsete gain
//! `k` with its `sqrt` was precomputed per sample, and `cos`/`sinc` of the heading error use
//! short series.

use crate::angle::wrap_to_pi;
use crate::config::{
    DRIVE_LAG_S, HALF_TRACK_M, IN_TO_M, RAMSETE_B, RAMSETE_K_MIN, RAMSETE_ZETA, TURN_KA, TURN_KS, TURN_KS_RAMP_RADPS, TURN_KV,
    WHEEL_KA, WHEEL_KP, WHEEL_KS, WHEEL_KV,
};
use crate::localization::Pose;
use crate::math;

use super::trajectory::Sample;

/// Every number the follower's feedback and feedforward use. `Gains::CONFIG` is exactly the
/// `config.rs` values (what the robot runs); it's a value rather than bare consts so tests and
/// the simulator's diagnostics can vary one number without editing config.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gains {
    /// Ramsete b (rad^2/m^2), zeta, and the floor on its gain k (1/s).
    pub b: f64,
    pub zeta: f64,
    pub k_min: f64,
    /// Linear feedforward: V_lin = kS*sgn(v) + kV*v + kA*a.
    pub ks: f64,
    pub kv: f64,
    pub ka: f64,
    /// Angular feedforward: V_ang = kS_ang*sgn(omega) + kV_ang*omega + kA_ang*alpha.
    pub ks_ang: f64,
    pub kv_ang: f64,
    pub ka_ang: f64,
    /// Wheel velocity P, volts per m/s of error.
    pub kp: f64,
    /// Motor lag the feedforward leads by (s).
    pub lag_s: f64,
}

impl Gains {
    pub const CONFIG: Self = Self {
        b: RAMSETE_B,
        zeta: RAMSETE_ZETA,
        k_min: RAMSETE_K_MIN,
        ks: WHEEL_KS,
        kv: WHEEL_KV,
        ka: WHEEL_KA,
        ks_ang: TURN_KS,
        kv_ang: TURN_KV,
        ka_ang: TURN_KA,
        kp: WHEEL_KP,
        lag_s: DRIVE_LAG_S,
    };
}

impl Default for Gains {
    fn default() -> Self {
        Self::CONFIG
    }
}

/// Below this wheel speed target (m/s), skip the kS term so a stopped robot doesn't buzz.
const KS_DEADBAND: f64 = 0.005;

/// WPILib Ramsete: commanded `(v m/s, omega rad/s clockwise)` to track `r` from `pose` (inches).
///
/// WPILib's frame is x-forward, counter-clockwise. Ours is 0 = +Y, clockwise. Mirroring the
/// frame flips the sign of the heading error, the sideways error and omega together, so the
/// equations come out unchanged when written with (forward error, rightward error) and
/// clockwise angles. That's the same derivation rampage-v3's chase uses.
pub fn ramsete(g: &Gains, r: &Sample, pose: Pose) -> (f64, f64) {
    let (x, y) = (pose.x * IN_TO_M, pose.y * IN_TO_M);
    let (sin_t, cos_t) = math::sin_cos(pose.theta);
    let (dx, dy) = (r.x - x, r.y - y);

    // Field error rotated into the robot frame.
    let e_fwd = dx * sin_t + dy * cos_t;
    let e_right = dx * cos_t - dy * sin_t;
    let e_theta = wrap_to_pi(r.theta - pose.theta);

    let (cos_e, sinc_e) = cos_and_sinc(e_theta);
    let v = r.v * cos_e + r.k * e_fwd;
    let omega = r.omega + r.k * e_theta + g.b * r.v * sinc_e * e_right;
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

/// What the feedforward is computed from: path speed `v` (m/s), turn rate `omega` (rad/s,
/// clockwise) and their accelerations `a`, `alpha`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Ff {
    pub v: f64,
    pub omega: f64,
    pub a: f64,
    pub alpha: f64,
}

/// Drive volts: linear and angular feedforward from `ff` (see `config.rs`), plus P on each
/// wheel's measured speed against the wheel speeds of the commanded `(v, omega)`. `ff` is
/// normally the same command, taken `lag_s` further along the reference. `measured` is `None`
/// for a side that couldn't be read, which then runs on feedforward only. Returns
/// `(left_volts, right_volts, left_target, right_target)`, not yet limited to 12 V.
pub fn drive_volts(
    g: &Gains,
    (v, omega): (f64, f64),
    ff: Ff,
    measured: (Option<f64>, Option<f64>),
) -> (f64, f64, f64, f64) {
    let ks = if ff.v > KS_DEADBAND {
        g.ks
    } else if ff.v < -KS_DEADBAND {
        -g.ks
    } else {
        0.0
    };
    let lin = ks + g.kv * ff.v + g.ka * ff.a;
    // Ramped kS: full kick once the turn rate is clearly non-zero, proportional below that.
    let ks_ang = g.ks_ang * (ff.omega * (1.0 / TURN_KS_RAMP_RADPS)).clamp(-1.0, 1.0);
    let ang = ks_ang + g.kv_ang * ff.omega + g.ka_ang * ff.alpha;

    // Clockwise omega: turning right means the left wheel goes faster.
    let left_target = v + omega * HALF_TRACK_M;
    let right_target = v - omega * HALF_TRACK_M;
    let p = |target: f64, m: Option<f64>| m.map_or(0.0, |m| g.kp * (target - m));
    (
        lin + ang + p(left_target, measured.0),
        lin - ang + p(right_target, measured.1),
        left_target,
        right_target,
    )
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
