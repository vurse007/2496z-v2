//! The physics: a differential-drive model, nothing more. There is no physics engine; this IS
//! the physics.
//!
//! Per side, the applied voltage follows the commanded one with a first-order lag `tau`. The
//! two sides are then split into a linear and an angular part, each with its own
//! `V = kS*sgn(v) + kV*v + kA*a` model:
//!
//! ```text
//! V_lin = (V_left + V_right) / 2 = kS_lin*sgn(v) + kV_lin*v + kA_lin*a        (m/s)
//! V_ang = (V_left - V_right) / 2 = kS_ang*sgn(w) + kV_ang*w + kA_ang*alpha    (rad/s, clockwise +)
//! ```
//!
//! Static friction holds the robot still until |V| exceeds kS, and can stop but never reverse a
//! moving robot. When both sides are braked in `Coast` mode (`Body::coast`) the motors are open
//! circuit: no volts, no back-EMF, the robot slows at constant friction decelerations
//! (`coast.*` in sim_params.json) until it stops. Wheel surface speeds are clamped to `max_vel`
//! and wheel accelerations to `max_accel` (when > 0). Two linear offsets, both 0 until measured
//! (CALIB_PRINT's forward-vs-reverse section): the robot needing `fwd_extra` more volts forward
//! than in reverse (`V_lin` is reduced by half of it), and a floor sloping up toward field +Y by
//! `slope` (`kA_lin * g * sin(slope) * cos(heading)` volts, and the same pull while coasting).
//!
//! Friction (`friction.*`): the left side can need `left_easier` volts less than the right
//! (half each way, in each side's direction of travel). With `scrub_fade` L > 0, once the robot
//! moves the friction is per wheel instead of per axis: each side `kS_lin*sgn(v_side)`, plus a
//! side-scrub torque `(kS_ang - kS_lin) * w*L / |(v, w*L)|` that is the full extra turning
//! friction in place but fades while the robot rolls forward (the wheels slip sideways at a
//! small angle; a longer L fades slower). Pure straights and pure spins see the same kS as the axis model;
//! straights can drift and spins translate. At rest both models use the axis-wise static
//! friction. The pose integrates at the mid-step heading. Frame: x East, y North
//! (inches), theta clockwise from +Y (radians, unwrapped), matching `v2_core::localization::Pose`.

use crate::params::Params;

pub const IN_TO_M: f64 = 0.0254;

/// Everything about the robot's true motion.
#[derive(Clone, Copy, Debug, Default)]
pub struct Body {
    pub x_in: f64,
    pub y_in: f64,
    /// Heading, clockwise from +Y, radians, NOT wrapped (so the IMU can report continuous
    /// rotation).
    pub theta: f64,
    /// Linear speed (m/s) and turn rate (rad/s, clockwise +).
    pub v: f64,
    pub w: f64,
    /// Volts actually applied after the motor lag.
    pub volts_left: f64,
    pub volts_right: f64,
}

/// Distances the robot moved in one step, in metres / radians, for the sensors.
#[derive(Clone, Copy, Debug, Default)]
pub struct Step {
    /// Forward travel of the tracking centre.
    pub forward_m: f64,
    pub turn_rad: f64,
    pub left_m: f64,
    pub right_m: f64,
}

/// The numbers `Body::step` needs, pulled out of `Params` once.
#[derive(Clone, Copy, Debug)]
pub struct Model {
    pub half_track_m: f64,
    pub ks_lin: f64,
    pub kv_lin: f64,
    pub ka_lin: f64,
    pub ks_ang: f64,
    pub kv_ang: f64,
    pub ka_ang: f64,
    pub tau_s: f64,
    pub max_vel: f64,
    pub max_accel: f64,
    /// Coasting decelerations (m/s^2, rad/s^2); 0 = coast like 0 V commanded.
    pub coast_lin: f64,
    pub coast_ang: f64,
    /// Extra linear volts the robot needs forward vs reverse.
    pub fwd_extra: f64,
    /// Floor slope, radians, uphill toward field +Y.
    pub slope: f64,
    /// Volts less friction on the left side than the right.
    pub left_easier: f64,
    /// Side-scrub fade length, m; 0 = axis-wise friction (see the module docs).
    pub scrub_fade: f64,
}

const G: f64 = 9.81;

impl Model {
    /// Volts the slope takes from a robot facing `theta` (clockwise from +Y).
    fn slope_volts(&self, theta: f64) -> f64 {
        if self.slope == 0.0 { 0.0 } else { self.ka_lin * G * self.slope.sin() * theta.cos() }
    }
}

impl Model {
    pub fn from_params(p: &Params) -> Self {
        Self {
            half_track_m: 0.5 * p.drivetrain.track_width_in.value * IN_TO_M,
            ks_lin: p.linear.kS.value,
            kv_lin: p.linear.kV.value,
            ka_lin: p.linear.kA.value,
            ks_ang: p.angular.kS.value,
            kv_ang: p.angular.kV.value,
            ka_ang: p.angular.kA.value,
            tau_s: p.motor.tau_s.value,
            max_vel: p.motor.max_vel_mps.value,
            max_accel: p.motor.max_accel_mps2.value,
            coast_lin: p.coast.linear_decel_mps2.value,
            coast_ang: p.coast.angular_decel_radps2.value,
            fwd_extra: p.direction.linear_fwd_extra_v.value,
            slope: p.direction.floor_slope_deg.value.to_radians(),
            left_easier: p.friction.left_easier_v.value,
            scrub_fade: p.friction.scrub_fade_m.value,
        }
    }
}

/// Below this (m/s, rad/s) the robot is at rest: static friction.
const AT_REST: f64 = 1e-9;
/// Wheel speed (m/s) over which a moving wheel's friction sign is smoothed (coupled model).
const SIGN_BAND: f64 = 0.005;

/// Speed after `dt` under `V = kS*sgn(v) + kV*v + kA*a`, with static friction.
fn advance(speed: f64, volts: f64, ks: f64, kv: f64, ka: f64, dt: f64) -> f64 {
    if speed.abs() < AT_REST {
        if volts.abs() <= ks {
            return 0.0; // stiction holds
        }
        let a = (volts - ks * volts.signum() - kv * speed) / ka;
        return speed + a * dt;
    }
    let a = (volts - ks * speed.signum() - kv * speed) / ka;
    let next = speed + a * dt;
    // Friction can bring the robot to rest but not push it backwards: if the speed would cross
    // zero and the voltage can't break it free the other way, it stops.
    if next.signum() != speed.signum() && volts.abs() <= ks {
        0.0
    } else {
        next
    }
}

impl Body {
    pub fn at(x_in: f64, y_in: f64, theta: f64) -> Self {
        Self { x_in, y_in, theta, ..Self::default() }
    }

    /// Wheel surface speeds (m/s) implied by v and w.
    pub fn wheel_speeds(&self, m: &Model) -> (f64, f64) {
        (self.v + self.w * m.half_track_m, self.v - self.w * m.half_track_m)
    }

    /// Advance by `dt` seconds with `cmd_left`/`cmd_right` volts commanded.
    pub fn step(&mut self, m: &Model, cmd_left: f64, cmd_right: f64, dt: f64) -> Step {
        // Motor lag (exact first-order step; tau = 0 means none).
        let k = if m.tau_s > 0.0 { 1.0 - (-dt / m.tau_s).exp() } else { 1.0 };
        self.volts_left += (cmd_left.clamp(-12.0, 12.0) - self.volts_left) * k;
        self.volts_right += (cmd_right.clamp(-12.0, 12.0) - self.volts_right) * k;

        let v_lin = 0.5 * (self.volts_left + self.volts_right) - 0.5 * m.fwd_extra - m.slope_volts(self.theta);
        let v_ang = 0.5 * (self.volts_left - self.volts_right);
        let (v0, w0) = (self.v, self.w);
        let ht = m.half_track_m;
        let (vl0, vr0) = (v0 + w0 * ht, v0 - w0 * ht);
        let at_rest = v0.abs() < AT_REST && w0.abs() < AT_REST;
        let (mut v, mut w) = if m.scrub_fade > 0.0 && !at_rest {
            // Kinetic, per wheel (signs smoothed over SIGN_BAND so the friction is continuous).
            let sg = |x: f64| (x / SIGN_BAND).clamp(-1.0, 1.0);
            let half = 0.5 * m.left_easier;
            let (fl, fr) = ((m.ks_lin - half) * sg(vl0), (m.ks_lin + half) * sg(vr0));
            let scrub = (m.ks_ang - m.ks_lin).max(0.0);
            let sr = w0 * m.scrub_fade;
            let f_scrub = scrub * sr / (v0 * v0 + sr * sr).sqrt().max(SIGN_BAND);
            let a = (v_lin - 0.5 * (fl + fr) - m.kv_lin * v0) / m.ka_lin;
            let alpha = (v_ang - 0.5 * (fl - fr) - f_scrub - m.kv_ang * w0) / m.ka_ang;
            // Slowing into the sign band with too few volts to keep going: static friction holds
            // (without this the smoothed sign lets a robot below kS creep). Not while speeding up
            // from rest (a small imbalance starting a drift or a spin's translation).
            let hold = |s0: f64, s: f64, volts: f64, ks: f64, scale: f64| {
                if (s * scale).abs() < 0.2 * SIGN_BAND && s.abs() < s0.abs() && volts.abs() <= ks { 0.0 } else { s }
            };
            (hold(v0, v0 + a * dt, v_lin, m.ks_lin, 1.0), hold(w0, w0 + alpha * dt, v_ang, m.ks_ang, ht))
        } else {
            // Axis-wise; the left side's easier friction as extra volts in each side's direction.
            let dir = |speed: f64, volts: f64| if speed.abs() > AT_REST { speed.signum() } else { volts.signum() };
            let (el, er) = (0.5 * m.left_easier * dir(vl0, self.volts_left), -0.5 * m.left_easier * dir(vr0, self.volts_right));
            (
                advance(v0, v_lin + 0.5 * (el + er), m.ks_lin, m.kv_lin, m.ka_lin, dt),
                advance(w0, v_ang + 0.5 * (el - er), m.ks_ang, m.kv_ang, m.ka_ang, dt),
            )
        };

        // Traction limit on each wheel's acceleration, then the speed limit on each wheel.
        if m.max_accel > 0.0 {
            let max_dv = m.max_accel * dt;
            let dv = (v - v0).clamp(-max_dv, max_dv);
            let dw = (w - w0).clamp(-max_dv / ht, max_dv / ht);
            v = v0 + dv;
            w = w0 + dw;
        }
        if m.max_vel > 0.0 {
            let over = (v.abs() + w.abs() * ht) / m.max_vel;
            if over > 1.0 {
                v /= over;
                w /= over;
            }
        }

        self.integrate(m, v0, w0, v, w, dt)
    }

    /// Advance by `dt` seconds with both sides braked in `Coast` mode: friction only.
    pub fn coast(&mut self, m: &Model, dt: f64) -> Step {
        if m.coast_lin <= 0.0 || m.coast_ang <= 0.0 {
            return self.step(m, 0.0, 0.0, dt);
        }
        // Open circuit: nothing applied; the next command starts the lag from 0 V.
        self.volts_left = 0.0;
        self.volts_right = 0.0;
        let slow = |s: f64, d: f64| s.signum() * (s.abs() - d.max(0.0) * dt).max(0.0);
        let (v0, w0) = (self.v, self.w);
        // Uphill slows a coasting robot more, downhill less.
        let pull = if m.slope == 0.0 { 0.0 } else { G * m.slope.sin() * self.theta.cos() * v0.signum() };
        let (v, w) = (slow(v0, m.coast_lin + pull), slow(w0, m.coast_ang));
        self.integrate(m, v0, w0, v, w, dt)
    }

    /// Trapezoidal integration of the speeds, pose at the mid-step heading.
    fn integrate(&mut self, m: &Model, v0: f64, w0: f64, v: f64, w: f64, dt: f64) -> Step {
        let ht = m.half_track_m;
        let forward_m = 0.5 * (v0 + v) * dt;
        let turn_rad = 0.5 * (w0 + w) * dt;
        let mid = self.theta + 0.5 * turn_rad;
        let (s, c) = mid.sin_cos();
        self.x_in += forward_m * s / IN_TO_M;
        self.y_in += forward_m * c / IN_TO_M;
        self.theta += turn_rad;
        self.v = v;
        self.w = w;
        Step {
            forward_m,
            turn_rad,
            left_m: forward_m + turn_rad * ht,
            right_m: forward_m - turn_rad * ht,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model() -> Model {
        Model {
            half_track_m: 0.157,
            ks_lin: 0.5,
            kv_lin: 7.29,
            ka_lin: 1.0,
            ks_ang: 0.5,
            kv_ang: 1.145,
            ka_ang: 0.157,
            tau_s: 0.0,
            max_vel: 0.0,
            max_accel: 0.0,
            coast_lin: 0.0,
            coast_ang: 0.0,
            fwd_extra: 0.0,
            slope: 0.0,
            left_easier: 0.0,
            scrub_fade: 0.0,
        }
    }

    #[test]
    fn stiction_holds_below_ks() {
        let mut b = Body::default();
        for _ in 0..1000 {
            b.step(&model(), 0.4, 0.4, 0.001);
        }
        assert_eq!((b.x_in, b.y_in, b.v), (0.0, 0.0, 0.0));
    }

    #[test]
    fn steady_state_speed_matches_kv() {
        let m = model();
        let mut b = Body::default();
        for _ in 0..5000 {
            b.step(&m, 6.0, 6.0, 0.001);
        }
        let expect = (6.0 - m.ks_lin) / m.kv_lin;
        assert!((b.v - expect).abs() < 1e-6, "v {} vs {}", b.v, expect);
        assert!(b.x_in.abs() < 1e-9 && b.y_in > 0.0, "drives along +Y at heading 0");
    }

    #[test]
    fn left_faster_turns_clockwise() {
        let mut b = Body::default();
        for _ in 0..500 {
            b.step(&model(), 6.0, -6.0, 0.001);
        }
        assert!(b.theta > 0.0 && b.w > 0.0);
        assert!(b.x_in.abs() < 1e-9 && b.y_in.abs() < 1e-9, "spins in place");
    }

    #[test]
    fn coasting_stops_and_never_reverses() {
        let m = model();
        let mut b = Body { v: 1.0, ..Body::default() };
        for _ in 0..5000 {
            b.step(&m, 0.0, 0.0, 0.001);
            assert!(b.v >= 0.0);
        }
        assert_eq!(b.v, 0.0);
    }

    #[test]
    fn coast_mode_slows_at_constant_friction_and_stops() {
        let m = Model { coast_lin: 0.8, coast_ang: 14.0, ..model() };
        let mut b = Body { v: 0.8, w: -1.4, volts_left: 5.0, ..Body::default() };
        let mut travel = 0.0;
        for _ in 0..2000 {
            travel += b.coast(&m, 0.001).forward_m;
        }
        assert_eq!((b.v, b.w, b.volts_left), (0.0, 0.0, 0.0));
        // v^2 / (2 a) = 0.4 m, much further than braking against back-EMF at 0 V.
        assert!((travel - 0.4).abs() < 1e-3, "coasted {travel} m");
        let mut braked = Body { v: 0.8, ..Body::default() };
        let mut short = 0.0;
        for _ in 0..2000 {
            short += braked.step(&m, 0.0, 0.0, 0.001).forward_m;
        }
        assert!(short < 0.5 * travel, "0 V stops in {short} m");
    }

    #[test]
    fn motor_lag_is_first_order() {
        let m = Model { tau_s: 0.05, ..model() };
        let mut b = Body::default();
        for _ in 0..50 {
            b.step(&m, 10.0, 10.0, 0.001);
        }
        // After one time constant, 1 - 1/e of the step.
        assert!((b.volts_left - 10.0 * (1.0 - (-1.0f64).exp())).abs() < 1e-9);
    }
}
