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
//! moving robot. Wheel surface speeds are clamped to `max_vel` and wheel accelerations to
//! `max_accel` (when > 0). The pose integrates at the mid-step heading. Frame: x East, y North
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
        }
    }
}

/// Speed after `dt` under `V = kS*sgn(v) + kV*v + kA*a`, with static friction.
fn advance(speed: f64, volts: f64, ks: f64, kv: f64, ka: f64, dt: f64) -> f64 {
    const AT_REST: f64 = 1e-9;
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

        let v_lin = 0.5 * (self.volts_left + self.volts_right);
        let v_ang = 0.5 * (self.volts_left - self.volts_right);
        let (v0, w0) = (self.v, self.w);
        let mut v = advance(v0, v_lin, m.ks_lin, m.kv_lin, m.ka_lin, dt);
        let mut w = advance(w0, v_ang, m.ks_ang, m.kv_ang, m.ka_ang, dt);

        // Traction limit on each wheel's acceleration, then the speed limit on each wheel.
        let ht = m.half_track_m;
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

        // Trapezoidal integration of the speeds, pose at the mid-step heading.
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
