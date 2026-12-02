//! Phase 1a: 1-D motion profile, i.e. speed along a path over time, one value per 10 ms tick.
//!
//! Built in two steps:
//! 1. A **trapezoid** (accelerate at `a_max`, cruise at `v_max`, decelerate), from any start
//!    speed to any end speed, so chained moves can start already moving.
//! 2. A **moving average** over `jerk_time` turns it into an **S-curve**. Averaging a
//!    trapezoid's speed over a window of length T ramps the acceleration up and down linearly
//!    over T instead of stepping it, which is exactly a jerk-limited profile. It never exceeds
//!    `v_max` or `a_max`, and the start and end speeds are unchanged.
//!
//! This only runs once per move, when the trajectory is generated, never per tick.

use crate::config::{INV_LOOP_DT, LOOP_DT};
use crate::math;

#[derive(Clone, Copy)]
pub struct Limits {
    /// Path speed (m/s), or angular speed (rad/s) for a turn in place.
    pub v_max: f64,
    pub a_max: f64,
    /// Seconds to ramp acceleration up/down. 0 = plain trapezoid.
    pub jerk_time: f64,
}

/// Speed profile for one move. Iterate `speeds()` for the per-tick values.
pub struct Profile {
    trap: Trapezoid,
    /// Moving-average window, in ticks (1 = no smoothing).
    window: usize,
    inv_window: f64,
    len: usize,
}

impl Profile {
    /// Profile covering `distance` (> 0), starting at `v0` and ending at `v_end` (both >= 0).
    pub fn new(distance: f64, v0: f64, v_end: f64, lim: &Limits) -> Self {
        let window = (math::round(lim.jerk_time * INV_LOOP_DT) as usize).max(1);
        let v_end = v_end.min(lim.v_max);

        // The moving average stretches the start and end by about half a window each, which
        // adds roughly (window-1)/2 ticks of travel at v0 and at v_end. Plan the trapezoid that
        // much shorter, so the smoothed profile lands close to `distance`. The trajectory then
        // scales out the last fraction of a percent exactly.
        let padding = (window - 1) as f64 * 0.5 * LOOP_DT * (v0 + v_end);
        let planned = (distance - padding).max(0.5 * distance);

        let trap = Trapezoid::new(planned, v0, v_end, lim.v_max, lim.a_max);
        let raw_ticks = math::ceil(trap.t_end * INV_LOOP_DT) as usize;
        Self { trap, window, inv_window: 1.0 / window as f64, len: raw_ticks + window }
    }

    /// Number of 10 ms samples, including the first (= v0) and last (= end speed).
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Smoothed speed for each tick, in order.
    pub fn speeds(&self) -> impl Iterator<Item = f64> + '_ {
        let raw = |tick: isize| self.trap.speed(tick as f64 * LOOP_DT);
        let w = self.window as isize;
        // Running sum of the last `window` raw speeds. Before t = 0 everything is v0.
        (0..self.len as isize).scan(w as f64 * self.trap.v0, move |sum, k| {
            *sum += raw(k) - raw(k - w);
            Some(*sum * self.inv_window)
        })
    }
}

/// Trapezoidal speed over time: accelerate (or decelerate) to `vp`, cruise, then go to the
/// end speed. Covers every combination of start/end speed.
struct Trapezoid {
    v0: f64,
    vp: f64,
    ve: f64,
    /// Signed acceleration of the first and last phases.
    a1: f64,
    a3: f64,
    t1: f64,
    t2: f64,
    t_end: f64,
}

impl Trapezoid {
    fn new(d: f64, v0: f64, ve: f64, v_max: f64, a: f64) -> Self {
        let (v0sq, vesq) = (v0 * v0, ve * ve);

        if v0sq > vesq + 2.0 * a * d {
            // Coming in too fast to slow to `ve` within `d` at `a_max` (only possible when
            // chaining into a very short move): decelerate harder, over the whole move.
            let a3 = (vesq - v0sq) / (2.0 * d);
            let t3 = (ve - v0) / a3;
            return Self { v0, vp: v0, ve, a1: 0.0, a3, t1: 0.0, t2: 0.0, t_end: t3 };
        }
        if vesq > v0sq + 2.0 * a * d {
            // `ve` isn't reachable within `d`: accelerate the whole way and end slower.
            let ve = math::sqrt(v0sq + 2.0 * a * d);
            let t1 = (ve - v0) / a;
            return Self { v0, vp: ve, ve, a1: a, a3: 0.0, t1, t2: 0.0, t_end: t1 };
        }

        // General case. Peak speed: v_max, or lower if the move is too short to reach it.
        let vp = v_max.min(math::sqrt((2.0 * a * d + v0sq + vesq) * 0.5));
        let a1 = if vp >= v0 { a } else { -a }; // starting above v_max means slowing down first
        let t1 = (vp - v0) / a1;
        let d1 = (vp * vp - v0sq) / (2.0 * a1);
        let t3 = (vp - ve) / a;
        let d3 = (vp * vp - vesq) / (2.0 * a);
        let t2 = if vp > 0.0 { (d - d1 - d3).max(0.0) / vp } else { 0.0 };
        Self { v0, vp, ve, a1, a3: -a, t1, t2, t_end: t1 + t2 + t3 }
    }

    fn speed(&self, t: f64) -> f64 {
        if t <= 0.0 {
            self.v0
        } else if t < self.t1 {
            self.v0 + self.a1 * t
        } else if t < self.t1 + self.t2 {
            self.vp
        } else if t < self.t_end {
            self.vp + self.a3 * (t - self.t1 - self.t2)
        } else {
            self.ve
        }
    }
}
