//! Phase 1b: timed trajectory. The 1-D profile is laid along a path (a cubic Bezier from the
//! current pose to the target pose) or a turn in place, sampled every 10 ms into a fixed
//! buffer.
//!
//! Everything Ramsete needs per tick is computed here, once per move: reference pose, v, omega,
//! the Ramsete gain `k` (which has the only `sqrt`), and wheel accelerations for feedforward.
//! The control loop then just reads sample `i` on tick `i`.
//!
//! Units: metres, radians, seconds. Frame matches odometry: theta = 0 along +Y, clockwise
//! positive, omega clockwise positive.

use alloc::boxed::Box;
use alloc::vec;
use core::f64::consts::PI;

use super::controller::Gains;
use super::profile::{Limits, Profile};
use crate::angle::wrap_to_pi;
use crate::config::{
    HALF_TRACK_M, INV_LOOP_DT, IN_TO_M, LOOP_DT, PATH_TANGENT_SCALE, PATH_VOLTS,
    TRAJECTORY_MAX_SAMPLES,
};
use crate::localization::Pose;
use crate::math;

/// One 10 ms reference point.
#[derive(Clone, Copy, Default)]
pub struct Sample {
    pub x: f64,
    pub y: f64,
    pub theta: f64,
    /// Robot speed (m/s), negative when driving backwards.
    pub v: f64,
    /// Turn rate (rad/s), clockwise positive.
    pub omega: f64,
    /// Ramsete gain `2*zeta*sqrt(omega^2 + b*v^2)` (at least `k_min`), precomputed so the loop
    /// has no `sqrt`.
    pub k: f64,
    /// Path acceleration (m/s^2) and angular acceleration (rad/s^2, clockwise) for kA.
    pub a: f64,
    pub alpha: f64,
}

pub enum GenError {
    /// Start and end are the same point (or the same heading, for a turn).
    TooShort,
    /// The move would take longer than `TRAJECTORY_MAX_SAMPLES` ticks.
    TooLong,
}

/// Paths shorter than this (or turns smaller than this, in rad) are "already there".
const MIN_LENGTH: f64 = 1e-3;
/// Arc-length table resolution for mapping distance along the path to the Bezier parameter.
const ARC_SEGMENTS: usize = 64;

pub struct Trajectory {
    /// Boxed: about 64 KB, too big to keep on the stack. Allocated once at boot.
    samples: Box<[Sample; TRAJECTORY_MAX_SAMPLES]>,
    len: usize,
}

impl Trajectory {
    pub fn new() -> Self {
        // Built straight on the heap (a `Box::new([..])` would build it on the stack first).
        let samples = vec![Sample::default(); TRAJECTORY_MAX_SAMPLES]
            .into_boxed_slice()
            .try_into()
            .unwrap_or_else(|_| unreachable!("vec has exactly TRAJECTORY_MAX_SAMPLES items"));
        Self { samples, len: 0 }
    }

    pub fn samples(&self) -> &[Sample] {
        &self.samples[..self.len]
    }

    /// The reference at fractional sample index `pos` (clamped to the trajectory), linearly
    /// interpolated between the two samples around it. `Ramsete`'s `k` is interpolated too, so
    /// there's still no `sqrt` per tick.
    pub fn at(&self, pos: f64) -> Sample {
        let last = self.len.saturating_sub(1);
        let pos = pos.clamp(0.0, last as f64);
        let i = (pos as usize).min(last);
        let (a, b) = (self.samples[i], self.samples[(i + 1).min(last)]);
        let f = pos - i as f64;
        if f == 0.0 {
            return a;
        }
        let lerp = |p: f64, q: f64| p + (q - p) * f;
        Sample {
            x: lerp(a.x, b.x),
            y: lerp(a.y, b.y),
            theta: wrap_to_pi(a.theta + wrap_to_pi(b.theta - a.theta) * f),
            v: lerp(a.v, b.v),
            omega: lerp(a.omega, b.omega),
            k: lerp(a.k, b.k),
            a: lerp(a.a, b.a),
            alpha: lerp(a.alpha, b.alpha),
        }
    }

    pub fn duration_s(&self) -> f64 {
        self.len as f64 * LOOP_DT
    }

    /// Path from `start` to `end` (poses in inches, like odometry). `reverse` drives it
    /// backwards. Starts at path speed `v0` and ends at `v_end` (0 = stop; > 0 = chained).
    /// `gains` sets Ramsete's per-sample `k` and the feedforward voltage cap.
    #[allow(clippy::too_many_arguments, reason = "runs once per move; each is a separate input")]
    pub fn path(
        &mut self,
        start: Pose,
        end: Pose,
        reverse: bool,
        v0: f64,
        v_end: f64,
        lim: &Limits,
        gains: &Gains,
    ) -> Result<(), GenError> {
        // Travel direction at each end. Driving backwards, the robot travels tail-first.
        let flip = if reverse { PI } else { 0.0 };
        let p0 = Vec2::new(start.x * IN_TO_M, start.y * IN_TO_M);
        let p3 = Vec2::new(end.x * IN_TO_M, end.y * IN_TO_M);
        let chord = (p3 - p0).length();
        if chord < MIN_LENGTH {
            return Err(GenError::TooShort);
        }
        let handle = PATH_TANGENT_SCALE * chord;
        let curve = Bezier {
            p0,
            p1: p0 + Vec2::heading(start.theta + flip) * handle,
            p2: p3 - Vec2::heading(end.theta + flip) * handle,
            p3,
        };
        let arc = ArcTable::new(&curve);

        // Slow the whole move down if it has a tight curve, so the outer wheel never has to go
        // faster than v_max: v_outer = v * (1 + |kappa| * half_track).
        let wheel_cap = lim.v_max / (1.0 + arc.max_curvature * HALF_TRACK_M);
        let lim = Limits { v_max: wheel_cap.min(volts_cap(gains, arc.max_curvature)), ..*lim };

        let profile = Profile::new(arc.length, v0, v_end, &lim);
        self.write_speeds(&profile, arc.length)?;

        // Lay each tick's distance along the curve.
        let sign = if reverse { -1.0 } else { 1.0 };
        let mut s = 0.0;
        let mut prev_v = 0.0;
        let mut cursor = 0;
        for (k, sample) in self.samples[..self.len].iter_mut().enumerate() {
            let v = sample.v;
            if k > 0 {
                s += 0.5 * (prev_v + v) * LOOP_DT;
            }
            prev_v = v;

            let u = arc.param_at(s, &mut cursor);
            let pos = curve.point(u);
            let d1 = curve.d1(u);
            let d2 = curve.d2(u);
            // Travel heading, clockwise from +Y.
            let travel = math::atan2(d1.x, d1.y);
            // Signed curvature in this frame: d(heading)/ds.
            let speed_sq = d1.dot(d1);
            let kappa = if speed_sq > 1e-12 {
                (d1.y * d2.x - d1.x * d2.y) / (speed_sq * math::sqrt(speed_sq))
            } else {
                0.0
            };

            *sample = Sample {
                x: pos.x,
                y: pos.y,
                theta: wrap_to_pi(travel + flip),
                v: sign * v,
                omega: kappa * v, // same sign forwards or backwards
                ..Sample::default()
            };
        }
        self.finish(gains);
        Ok(())
    }

    /// Fill `samples[..].v` with the profile, scaled so it integrates to exactly `distance`.
    fn write_speeds(&mut self, profile: &Profile, distance: f64) -> Result<(), GenError> {
        let len = profile.len();
        if len > TRAJECTORY_MAX_SAMPLES {
            self.len = 0;
            return Err(GenError::TooLong);
        }
        let mut total = 0.0;
        let mut prev = 0.0;
        for (k, v) in profile.speeds().enumerate() {
            if k > 0 {
                total += 0.5 * (prev + v) * LOOP_DT;
            }
            prev = v;
            self.samples[k].v = v;
        }
        // Tiny correction (well under 1%) for the moving average and the 10 ms rounding.
        let scale = if total > 0.0 { distance / total } else { 1.0 };
        for sample in &mut self.samples[..len] {
            sample.v *= scale;
        }
        self.len = len;
        Ok(())
    }

    /// Ramsete gain and accelerations for every sample.
    fn finish(&mut self, g: &Gains) {
        let n = self.len;
        for k in 0..n {
            let (lo, hi) = (k.saturating_sub(1), (k + 1).min(n - 1));
            // Central difference inside, one-sided at the ends.
            let inv_span = if hi - lo == 2 { 0.5 * INV_LOOP_DT } else { INV_LOOP_DT };
            let (before, after) = (self.samples[lo], self.samples[hi]);
            let accel = if hi > lo { (after.v - before.v) * inv_span } else { 0.0 };
            let alpha = if hi > lo { (after.omega - before.omega) * inv_span } else { 0.0 };

            let s = &mut self.samples[k];
            s.k = (2.0 * g.zeta * math::sqrt(s.omega * s.omega + g.b * s.v * s.v)).max(g.k_min);
            s.a = accel;
            s.alpha = alpha;
        }
    }
}

/// Fastest path speed whose cruise feedforward fits in `PATH_VOLTS` on the outer wheel at
/// curvature `kappa` (1/m): kS + kV*v + kS_ang + kV_ang*|kappa|*v <= PATH_VOLTS.
pub fn volts_cap(g: &Gains, kappa: f64) -> f64 {
    let ks = g.ks + if kappa > 0.0 { g.ks_ang } else { 0.0 };
    (PATH_VOLTS - ks).max(0.0) / (g.kv + g.kv_ang * kappa.abs())
}

/// Cumulative arc length at evenly spaced Bezier parameters, so distance along the path can be
/// turned back into a parameter. Bezier parameters aren't evenly spaced in distance.
struct ArcTable {
    s: [f64; ARC_SEGMENTS + 1],
    length: f64,
    max_curvature: f64,
}

impl ArcTable {
    fn new(curve: &Bezier) -> Self {
        let mut s = [0.0; ARC_SEGMENTS + 1];
        let mut max_curvature: f64 = 0.0;
        let mut prev = curve.p0;
        for (i, slot) in s.iter_mut().enumerate() {
            let u = i as f64 / ARC_SEGMENTS as f64;
            let p = curve.point(u);
            if i > 0 {
                *slot = (p - prev).length();
            }
            prev = p;
            let (d1, d2) = (curve.d1(u), curve.d2(u));
            let speed_sq = d1.dot(d1);
            if speed_sq > 1e-12 {
                let kappa = (d1.y * d2.x - d1.x * d2.y) / (speed_sq * math::sqrt(speed_sq));
                max_curvature = max_curvature.max(kappa.abs());
            }
        }
        for i in 1..=ARC_SEGMENTS {
            s[i] += s[i - 1];
        }
        Self { length: s[ARC_SEGMENTS], s, max_curvature }
    }

    /// Bezier parameter at arc length `s`. `cursor` remembers where the last lookup ended:
    /// distances only increase along a trajectory, so the search never restarts.
    fn param_at(&self, s: f64, cursor: &mut usize) -> f64 {
        while *cursor < ARC_SEGMENTS - 1 && self.s[*cursor + 1] < s {
            *cursor += 1;
        }
        let (a, b) = (self.s[*cursor], self.s[*cursor + 1]);
        let frac = if b > a { ((s - a) / (b - a)).clamp(0.0, 1.0) } else { 0.0 };
        (*cursor as f64 + frac) / ARC_SEGMENTS as f64
    }
}

struct Bezier {
    p0: Vec2,
    p1: Vec2,
    p2: Vec2,
    p3: Vec2,
}

impl Bezier {
    fn point(&self, u: f64) -> Vec2 {
        let v = 1.0 - u;
        self.p0 * (v * v * v) + self.p1 * (3.0 * v * v * u) + self.p2 * (3.0 * v * u * u) + self.p3 * (u * u * u)
    }

    fn d1(&self, u: f64) -> Vec2 {
        let v = 1.0 - u;
        ((self.p1 - self.p0) * (v * v) + (self.p2 - self.p1) * (2.0 * v * u) + (self.p3 - self.p2) * (u * u)) * 3.0
    }

    fn d2(&self, u: f64) -> Vec2 {
        let a = self.p2 - self.p1 * 2.0 + self.p0;
        let b = self.p3 - self.p2 * 2.0 + self.p1;
        (a * (1.0 - u) + b * u) * 6.0
    }
}

#[derive(Clone, Copy)]
struct Vec2 {
    x: f64,
    y: f64,
}

impl Vec2 {
    const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    /// Unit vector pointing along a heading (clockwise from +Y).
    fn heading(theta: f64) -> Self {
        let (s, c) = math::sin_cos(theta);
        Self::new(s, c)
    }

    fn dot(self, o: Self) -> f64 {
        self.x * o.x + self.y * o.y
    }

    fn length(self) -> f64 {
        math::sqrt(self.dot(self))
    }
}

impl core::ops::Add for Vec2 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y)
    }
}

impl core::ops::Sub for Vec2 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y)
    }
}

impl core::ops::Mul<f64> for Vec2 {
    type Output = Self;
    fn mul(self, k: f64) -> Self {
        Self::new(self.x * k, self.y * k)
    }
}
