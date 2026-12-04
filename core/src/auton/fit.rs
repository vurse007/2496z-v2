//! `CALIB_PRINT`'s fitter: turns the CALIB logs of one run into the drivetrain numbers
//! `sim_params.json` and `config.rs` need, on the brain, with a fit quality for each.
//!
//! Model (the same one the simulator integrates and the controller's feedforward uses):
//!
//! ```text
//! V_lin = (V_left + V_right)/2 = kS*sgn(v) + kV*v + kA*a          v: m/s, a: m/s^2
//! V_ang = (V_left - V_right)/2 = kS*sgn(w) + kV*w + kA*alpha      w: rad/s clockwise
//! ```
//!
//! where V is the commanded voltage passed through a first-order lag `tau` (how long the
//! motors take to respond to a new command).
//!
//! - Speeds and accelerations come from **positions**, not the motors' filtered velocity
//!   readings (which are noisy and lag): **v** from the average drive-motor encoder travel, with
//!   the controller's wheel geometry (the same units it measures speed in); **w** from the
//!   encoders' left-right difference over the effective track width the spin measures in the
//!   same run (the spin ties that scale to the IMU over a full turn). Each regression point is a
//!   window of +/-`DERIV_TICKS` samples, with volts and speed averaged exactly the way the
//!   window's acceleration estimate is, so the fit has no smoothing lag.
//! - kS, kV, kA are one least-squares fit over the ramp and step drive phases (moving samples
//!   only). **Velocity R^2** is how well the fit explains the ramps; **acceleration R^2** is how
//!   well `kA*a` explains what's left of the steps once the kS/kV part is taken out (the same
//!   two numbers WPILib SysId reports).
//! - **tau** is the lag in 0..`TAU_MAX_S` that minimises the linear fit's error.
//! - **Effective track width** from the spin: `(left travel - right travel) / turn`, with
//!   motor travel. Tracking-wheel offsets from the spin too: `pod travel / turn` (the
//!   `offset_in` convention in `config.rs`).
//!
//! Nothing here is guessed: a value that can't be fitted from the run comes back `None`.

use alloc::vec::Vec;
use core::f64::consts::PI;
use core::fmt::{self, Write};

use super::calib::Test;
use crate::config::{self, DRIVE_IN_PER_MOTOR_DEG, WHEEL_MPS_PER_MOTOR_RPM};
use crate::math;

/// Central-difference half-width (samples) for velocity -> acceleration.
pub const DERIV_TICKS: usize = 3;
/// Moving thresholds: slower samples are left out (static friction makes them meaningless).
const MOVING_MPS: f64 = 0.02;
const MOVING_RADPS: f64 = 0.05;
/// Lag search range and step.
pub const TAU_MAX_S: f64 = 0.15;
const TAU_STEP_S: f64 = 0.005;
/// Least samples for a fit to count.
const MIN_RAMP_SAMPLES: usize = 50;
const MIN_STEP_SAMPLES: usize = 20;
/// Warn below these.
pub const MIN_R2_VEL: f64 = 0.9;
pub const MIN_R2_ACC: f64 = 0.2;

/// One 10 ms CALIB log row. `NAN` = reading unavailable.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    /// Seconds since the test started.
    pub t: f64,
    /// Commanded volts (0 in the stop after the drive phase).
    pub volts_left: f64,
    pub volts_right: f64,
    /// Drive side velocity, rpm at the cartridge output, and position, motor degrees.
    pub vel_left_rpm: f64,
    pub vel_right_rpm: f64,
    pub pos_left_deg: f64,
    pub pos_right_deg: f64,
    /// IMU rotation, degrees, clockwise positive, continuous.
    pub imu_rotation_deg: f64,
    /// Tracking wheels, raw sensor degrees.
    pub vertical_deg: f64,
    pub horizontal_deg: f64,
}

/// One test's full log (drive phase and stop).
pub struct Log<'a> {
    pub test: Test,
    pub samples: &'a [Sample],
}

/// kS/kV/kA with their fit quality.
#[derive(Clone, Copy, Debug)]
pub struct Ff {
    pub ks: f64,
    pub kv: f64,
    pub ka: f64,
    pub r2_vel: f64,
    pub r2_acc: f64,
    pub n_ramp: usize,
    pub n_step: usize,
}

#[derive(Clone, Copy, Debug)]
pub struct Spin {
    pub turned_deg: f64,
    pub track_in: f64,
    pub vertical_offset_in: Option<f64>,
    pub horizontal_offset_in: Option<f64>,
}

/// What the validation moves did, by odometry, for comparing with a tape measure.
#[derive(Clone, Copy, Debug, Default)]
pub struct Validation {
    /// Odometry at the end of the straight 48 in move: (x, y in, heading deg).
    pub straight: Option<(f64, f64, f64)>,
    /// IMU heading change over the 90 deg turn.
    pub turn_deg: Option<f64>,
}

/// Everything `CALIB_PRINT` prints in its summary.
#[derive(Clone, Copy, Debug, Default)]
pub struct Summary {
    pub linear: Option<Ff>,
    pub angular: Option<Ff>,
    pub tau_s: Option<f64>,
    /// Fastest wheel speed (m/s) and largest acceleration (m/s^2) seen in the run.
    pub max_vel_seen: Option<f64>,
    pub max_accel_seen: Option<f64>,
    /// Acceleration (m/s^2) a linear step sat flat at, if one was traction-limited.
    pub traction_limit: Option<f64>,
    pub spin: Option<Spin>,
    pub validation: Validation,
    pub battery_start: Option<f64>,
    pub battery_end: Option<f64>,
}

/// One point for the regression: volts, speed, acceleration.
#[derive(Clone, Copy)]
struct Pt {
    u: f64,
    x: f64,
    a: f64,
    step: bool,
}

#[derive(Clone, Copy)]
enum Axis {
    Linear,
    Angular,
}

impl Axis {
    const fn tests(self) -> &'static [Test] {
        match self {
            Self::Linear => &[Test::RampFwd, Test::RampRev, Test::StepFwd, Test::StepRev],
            Self::Angular => &[Test::AngRamp, Test::AngStep],
        }
    }
    const fn moving(self) -> f64 {
        match self {
            Self::Linear => MOVING_MPS,
            Self::Angular => MOVING_RADPS,
        }
    }
}

/// Position series for one log, `NAN` where unknown. Linear: metres of wheel travel (average
/// of both sides' motor encoders, with the controller's geometry). Angular: radians turned,
/// from the encoders' left-right difference over the effective track width `track_in` (from
/// this run's spin, which ties it to the IMU over a whole turn). Differentiating the IMU itself
/// every 10 ms would turn its per-sample noise into large turn-rate noise.
fn positions(log: &Log, axis: Axis, track_in: f64) -> Vec<f64> {
    const M_PER_MOTOR_DEG: f64 = DRIVE_IN_PER_MOTOR_DEG * config::IN_TO_M;
    let rad_per_motor_deg = DRIVE_IN_PER_MOTOR_DEG / track_in;
    log.samples
        .iter()
        .map(|r| match axis {
            Axis::Linear => 0.5 * (r.pos_left_deg + r.pos_right_deg) * M_PER_MOTOR_DEG,
            Axis::Angular => (r.pos_left_deg - r.pos_right_deg) * rad_per_motor_deg,
        })
        .collect()
}

/// A step whose acceleration sits flat within `PLATEAU_FRAC` of its peak for at least
/// `PLATEAU_TICKS` windows is traction-limited (wheels slipping, or the drive's acceleration
/// limit): the volts aren't what sets the acceleration there. A step the motors limit only
/// touches its peak briefly.
const PLATEAU_TICKS: usize = 8;
const PLATEAU_FRAC: f64 = 0.97;

/// Regression points from every log on `axis`, with the command lagged by `tau`, and the
/// traction-limited acceleration if a step hit one (those windows are left out).
fn points(logs: &[Log], axis: Axis, tau: f64, track_in: f64) -> (Vec<Pt>, Option<f64>) {
    let mut pts = Vec::new();
    let mut plateau: Option<f64> = None;
    for log in logs.iter().filter(|l| axis.tests().contains(&l.test)) {
        let step = matches!(log.test, Test::StepFwd | Test::StepRev | Test::AngStep);
        let s = log.samples;
        let pos = positions(log, axis, track_in);
        // Mean applied volts over each sample's interval [t_j, t_j+1]: the command at sample j
        // holds until the next sample, through a first-order lag `tau` (exact for that model).
        let mut u = Vec::with_capacity(s.len());
        let mut state = 0.0; // applied volts at t_j
        for j in 0..s.len() {
            let cmd = match axis {
                Axis::Linear => 0.5 * (s[j].volts_left + s[j].volts_right),
                Axis::Angular => 0.5 * (s[j].volts_left - s[j].volts_right),
            };
            let dt = if j + 1 < s.len() { s[j + 1].t - s[j].t } else if j > 0 { s[j].t - s[j - 1].t } else { 0.0 };
            if tau > 0.0 && dt > 0.0 {
                let decay = math::exp(-dt / tau);
                u.push(cmd + (state - cmd) * tau / dt * (1.0 - decay));
                state = cmd + (state - cmd) * decay;
            } else {
                u.push(cmd);
                state = cmd;
            }
        }
        let driving = |r: &Sample| r.volts_left != 0.0 || r.volts_right != 0.0;
        // Mean speed over each interval [t_j, t_j+1], exact from positions.
        let vbar: Vec<f64> = (0..s.len().saturating_sub(1)).map(|j| (pos[j + 1] - pos[j]) / (s[j + 1].t - s[j].t)).collect();
        // Speed at sample i: central difference of position over +/-1 sample.
        let v_at = |i: usize| (pos[i + 1] - pos[i - 1]) / (s[i + 1].t - s[i - 1].t);
        // Window [lo, hi] = [i-K, i+K]: a = (v(hi) - v(lo)) / (t_hi - t_lo) is the speed change
        // weighted by a trapezoid over intervals lo-1..=hi (weights 1/4, 3/4, 1, ..., 1, 3/4,
        // 1/4). Volts and speed are averaged with the same weights, so the model
        // kA*a + kV*v + kS = V holds for the window exactly (no smoothing lag, no velocity
        // noise: encoder positions, not the motors' filtered velocity).
        let k = DERIV_TICKS;
        let first = pts.len();
        for i in (k + 1)..s.len().saturating_sub(k + 1) {
            let (lo, hi) = (i - k, i + k);
            let span = s[hi].t - s[lo].t;
            let intervals = lo - 1..=hi;
            if !s[intervals.clone()].iter().all(driving)
                || span.is_nan()
                || span <= 0.0
                || !vbar[intervals.clone()].iter().all(|v| v.is_finite())
            {
                continue;
            }
            let weight = |j: usize| match j {
                _ if j + 1 == lo || j == hi => 0.25,
                _ if j == lo || j + 1 == hi => 0.75,
                _ => 1.0,
            };
            let total = (hi - lo) as f64;
            let u_mean = intervals.clone().map(|j| weight(j) * u[j]).sum::<f64>() / total;
            let x_mean = intervals.map(|j| weight(j) * vbar[j]).sum::<f64>() / total;
            if x_mean.abs() < axis.moving() {
                continue;
            }
            pts.push(Pt { u: u_mean, x: x_mean, a: (v_at(hi) - v_at(lo)) / span, step });
        }
        if step && let Some((end, level)) = traction_plateau(&pts[first..]) {
            plateau = Some(plateau.map_or(level, |p: f64| p.max(level)));
            // Drop the clipped stretch and the windows that overlap it.
            pts.drain(first..(first + end + 1 + k).min(pts.len()));
        }
    }
    (pts, plateau)
}

/// `(index of the plateau's last window, mean |a| on it)` if `pts` has a traction plateau.
fn traction_plateau(pts: &[Pt]) -> Option<(usize, f64)> {
    let peak = pts.iter().map(|p| p.a.abs()).reduce(f64::max)?;
    let (mut run, mut best): (usize, Option<(usize, usize)>) = (0, None);
    for (i, p) in pts.iter().enumerate() {
        run = if p.a.abs() >= PLATEAU_FRAC * peak { run + 1 } else { 0 };
        if run >= PLATEAU_TICKS && best.is_none_or(|(_, len)| run > len) {
            best = Some((i, run));
        }
    }
    let (end, len) = best?;
    let level = pts[end + 1 - len..=end].iter().map(|p| p.a.abs()).sum::<f64>() / len as f64;
    Some((end, level))
}

/// Least squares `u = ks*sgn(x) + kv*x + ka*a`, with its total squared error.
fn solve(pts: &[Pt]) -> Option<(f64, f64, f64, f64)> {
    let mut m = [[0.0f64; 4]; 3];
    for p in pts {
        let row = [p.x.signum(), p.x, p.a];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += row[i] * row[j];
            }
            m[i][3] += row[i] * p.u;
        }
    }
    // Gaussian elimination with partial pivoting.
    for c in 0..3 {
        let piv = (c..3).max_by(|&a, &b| m[a][c].abs().total_cmp(&m[b][c].abs()))?;
        m.swap(c, piv);
        if m[c][c].abs() < 1e-9 {
            return None;
        }
        for r in 0..3 {
            if r != c {
                let (f, pivot) = (m[r][c] / m[c][c], m[c]);
                for (x, p) in m[r].iter_mut().zip(pivot).skip(c) {
                    *x -= f * p;
                }
            }
        }
    }
    let (ks, kv, ka) = (m[0][3] / m[0][0], m[1][3] / m[1][1], m[2][3] / m[2][2]);
    let sse = pts.iter().map(|p| sq(p.u - ks * p.x.signum() - kv * p.x - ka * p.a)).sum();
    Some((ks, kv, ka, sse))
}

fn sq(x: f64) -> f64 {
    x * x
}

/// 1 - SS_res / SS_tot.
fn r2(ys: impl Iterator<Item = (f64, f64)> + Clone) -> f64 {
    let (n, sum) = ys.clone().fold((0.0, 0.0), |(n, s), (y, _)| (n + 1.0, s + y));
    let mean = sum / n;
    let (res, tot) = ys.fold((0.0, 0.0), |(r, t), (y, pred)| (r + sq(y - pred), t + sq(y - mean)));
    if tot > 0.0 { 1.0 - res / tot } else { f64::NAN }
}

fn fit_axis(logs: &[Log], axis: Axis, tau: f64, track_in: f64) -> Option<Ff> {
    let (pts, _) = points(logs, axis, tau, track_in);
    let n_ramp = pts.iter().filter(|p| !p.step).count();
    let n_step = pts.len() - n_ramp;
    if n_ramp < MIN_RAMP_SAMPLES || n_step < MIN_STEP_SAMPLES {
        return None;
    }
    let (ks, kv, ka, _) = solve(&pts)?;
    let ramps = pts.iter().filter(|p| !p.step).map(|p| (p.u, ks * p.x.signum() + kv * p.x + ka * p.a));
    let steps = pts.iter().filter(|p| p.step).map(|p| (p.u - ks * p.x.signum() - kv * p.x, ka * p.a));
    Some(Ff { ks, kv, ka, r2_vel: r2(ramps), r2_acc: r2(steps), n_ramp, n_step })
}

/// The lag that fits the linear tests best, if they can be fitted at all.
fn fit_tau(logs: &[Log]) -> Option<f64> {
    let mut best: Option<(f64, f64)> = None;
    let steps = math::round(TAU_MAX_S / TAU_STEP_S) as usize;
    for k in 0..=steps {
        let tau = k as f64 * TAU_STEP_S;
        let (pts, _) = points(logs, Axis::Linear, tau, 1.0);
        if pts.iter().filter(|p| p.step).count() < MIN_STEP_SAMPLES {
            return None;
        }
        if let Some((.., sse)) = solve(&pts)
            && best.is_none_or(|(_, b)| sse < b)
        {
            best = Some((tau, sse));
        }
    }
    best.map(|(tau, _)| tau)
}

fn spin(logs: &[Log]) -> Option<Spin> {
    let s = logs.iter().find(|l| l.test == Test::Spin)?.samples;
    let ok = |r: &&Sample| r.pos_left_deg.is_finite() && r.pos_right_deg.is_finite() && r.imu_rotation_deg.is_finite();
    let (a, b) = (s.iter().find(ok)?, s.iter().rev().find(ok)?);
    let turned_deg = b.imu_rotation_deg - a.imu_rotation_deg;
    if turned_deg.abs() < 90.0 {
        return None;
    }
    let turned = turned_deg * (PI / 180.0);
    let left = (b.pos_left_deg - a.pos_left_deg) * DRIVE_IN_PER_MOTOR_DEG;
    let right = (b.pos_right_deg - a.pos_right_deg) * DRIVE_IN_PER_MOTOR_DEG;
    let pod = |d: f64, cfg: Option<config::PodConfig>| {
        let cfg = cfg?;
        d.is_finite().then(|| d * config::inches_per_deg(cfg.wheel_diameter_in) / turned)
    };
    Some(Spin {
        turned_deg,
        track_in: (left - right) / turned,
        vertical_offset_in: pod(b.vertical_deg - a.vertical_deg, config::VERTICAL_POD),
        horizontal_offset_in: pod(b.horizontal_deg - a.horizontal_deg, config::HORIZONTAL_POD),
    })
}

/// Fit everything one `CALIB_PRINT` run can give.
pub fn summarize(logs: &[Log], validation: Validation, battery: (Option<f64>, Option<f64>)) -> Summary {
    let tau = fit_tau(logs);
    let lag = tau.unwrap_or(0.0);
    let spin = spin(logs);
    // Angular speed scale: the effective track width measured here, else config's.
    let track_in = spin.map_or(config::DRIVE_TRACK_WIDTH_IN, |s| s.track_in);
    let linear_logs = || logs.iter().filter(|l| l.test.is_straight());
    let max_vel_seen = linear_logs()
        .flat_map(|l| l.samples.iter())
        .flat_map(|r| [r.vel_left_rpm, r.vel_right_rpm])
        .filter(|v| v.is_finite())
        .map(|v| v.abs() * WHEEL_MPS_PER_MOTOR_RPM)
        .reduce(f64::max);
    let (pts, traction) = points(logs, Axis::Linear, 0.0, track_in);
    let max_accel_seen = pts.iter().map(|p| p.a.abs()).reduce(f64::max);
    Summary {
        linear: fit_axis(logs, Axis::Linear, lag, track_in),
        angular: fit_axis(logs, Axis::Angular, lag, track_in),
        tau_s: tau,
        max_vel_seen,
        max_accel_seen,
        traction_limit: traction,
        spin,
        validation,
        battery_start: battery.0,
        battery_end: battery.1,
    }
}

const NOT_MEASURED: &str = "NOT MEASURED — retest";

impl Summary {
    /// `(12 V - kS) / kV`: top wheel speed the linear fit predicts at full voltage.
    pub fn max_vel_model(&self) -> Option<f64> {
        self.linear.map(|f| (12.0 - f.ks) / f.kv)
    }

    /// The summary block, plain text, one `\n`-terminated line at a time.
    pub fn write(&self, w: &mut impl Write) -> fmt::Result {
        let bar = "=================== CALIB_PRINT SUMMARY ===================";
        writeln!(w, "{bar}")?;
        if let (Some(a), Some(b)) = (self.battery_start, self.battery_end) {
            writeln!(w, "battery: {a:.2} V at start, {b:.2} V at end")?;
        }

        writeln!(w, "\n-- geometry (config.rs; CALIB does not measure these) --")?;
        let note = if config::DRIVE_GEOMETRY_MEASURED { "" } else { "   PLACEHOLDER: measure it on the robot" };
        writeln!(w, "wheel_diameter_in  {:.3}{note}", config::DRIVE_WHEEL_DIAMETER_IN)?;
        writeln!(w, "gear_ratio         {:.4}{note}", config::DRIVE_GEAR_RATIO)?;
        if !config::DRIVE_GEOMETRY_MEASURED {
            writeln!(w, "  (linear kV/kA and the effective track width below are in these units: if wheel")?;
            writeln!(w, "   diameter or gear ratio change, re-run the fit)")?;
        }

        writeln!(w, "\n-- track width --")?;
        writeln!(w, "tape        {:.2} in   (config DRIVE_TRACK_WIDTH_TAPE_IN)", config::DRIVE_TRACK_WIDTH_TAPE_IN)?;
        match self.spin {
            Some(s) => {
                writeln!(w, "effective   {:.2} in   (spin, {:.1} deg turned)", s.track_in, s.turned_deg)?;
                let diff = (s.track_in - config::DRIVE_TRACK_WIDTH_TAPE_IN) / config::DRIVE_TRACK_WIDTH_TAPE_IN;
                if diff.abs() > 0.10 {
                    writeln!(
                        w,
                        "WARNING: effective and tape differ by {:.1}% (> 10%). Scrub makes a skid-steer act wider, but",
                        100.0 * diff
                    )?;
                    writeln!(w, "         check the wheel diameter / gear ratio and re-run the spin before trusting it.")?;
                }
                match s.vertical_offset_in {
                    Some(o) => writeln!(w, "vertical pod offset    {o:+.2} in  (+ = left of centre)")?,
                    None => writeln!(w, "vertical pod offset    {NOT_MEASURED}")?,
                }
                match s.horizontal_offset_in {
                    Some(o) => writeln!(w, "horizontal pod offset  {o:+.2} in  (+ = forward of centre)")?,
                    None => writeln!(w, "horizontal pod offset  {NOT_MEASURED}")?,
                }
            }
            None => writeln!(w, "effective   {NOT_MEASURED}")?,
        }

        for (name, fit, v, a) in [
            ("linear", self.linear, "V/(m/s)", "V/(m/s^2)"),
            ("angular", self.angular, "V/(rad/s)", "V/(rad/s^2)"),
        ] {
            writeln!(w, "\n-- {name} feedforward (fitted from this run) --")?;
            match fit {
                Some(f) => {
                    writeln!(w, "kS {:.3} V   kV {:.3} {v}   kA {:.3} {a}", f.ks, f.kv, f.ka)?;
                    writeln!(w, "R^2 velocity {:.3} (ramps, n={})   R^2 acceleration {:.3} (steps, n={})", f.r2_vel, f.n_ramp, f.r2_acc, f.n_step)?;
                    if f.r2_vel.is_nan() || f.r2_vel < MIN_R2_VEL {
                        writeln!(w, "WARNING: {name} velocity R^2 {:.3} < {MIN_R2_VEL}: kS/kV unreliable, retest", f.r2_vel)?;
                    }
                    if f.r2_acc.is_nan() || f.r2_acc < MIN_R2_ACC {
                        writeln!(w, "WARNING: {name} acceleration R^2 {:.3} < {MIN_R2_ACC}: kA unreliable, retest", f.r2_acc)?;
                    }
                    if f.ks < 0.0 || f.kv <= 0.0 || f.ka <= 0.0 {
                        writeln!(w, "WARNING: {name} fit has a negative/zero term: data is bad, retest")?;
                    }
                }
                None => writeln!(w, "kS/kV/kA  {NOT_MEASURED} (too little moving data in the ramps/steps)")?,
            }
        }

        writeln!(w, "\n-- motor --")?;
        match self.tau_s {
            Some(t) => {
                writeln!(w, "tau {t:.3} s   (motor response lag, best fit in 0..{TAU_MAX_S} s)")?;
                if t >= TAU_MAX_S {
                    writeln!(w, "WARNING: tau hit the search limit: real lag may be longer, retest")?;
                }
            }
            None => writeln!(w, "tau {NOT_MEASURED}")?,
        }
        match self.max_vel_model() {
            Some(m) => writeln!(w, "max velocity {m:.3} m/s  ((12 V - kS)/kV from the linear fit)")?,
            None => writeln!(w, "max velocity {NOT_MEASURED}")?,
        }
        if let Some(v) = self.max_vel_seen {
            writeln!(w, "  fastest wheel speed seen in this run: {v:.3} m/s")?;
        }
        match (self.traction_limit, self.max_accel_seen) {
            (Some(a), _) => {
                writeln!(w, "max acceleration {a:.2} m/s^2  (TRACTION LIMIT: the 7 V step sat flat here, wheels slipping)")?;
                writeln!(w, "  that stretch was left out of the kA/tau fit, so kA/tau come from the rest of the step")?;
            }
            (None, Some(a)) => writeln!(
                w,
                "max acceleration {a:.2} m/s^2  (peak seen in the steps, not traction-limited: a lower bound on the limit)"
            )?,
            (None, None) => writeln!(w, "max acceleration {NOT_MEASURED}")?,
        }

        writeln!(w, "\n-- validation (compare with a tape measure) --")?;
        match self.validation.straight {
            Some((x, y, h)) => writeln!(w, "straight 48 in: odometry says ({x:.2}, {y:.2}) in, {h:.1} deg. Tape the real distance.")?,
            None => writeln!(w, "straight 48 in: {NOT_MEASURED}")?,
        }
        match self.validation.turn_deg {
            Some(t) => writeln!(w, "turn 90 deg: IMU turned {t:.1} deg. Check against the floor/tile lines.")?,
            None => writeln!(w, "turn 90 deg: {NOT_MEASURED}")?,
        }

        writeln!(w, "\n-- paste into sim/sim_params.json (\"value\"; set \"status\": \"MEASURED\") --")?;
        let val = |w: &mut dyn Write, key: &str, v: Option<f64>| match v {
            Some(v) => writeln!(w, "{key:<26} {v:.4}"),
            None => writeln!(w, "{key:<26} {NOT_MEASURED}"),
        };
        val(w, "drivetrain.track_width_in", self.spin.map(|s| s.track_in))?;
        for (axis, f) in [("linear", self.linear), ("angular", self.angular)] {
            val(w, &alloc::format!("{axis}.kS"), f.map(|f| f.ks))?;
            val(w, &alloc::format!("{axis}.kV"), f.map(|f| f.kv))?;
            val(w, &alloc::format!("{axis}.kA"), f.map(|f| f.ka))?;
        }
        val(w, "motor.tau_s", self.tau_s)?;
        val(w, "motor.max_vel_mps", self.max_vel_model())?;
        val(w, "motor.max_accel_mps2", self.traction_limit.or(self.max_accel_seen))?;
        val(w, "pods.vertical_offset_in", self.spin.and_then(|s| s.vertical_offset_in))?;
        val(w, "pods.horizontal_offset_in", self.spin.and_then(|s| s.horizontal_offset_in))?;

        writeln!(w, "\n-- paste into core/src/config.rs --")?;
        let cst = |w: &mut dyn Write, name: &str, v: Option<f64>| match v {
            Some(v) => writeln!(w, "pub const {name}: f64 = {v:.4};"),
            None => writeln!(w, "// {name}: {NOT_MEASURED}"),
        };
        cst(w, "DRIVE_TRACK_WIDTH_IN", self.spin.map(|s| s.track_in))?;
        cst(w, "WHEEL_KS", self.linear.map(|f| f.ks))?;
        cst(w, "WHEEL_KV", self.linear.map(|f| f.kv))?;
        cst(w, "WHEEL_KA", self.linear.map(|f| f.ka))?;
        cst(w, "TURN_KS", self.angular.map(|f| f.ks))?;
        cst(w, "TURN_KV", self.angular.map(|f| f.kv))?;
        cst(w, "TURN_KA", self.angular.map(|f| f.ka))?;
        cst(w, "DRIVE_LAG_S", self.tau_s)?;
        writeln!(w, "{}", "=".repeat(bar.len()))
    }
}
