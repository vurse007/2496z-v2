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
//! motors take to respond to a new command), the controller's `config::DRIVE_LAG_S`.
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
//! - **tau is not fitted.** From voltage and speed alone a lag and the drive's own time constant
//!   `kA/kV` can't be told apart: with one of them small the response is one pole either way,
//!   and `kA + tau*kV` (the effective inertia) is all a run measures. Fitting tau too picked an
//!   arbitrary split on the robot (three Dec 4 runs: tau 0.135-0.150 with kA 0.07-0.08, the same
//!   ~1.0 V/(m/s^2) effective as the sim's matched tau 0.01 / kA 0.92-0.96). So tau is
//!   `config::DRIVE_LAG_S` (assumed) and kA is fitted given it: the printed kA goes into
//!   config.rs with that lag unchanged, and the effective inertia is printed too. See
//!   SIM_AUDIT.md section 20.
//! - **Effective track width** from the spin: `(left travel - right travel) / turn`, with
//!   motor travel. Tracking-wheel offsets from the spin too: `pod travel / turn` (the
//!   `offset_in` convention in `config.rs`).
//!
//! Nothing here is guessed: a value that can't be fitted from the run comes back `None`.

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;
use core::f64::consts::PI;
use core::fmt::{self, Write};

use super::calib::Test;
use crate::config::{self, DRIVE_IN_PER_MOTOR_DEG};
use crate::math;

/// Central-difference half-width (samples) for velocity -> acceleration.
pub const DERIV_TICKS: usize = 3;
/// Longest sample interval a derivative window may span, s (2.5 loop periods: loop jitter
/// and a single dropped row pass): a refit of a dump with dropped rows skips the windows
/// across the gaps instead of smearing them.
const MAX_SAMPLE_GAP_S: f64 = 2.5 * config::LOOP_DT;
/// Moving thresholds: slower samples are left out (static friction makes them meaningless).
const MOVING_MPS: f64 = 0.02;
const MOVING_RADPS: f64 = 0.05;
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
    /// Run facing back up the lane (`PrintStep::Run { back: true }`).
    pub back: bool,
    pub samples: &'a [Sample],
}

/// Forward vs reverse, from the straight tests run facing both ways down the lane. Volts are
/// what each side of the comparison needs on top of the shared fit, per side of the drive.
#[derive(Clone, Copy, Debug)]
pub struct Direction {
    /// Extra volts the robot needs driving forward rather than in reverse, whichever way down
    /// the lane (the robot itself: friction, a dragging side, wiring).
    pub robot_fwd_v: f64,
    /// Extra volts driving down the lane rather than back up it, whichever way the robot faces
    /// (the floor: a slope, carpet nap).
    pub down_lane_v: f64,
    /// `down_lane_v` as a slope, degrees (+ = the far end is higher), from the fitted kA.
    pub slope_deg: Option<f64>,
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
    /// Robot vs floor, if the straight tests ran facing both ways.
    pub direction: Option<Direction>,
    /// Vertical tracking wheel travel / drive-encoder travel over the straight tests (1 if the
    /// configured wheel sizes and gear ratio agree and nothing slips).
    pub pod_over_motor: Option<f64>,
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
                || s[lo - 1..=hi + 1].windows(2).any(|w| w[1].t - w[0].t > MAX_SAMPLE_GAP_S)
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

/// Mean extra volts (in the direction of motion) each straight log needs beyond `fit`.
fn extra_volts(log: &Log, fit: &Ff, tau: f64) -> Option<f64> {
    let (pts, _) = points(core::slice::from_ref(log), Axis::Linear, tau, 1.0);
    if pts.is_empty() {
        return None;
    }
    let sum: f64 = pts.iter().map(|p| (p.u - (fit.ks * p.x.signum() + fit.kv * p.x + fit.ka * p.a)) * p.x.signum()).sum();
    Some(sum / pts.len() as f64)
}

/// Robot vs floor (see `Direction`). Needs forward and reverse straight tests facing both ways.
fn direction(logs: &[Log], fit: Option<Ff>, tau: f64) -> Option<Direction> {
    let fit = fit?;
    // Mean extra volts of the straight logs that drove (robot forward, facing back).
    let group = |fwd: bool, back: bool| {
        let v: Vec<f64> = logs
            .iter()
            .filter(|l| l.test.is_straight() && l.test.is_forward() == fwd && l.back == back)
            .filter_map(|l| extra_volts(l, &fit, tau))
            .collect();
        (!v.is_empty()).then(|| v.iter().sum::<f64>() / v.len() as f64)
    };
    let (fwd_a, rev_a, fwd_b, rev_b) = (group(true, false)?, group(false, false)?, group(true, true)?, group(false, true)?);
    // Facing down (a): forward goes down the lane. Facing back (b): reverse goes down the lane.
    let robot_fwd_v = 0.5 * ((fwd_a + fwd_b) - (rev_a + rev_b));
    let down_lane_v = 0.5 * ((fwd_a + rev_b) - (rev_a + fwd_b));
    // Gravity along a slope needs kA * g * sin(angle) volts one way and gives it back the other,
    // so down vs back differs by twice that.
    let slope_deg = (fit.ka > 0.0).then(|| {
        let s = (0.5 * down_lane_v / (fit.ka * 9.81)).clamp(-1.0, 1.0);
        math::atan2(s, math::sqrt(1.0 - s * s)) * (180.0 / PI)
    });
    Some(Direction { robot_fwd_v, down_lane_v, slope_deg })
}

/// Vertical tracking wheel travel over drive-encoder travel, all straight tests.
fn pod_over_motor(logs: &[Log]) -> Option<f64> {
    let pod = config::VERTICAL_POD?;
    let (mut p, mut m) = (0.0, 0.0);
    for l in logs.iter().filter(|l| l.test.is_straight()) {
        let ok = |r: &&Sample| r.vertical_deg.is_finite() && r.pos_left_deg.is_finite() && r.pos_right_deg.is_finite();
        let (Some(a), Some(b)) = (l.samples.iter().find(ok), l.samples.iter().rev().find(ok)) else { continue };
        p += ((b.vertical_deg - a.vertical_deg) * config::inches_per_deg(pod.wheel_diameter_in)).abs();
        m += (0.5 * ((b.pos_left_deg - a.pos_left_deg) + (b.pos_right_deg - a.pos_right_deg)) * DRIVE_IN_PER_MOTOR_DEG).abs();
    }
    (m > 1.0).then(|| p / m)
}

/// Fit everything one `CALIB_PRINT` run can give.
pub fn summarize(logs: &[Log], validation: Validation, battery: (Option<f64>, Option<f64>)) -> Summary {
    let lag = config::DRIVE_LAG_S; // assumed, see the module docs
    let spin = spin(logs);
    // Angular speed scale: the effective track width measured here, else config's.
    let track_in = spin.map_or(config::DRIVE_TRACK_WIDTH_IN, |s| s.track_in);
    let (pts, traction) = points(logs, Axis::Linear, 0.0, track_in);
    // From encoder positions (window averages), not the motors' velocity readings: one of
    // those read 7.05 m/s on Dec 4, more than four times what the drive can do.
    let max_vel_seen = pts.iter().map(|p| p.x.abs()).reduce(f64::max);
    let max_accel_seen = pts.iter().map(|p| p.a.abs()).reduce(f64::max);
    let linear = fit_axis(logs, Axis::Linear, lag, track_in);
    Summary {
        linear,
        angular: fit_axis(logs, Axis::Angular, lag, track_in),
        direction: direction(logs, linear, lag),
        pod_over_motor: pod_over_motor(logs),
        tau_s: Some(lag),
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

        writeln!(w, "\n-- forward vs reverse (straight tests facing both ways) --")?;
        match self.direction {
            Some(d) => {
                writeln!(w, "robot: forward needs {:+.2} V vs reverse   (the robot itself)", d.robot_fwd_v)?;
                match d.slope_deg {
                    Some(a) => writeln!(w, "floor: down the lane needs {:+.2} V vs back   (slope ~{a:+.2} deg, + = far end higher)", d.down_lane_v)?,
                    None => writeln!(w, "floor: down the lane needs {:+.2} V vs back", d.down_lane_v)?,
                }
            }
            None => writeln!(w, "{NOT_MEASURED} (needs the straight tests facing both ways)")?,
        }
        match self.pod_over_motor {
            Some(r) => {
                writeln!(w, "tracking wheel / drive encoders: {r:.3} over the straight tests")?;
                if (r - 1.0).abs() > 0.02 {
                    writeln!(w, "  (not 1: a wheel diameter or the gear ratio in config.rs is off, or the drive wheels slip;")?;
                    writeln!(w, "   tape the validation straight to tell which one is right)")?;
                }
            }
            None => writeln!(w, "tracking wheel / drive encoders: {NOT_MEASURED}")?,
        }

        writeln!(w, "\n-- motor --")?;
        let lag = self.tau_s.unwrap_or(0.0);
        writeln!(w, "tau {lag:.3} s   (config DRIVE_LAG_S, assumed: a lag can't be told from inertia, kA is fitted given it)")?;
        for (name, f, unit) in [("linear", self.linear, "V/(m/s^2)"), ("angular", self.angular, "V/(rad/s^2)")] {
            if let Some(f) = f {
                let eff = f.ka + lag * f.kv;
                writeln!(w, "{name} effective inertia kA + tau*kV = {eff:.3} {unit}   (time constant {:.3} s)", eff / f.kv)?;
            }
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
                writeln!(w, "  that stretch was left out of the kA fit, so kA comes from the rest of the step")?;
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

/// "Moving" threshold for `quick_summary`'s breakaway-voltage estimate, motor rpm.
const QUICK_MOVING_RPM: f64 = 5.0;

/// Two short lines of rough numbers for one test (the controller screen and the terminal end
/// line): breakaway volts and top speed for ramps; last rpm, t63 and steady rpm for steps;
/// degrees turned and motor degrees for the spin. A quick look only, not the fit.
pub fn quick_summary(test: Test, samples: &[Sample]) -> (String, String) {
    let both = |r: &Sample| {
        let v = 0.5 * (r.vel_left_rpm.abs() + r.vel_right_rpm.abs());
        v.is_finite().then_some(v)
    };
    let known = |v: f64| v.is_finite().then_some(v);
    // Drive phase only: samples with a nonzero command.
    let drive: Vec<&Sample> = samples.iter().filter(|r| r.volts_left != 0.0 || r.volts_right != 0.0).collect();
    match test {
        Test::RampFwd | Test::RampRev | Test::AngRamp => {
            let breakaway = drive.iter().find(|r| both(r).is_some_and(|v| v > QUICK_MOVING_RPM));
            let top = drive.last();
            (
                breakaway.map_or("kS ? (no motion)".into(), |r| format!("kS~{:.2}V", r.volts_left.abs())),
                top.and_then(|r| both(r).map(|v| format!("{v:.0}rpm @{:.1}V", r.volts_left.abs())))
                    .unwrap_or_else(|| "rpm ?".into()),
            )
        }
        Test::StepFwd | Test::StepRev | Test::AngStep => {
            // Steady speed: average of the last 0.5 s of the drive phase; t63: time to 63% of it.
            let tail: Vec<f64> = drive.iter().rev().take(50).filter_map(|r| both(r)).collect();
            if tail.is_empty() {
                return ("rpm ?".into(), "t63 ?".into());
            }
            let steady = tail.iter().sum::<f64>() / tail.len() as f64;
            let t63 = drive.iter().find(|r| both(r).is_some_and(|v| v >= 0.63 * steady)).map(|r| r.t);
            let (l, r) = drive.last().map_or((f64::NAN, f64::NAN), |r| (r.vel_left_rpm, r.vel_right_rpm));
            (
                format!("L{:.0} R{:.0} rpm", l.abs(), r.abs()),
                t63.map_or("t63 ?".into(), |t| format!("t63 {t:.2}s ss{steady:.0}")),
            )
        }
        Test::Spin => {
            let (first, last) = (drive.first(), drive.last());
            let turned = match (first.and_then(|r| known(r.imu_rotation_deg)), last.and_then(|r| known(r.imu_rotation_deg))) {
                (Some(a), Some(b)) => format!("turned {:.1}deg", b - a),
                _ => "turned ?".into(),
            };
            let motor = match (first, last) {
                (Some(a), Some(b)) => {
                    let (l, r) = (b.pos_left_deg - a.pos_left_deg, b.pos_right_deg - a.pos_right_deg);
                    if l.is_finite() && r.is_finite() { format!("motor L{l:.0} R{r:.0}") } else { "motor deg ?".into() }
                }
                _ => "motor deg ?".into(),
            };
            (turned, motor)
        }
    }
}

/// `CALIB_PRINT`'s raw dump (after the summary): `RAW BEGIN ...`, then per log a header
/// `RAW <label> <rows>` (`label` = the test name, `_BACK` facing back up the lane) and `rows`
/// lines of `raw_row`, then `RAW END`. Every `RAW_EVERY`th sample (all of them: the fit
/// differentiates positions twice, and decimating biases kA). `sim::refit` reads it back.
///
/// The terminal link can drop bytes (seen Dec 4 over a slow link: ~85% of rows lost, lines
/// spliced together), so every row carries its log's index and a checksum and stands alone:
/// the reader keeps the rows that check out and the fit skips windows across the gaps.
pub const RAW_EVERY: usize = 1;
pub const RAW_COLUMNS: &str = "log:t,vl,vr,pos_l,pos_r,imu,vert,horiz*xor";

/// `RAW` header label for a log.
pub fn raw_label(test: Test, back: bool) -> String {
    if back { format!("{}_BACK", test.name()) } else { String::from(test.name()) }
}

/// One raw line: `log:t,volts_left,volts_right,pos_left_deg,pos_right_deg,imu_deg,vertical_deg,
/// horizontal_deg*XX` (`log` = index of the log in run order, motor degrees, pod raw degrees,
/// `NaN` if missing; `XX` = hex XOR of the bytes before `*`).
pub fn raw_row(log: usize, r: &Sample) -> String {
    let body = format!(
        "{log}:{:.3},{:.2},{:.2},{:.3},{:.3},{:.3},{:.3},{:.3}",
        r.t, r.volts_left, r.volts_right, r.pos_left_deg, r.pos_right_deg, r.imu_rotation_deg, r.vertical_deg, r.horizontal_deg
    );
    let sum = xor(&body);
    format!("{body}*{sum:02X}")
}

fn xor(s: &str) -> u8 {
    s.bytes().fold(0, |a, b| a ^ b)
}

/// `raw_row` read back: `(log, sample)`, or `None` if the line is damaged (checksum, column
/// count, numbers). Velocities are not in the dump (`NaN`); the fit uses positions.
pub fn parse_raw_row(line: &str) -> Option<(usize, Sample)> {
    let (body, sum) = line.trim().split_once('*')?;
    if sum.len() != 2 || u8::from_str_radix(sum, 16).ok()? != xor(body) {
        return None;
    }
    let (log, cols) = body.split_once(':')?;
    let mut v = [0.0; 8];
    let mut it = cols.split(',');
    for x in v.iter_mut() {
        *x = it.next()?.parse().ok()?;
    }
    if it.next().is_some() {
        return None;
    }
    let [t, vl, vr, pl, pr, imu, vert, horiz] = v;
    let sample = Sample {
        t,
        volts_left: vl,
        volts_right: vr,
        vel_left_rpm: f64::NAN,
        vel_right_rpm: f64::NAN,
        pos_left_deg: pl,
        pos_right_deg: pr,
        imu_rotation_deg: imu,
        vertical_deg: vert,
        horizontal_deg: horiz,
    };
    Some((log.parse().ok()?, sample))
}
