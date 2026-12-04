//! Ramsete motion: profiled trajectories (phase 1), Ramsete + wheel velocity loop (phase 2),
//! and the optional PID final corrector (phase 3). Step lists and chaining (phase 4) are in
//! `auton`.
//!
//! Per move: generate the whole trajectory once (a few hundred microseconds, outside the
//! loop), then each 10 ms tick reads one precomputed sample, runs Ramsete and the wheel loop,
//! and writes the drive (write-on-change). No allocation, no `sqrt`, one `sin_cos`.

pub mod controller;
pub mod corrector;
pub mod profile;
pub mod trajectory;

use crate::config::{self, LOOP_PERIOD, PATH_A_MAX, PATH_JERK_TIME_S, PATH_V_MAX};
use crate::display::show_track_error;
use crate::drive::Drivetrain;
use crate::hal::{Clock, Console, Hal};
use crate::localization::{Localizer, Pose};
use crate::math;
use crate::probe::{FollowTick, Probe};
use crate::ticker::Ticker;
use profile::Limits;
use trajectory::{GenError, Trajectory};

/// What happened during one move, for showing on the controller.
pub struct MoveReport {
    /// Pose when the Ramsete trajectory finished (before any corrector).
    pub ramsete_end: Pose,
    /// How the corrector finished, if it ran.
    pub corrector: Option<corrector::Outcome>,
    pub corrector_s: f64,
    /// Pose at the end of the move.
    pub end: Pose,
}

/// One move to a field pose. Build with `Move::to(..)` plus the modifiers below; everything is
/// `const`, so whole autons can be `const` step lists.
#[derive(Clone, Copy)]
pub struct Move {
    /// Target, inches and degrees, same frame as the controller's pose readout
    /// (heading 0 = +Y, clockwise positive).
    pub x: f64,
    pub y: f64,
    pub heading_deg: f64,
    /// Drive backwards.
    pub reverse: bool,
    /// Fraction of `PATH_V_MAX`, 0..1.
    pub speed: f64,
    /// Run the final corrector after the trajectory (always ends stopped).
    pub correct_final: bool,
    /// Always come to a stop at the end, even if the next step is a move.
    pub stop: bool,
    /// Feedforward only, no Ramsete correction. For testing the profile and wheel loop.
    pub open_loop: bool,
}

impl Move {
    /// Fast transit move: full speed, corrector off, chains into a following move.
    pub const fn to(x: f64, y: f64, heading_deg: f64) -> Self {
        Self {
            x,
            y,
            heading_deg,
            reverse: false,
            speed: 1.0,
            correct_final: false,
            stop: false,
            open_loop: false,
        }
    }

    pub const fn reverse(mut self) -> Self {
        self.reverse = true;
        self
    }

    pub const fn speed(mut self, fraction: f64) -> Self {
        self.speed = fraction;
        self
    }

    /// For scoring / precise moves: stop, then a slow PID move-to-point + turn until within
    /// 1 in and 3 deg (skipped if the Ramsete move already ended inside that).
    pub const fn precise(mut self) -> Self {
        self.correct_final = true;
        self
    }

    pub const fn stop(mut self) -> Self {
        self.stop = true;
        self
    }

    pub const fn open_loop(mut self) -> Self {
        self.open_loop = true;
        self
    }

    pub fn target(&self) -> Pose {
        Pose { x: self.x, y: self.y, theta: self.heading_deg.to_radians() }
    }

    pub fn limits(&self) -> Limits {
        Limits {
            v_max: PATH_V_MAX * self.speed.clamp(0.05, 1.0),
            a_max: PATH_A_MAX,
            jerk_time: PATH_JERK_TIME_S,
        }
    }
}

/// Owns the trajectory buffer (allocated once at boot) and runs moves.
pub struct Follower {
    traj: Trajectory,
    /// Feedback/feedforward numbers; `Gains::CONFIG` unless a test changes them.
    pub gains: controller::Gains,
}

impl Follower {
    pub fn new() -> Self {
        Self { traj: Trajectory::new(), gains: controller::Gains::CONFIG }
    }

    /// Run one move from the current pose: trajectory, then the corrector if requested.
    /// Starts at path speed `v0` and ends at `v_end`. With `v_end > 0` (chained) the drive is
    /// left running so the next move picks up without stopping.
    pub async fn run_move<H: Hal>(
        &mut self,
        drive: &mut Drivetrain<H>,
        loc: &Localizer<H>,
        mv: &Move,
        console: &H::Console,
        v0: f64,
        v_end: f64,
    ) -> MoveReport {
        let clock = drive.clock().clone();
        let started = clock.now();
        let target = mv.target();
        match self.traj.path(loc.pose(), target, mv.reverse, v0, v_end, &mv.limits(), &self.gains) {
            Ok(()) => {
                console.log(format_args!(
                    "move to ({:.1}, {:.1}, {:.0} deg): {} samples, {:.2} s",
                    mv.x,
                    mv.y,
                    mv.heading_deg,
                    self.traj.samples().len(),
                    self.traj.duration_s()
                ));
                self.follow(drive, loc, console, !mv.open_loop).await;
            }
            Err(GenError::TooShort) => {} // already at the target point
            Err(GenError::TooLong) => {
                console.log(format_args!(
                    "move to ({:.1}, {:.1}) skipped: longer than {} ticks",
                    mv.x,
                    mv.y,
                    config::TRAJECTORY_MAX_SAMPLES
                ));
                drive.stop();
                let p = loc.pose();
                return MoveReport { ramsete_end: p, corrector: None, corrector_s: 0.0, end: p };
            }
        }
        let ramsete_end = loc.pose();
        let mut corrector_outcome = None;
        let mut corrector_s = 0.0;

        if mv.correct_final {
            let p = loc.pose();
            console.log(format_args!(
                "  ramsete end: ({:.2}, {:.2}, {:.1} deg), off by {:.2} in",
                p.x,
                p.y,
                p.theta.to_degrees(),
                math::hypot(target.x - p.x, target.y - p.y)
            ));
            let t = clock.now();
            corrector_outcome = Some(corrector::run(drive, loc, console, target).await);
            corrector_s = (clock.now() - t).as_secs_f64();
        }
        if v_end == 0.0 {
            drive.stop();
            let pose = loc.pose();
            let (dx, dy) = (target.x - pose.x, target.y - pose.y);
            console.log(format_args!(
                "  done in {:.2} s at ({:.2}, {:.2}, {:.1} deg): off by {:.2} in, {:.1} deg",
                (clock.now() - started).as_secs_f64(),
                pose.x,
                pose.y,
                pose.theta.to_degrees(),
                math::sqrt(dx * dx + dy * dy),
                crate::angle::wrap_to_pi(target.theta - pose.theta).to_degrees()
            ));
        }
        MoveReport { ramsete_end, corrector: corrector_outcome, corrector_s, end: loc.pose() }
    }

    /// Track the current trajectory, normally one sample per 10 ms tick. Closed loop, the
    /// reference is paced to the robot (`FOLLOW_LAG_*`): it slows or waits while the robot is
    /// behind it along the path. `closed_loop = false` sends only the reference v/omega
    /// (feedforward plus the wheel loop) on the plain clock, for phase 1 testing.
    async fn follow<H: Hal>(
        &mut self,
        drive: &mut Drivetrain<H>,
        loc: &Localizer<H>,
        console: &H::Console,
        closed_loop: bool,
    ) {
        const LAG_START_M: f64 = config::FOLLOW_LAG_START_IN * config::IN_TO_M;
        const INV_LAG_SPAN_M: f64 =
            1.0 / ((config::FOLLOW_LAG_STOP_IN - config::FOLLOW_LAG_START_IN) * config::IN_TO_M);
        let mut ticker = Ticker::new(drive.clock(), LOOP_PERIOD);
        let last = self.traj.samples().len().saturating_sub(1) as f64;
        // Fractional sample index, and how many ticks of holding are left.
        let mut pos = 0.0;
        let mut hold_left = last * config::FOLLOW_MAX_HOLD;
        let lead_ticks = self.gains.lag_s * config::INV_LOOP_DT;
        loop {
            let r = &self.traj.at(pos);
            let pose = loc.pose();
            let (v, omega) =
                if closed_loop { controller::ramsete(&self.gains, r, pose) } else { (r.v, r.omega) };

            // Live tracking error on controller line 1 (best effort; skipped if the screen is busy).
            let (dx, dy) = (r.x - pose.x * config::IN_TO_M, r.y - pose.y * config::IN_TO_M);
            let pos_in = math::sqrt(dx * dx + dy * dy) / config::IN_TO_M;
            let head = crate::angle::wrap_to_pi(r.theta - pose.theta).to_degrees();
            show_track_error(console, pos_in, head);

            // Feedforward from the reference `lag_s` ahead, plus this tick's Ramsete correction.
            let lead = self.traj.at(pos + lead_ticks);
            let ff = controller::Ff {
                v: lead.v + (v - r.v),
                omega: lead.omega + (omega - r.omega),
                a: lead.a,
                alpha: lead.alpha,
            };
            let (left, right, left_target, right_target) =
                controller::drive_volts(&self.gains, (v, omega), ff, drive.wheel_speeds_mps());
            let (left, right) = controller::limit_volts(left, right);
            drive.move_raw(left, right);
            console.probe(&Probe::Follow(FollowTick {
                ref_x_m: r.x,
                ref_y_m: r.y,
                ref_theta: r.theta,
                v_cmd: v,
                omega_cmd: omega,
                left_target,
                right_target,
                left_volts: left.clamp(-12.0, 12.0),
                right_volts: right.clamp(-12.0, 12.0),
                track_err_in: pos_in,
                track_err_deg: head,
            }));

            // How far the reference is ahead of the robot along the direction of travel. At the
            // end the travel direction is the last sample's heading (its v is 0).
            let (sin_t, cos_t) = math::sin_cos(r.theta);
            let backwards = r.v < 0.0 || (r.v == 0.0 && self.traj.at(pos - 1.0).v < 0.0);
            let ahead = (dx * sin_t + dy * cos_t) * if backwards { -1.0 } else { 1.0 };
            let rate = if closed_loop && hold_left > 0.0 {
                (1.0 - (ahead - LAG_START_M) * INV_LAG_SPAN_M).clamp(0.0, 1.0)
            } else {
                1.0
            };
            if pos >= last {
                // Hold the final pose while the robot is still short of it (Ramsete's k_min
                // closes the gap), within the same hold budget.
                if !closed_loop || ahead <= LAG_START_M || hold_left <= 0.0 {
                    break;
                }
                hold_left -= 1.0;
            } else {
                hold_left -= 1.0 - rate;
                pos = (pos + rate).min(last);
            }
            ticker.tick().await;
        }
    }
}
