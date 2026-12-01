//! Ramsete motion: profiled trajectories (phase 1), Ramsete + wheel velocity loop (phase 2),
//! and the optional PID final corrector (phase 3). Step lists and chaining (phase 4) are in
//! `auton`.
//!
//! Per move: generate the whole trajectory once (a few hundred microseconds, outside the
//! loop), then each 10 ms tick reads one precomputed sample, runs Ramsete and the wheel loop,
//! and writes the drive (write-on-change). No allocation, no `sqrt`, one `sin_cos`.

mod controller;
mod corrector;
mod profile;
mod trajectory;

use std::time::Instant;

use crate::config::{self, HALF_TRACK_M, LOOP_PERIOD, PATH_A_MAX, PATH_JERK_TIME_S, PATH_V_MAX};
use crate::display::show_track_error;
use crate::drive::Drivetrain;
use vexide::controller::ControllerId;
use crate::localization::{Localizer, Pose};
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
}

impl Follower {
    pub fn new() -> Self {
        Self { traj: Trajectory::new() }
    }

    /// Run one move from the current pose: trajectory, then the corrector if requested.
    /// Starts at path speed `v0` and ends at `v_end`. With `v_end > 0` (chained) the drive is
    /// left running so the next move picks up without stopping.
    pub async fn run_move(
        &mut self,
        drive: &mut Drivetrain,
        loc: &Localizer,
        mv: &Move,
        controller: ControllerId,
        v0: f64,
        v_end: f64,
    ) -> MoveReport {
        let started = Instant::now();
        let target = mv.target();
        match self.traj.path(loc.pose(), target, mv.reverse, v0, v_end, &mv.limits()) {
            Ok(()) => {
                println!(
                    "move to ({:.1}, {:.1}, {:.0} deg): {} samples, {:.2} s",
                    mv.x,
                    mv.y,
                    mv.heading_deg,
                    self.traj.samples().len(),
                    self.traj.duration_s()
                );
                self.follow(drive, loc, controller, !mv.open_loop).await;
            }
            Err(GenError::TooShort) => {} // already at the target point
            Err(GenError::TooLong) => {
                println!(
                    "move to ({:.1}, {:.1}) skipped: longer than {} ticks",
                    mv.x,
                    mv.y,
                    config::TRAJECTORY_MAX_SAMPLES
                );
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
            println!(
                "  ramsete end: ({:.2}, {:.2}, {:.1} deg), off by {:.2} in",
                p.x,
                p.y,
                p.theta.to_degrees(),
                (target.x - p.x).hypot(target.y - p.y)
            );
            let t = Instant::now();
            corrector_outcome = Some(corrector::run(drive, loc, target).await);
            corrector_s = t.elapsed().as_secs_f64();
        }
        if v_end == 0.0 {
            drive.stop();
            let pose = loc.pose();
            let (dx, dy) = (target.x - pose.x, target.y - pose.y);
            println!(
                "  done in {:.2} s at ({:.2}, {:.2}, {:.1} deg): off by {:.2} in, {:.1} deg",
                started.elapsed().as_secs_f64(),
                pose.x,
                pose.y,
                pose.theta.to_degrees(),
                (dx * dx + dy * dy).sqrt(),
                crate::angle::wrap_to_pi(target.theta - pose.theta).to_degrees()
            );
        }
        MoveReport { ramsete_end, corrector: corrector_outcome, corrector_s, end: loc.pose() }
    }

    /// Track the current trajectory, one sample per 10 ms tick. `closed_loop = false` sends
    /// only the reference v/omega (feedforward plus the wheel loop) for phase 1 testing.
    async fn follow(
        &mut self,
        drive: &mut Drivetrain,
        loc: &Localizer,
        controller: ControllerId,
        closed_loop: bool,
    ) {
        let mut ticker = Ticker::new(LOOP_PERIOD);
        for r in self.traj.samples() {
            let pose = loc.pose();
            let (v, omega) =
                if closed_loop { controller::ramsete(r, pose) } else { (r.v, r.omega) };

            // Live tracking error on controller line 1 (best effort; skipped if the screen is busy).
            let (dx, dy) = (r.x - pose.x * config::IN_TO_M, r.y - pose.y * config::IN_TO_M);
            let pos_in = (dx * dx + dy * dy).sqrt() / config::IN_TO_M;
            let head = crate::angle::wrap_to_pi(r.theta - pose.theta).to_degrees();
            show_track_error(controller, pos_in, head);

            // Clockwise omega: turning right means the left wheel goes faster.
            let left_target = v + omega * HALF_TRACK_M;
            let right_target = v - omega * HALF_TRACK_M;
            let (left_measured, right_measured) = drive.wheel_speeds_mps();
            let (left, right) = controller::limit_volts(
                controller::wheel_volts(left_target, r.a_left, left_measured),
                controller::wheel_volts(right_target, r.a_right, right_measured),
            );
            drive.move_raw(left, right);
            ticker.tick().await;
        }
    }
}
