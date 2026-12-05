//! Phase 3: final corrector for `.precise()` moves. One continuous move-to-pose after the
//! Ramsete move, built from the PID tuning v1 already had:
//!
//! - **Approach** (farther than `CORRECT_POS_TOL_IN`): boomerang. Aim at a "carrot" point
//!   `CORRECT_LEAD x distance` behind the target along the target heading, so the robot curves
//!   in already facing the final heading. `DRIVE_PID` drives the distance left along the
//!   robot's facing (it backs up on its own if it overshoots), scaled by `cos(aim error)`, while
//!   `TURN_PID` steers toward the carrot. If the aim is off by more than
//!   `CORRECT_PIVOT_ABOVE_DEG`, it stops driving and pivots until within
//!   `CORRECT_PIVOT_UNTIL_DEG`.
//! - **Final heading** (within the position tolerance): `TURN_PID` turns in place to the target
//!   heading. If the robot drifts out past 1.5x the tolerance it goes back to approaching.
//!
//! Drives nose-first or tail-first, whichever end faces the carrot at the start.
//!
//! Done once within the position tolerance and half the heading tolerance for `TURN_PID`'s
//! settle time, with the wheels below `SETTLED_MPS`: the drive coasts after `stop()`
//! (`DRIVE_BRAKE` is `Coast`, ~0.85 m/s^2 of friction), so settling while still rolling ends the
//! move up to an inch further on (seen in the sim on the measured drive, SIM_AUDIT.md 18).
//! Ends early (`Stalled`) if the robot hasn't moved for `CORRECT_STALL_TIME`, or
//! the error being worked on hasn't reached a new low for `CORRECT_NO_PROGRESS_TIME`, and
//! always by `CORRECT_TIMEOUT`. A stall that happens inside the advertised tolerance
//! (`CORRECT_POS_TOL_IN`, `CORRECT_HEADING_TOL_DEG`) counts as settled.

use core::f64::consts::{FRAC_PI_2, PI};

use crate::angle::wrap_to_pi;
use crate::config::{
    CORRECT_DRIVE_MIN_V, CORRECT_DRIVE_SCALE, CORRECT_HEADING_TOL_DEG, CORRECT_LEAD,
    CORRECT_NO_PROGRESS_TIME, CORRECT_PIVOT_ABOVE_DEG, CORRECT_PIVOT_UNTIL_DEG, CORRECT_POS_TOL_IN,
    CORRECT_STALL_TIME,
    CORRECT_TIMEOUT, CORRECT_TURN_MIN_V, CORRECT_TURN_SCALE, DRIVE_IN_PER_MOTOR_DEG, LOOP_PERIOD,
};
use crate::drive::Drivetrain;
use crate::hal::{Clock, Console, Hal};
use crate::localization::{Localizer, Pose};
use crate::math;
use crate::probe::Probe;
use crate::ticker::Ticker;
use crate::time::{Duration, Instant};

const RAD_TO_DEG: f64 = 180.0 / PI;
/// `DRIVE_PID` was tuned in motor-encoder degrees (v1's `straight()`), so distances are fed to
/// it in the same units to reuse the gains as-is.
const MOTOR_DEG_PER_IN: f64 = 1.0 / DRIVE_IN_PER_MOTOR_DEG;
/// Leave the final-heading phase only past this distance (hysteresis).
const REAPPROACH_IN: f64 = 1.5 * CORRECT_POS_TOL_IN;
/// Heading counts as done inside half the tolerance, so it doesn't stop right on the edge.
const HEADING_DONE_DEG: f64 = 0.5 * CORRECT_HEADING_TOL_DEG;
/// Progress check: the error has to beat its best by at least this much to count.
const DRIVE_PROGRESS_IN: f64 = 0.05;
const TURN_PROGRESS_DEG: f64 = 0.1;
/// Stuck check: the robot counts as not moving while it stays within this of where it was.
const STILL_IN: f64 = 0.05;
const STILL_DEG: f64 = 0.1;
/// Wheel speed (m/s) below which the robot counts as stopped for settling: coasting from here
/// at the measured 0.85 m/s^2 rolls under 0.01 in.
const SETTLED_MPS: f64 = 0.02;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Phase {
    /// Driving toward the carrot while steering.
    Approach,
    /// Aim too far off: turning in place toward the carrot.
    Pivot,
    /// At the point: turning in place to the final heading.
    FinalHeading,
}

impl Phase {
    const fn name(self) -> &'static str {
        match self {
            Self::Approach => "approach",
            Self::Pivot => "pivot",
            Self::FinalHeading => "final_heading",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Outcome {
    Settled,
    Stalled,
    TimedOut,
}

impl Outcome {
    pub const fn short_name(self) -> &'static str {
        match self {
            Self::Settled => "settled",
            Self::Stalled => "STALLED",
            Self::TimedOut => "TIMEOUT",
        }
    }
}

/// Move to `target` (pose in inches/radians). Always leaves the drive stopped.
pub async fn run<H: Hal>(
    drive: &mut Drivetrain<H>,
    loc: &Localizer<H>,
    console: &H::Console,
    target: Pose,
) -> Outcome {
    let clock = drive.clock().clone();
    let start = clock.now();
    let deadline = start + CORRECT_TIMEOUT;
    let settle_time = Duration::from_millis(drive.turn_pid.config().settle_ms + 1);
    let (tsin, tcos) = math::sin_cos(target.theta);
    // Vector from the robot to the carrot.
    let carrot = |p: Pose, dist: f64| {
        (target.x - CORRECT_LEAD * dist * tsin - p.x, target.y - CORRECT_LEAD * dist * tcos - p.y)
    };

    // Nose-first or tail-first, fixed for the whole correction so it can't flip mid-way.
    let p = loc.pose();
    let (cx, cy) = carrot(p, math::hypot(target.x - p.x, target.y - p.y));
    let flip = if wrap_to_pi(math::atan2(cx, cy) - p.theta).abs() > FRAC_PI_2 { PI } else { 0.0 };

    let mut phase = None;
    let mut settled_since: Option<Instant> = None;
    let mut stall = Stall::default();
    let mut still = Still::default();
    let mut ticker = Ticker::new(&clock, LOOP_PERIOD);

    let outcome = loop {
        let now = clock.now();
        let p = loc.pose();
        let (dx, dy) = (target.x - p.x, target.y - p.y);
        let dist = math::hypot(dx, dy);
        let heading_err = wrap_to_pi(target.theta - p.theta) * RAD_TO_DEG;

        // Unknown wheel speeds (motor unplugged) count as stopped, as before.
        let rolling = match drive.wheel_speeds_mps() {
            (Some(l), Some(r)) => l.abs().max(r.abs()) >= SETTLED_MPS,
            _ => false,
        };
        if dist < CORRECT_POS_TOL_IN && heading_err.abs() < HEADING_DONE_DEG && !rolling {
            if now - *settled_since.get_or_insert(now) >= settle_time {
                break Outcome::Settled;
            }
        } else {
            settled_since = None;
        }

        // Aim error toward the carrot, from whichever end leads.
        let (cx, cy) = carrot(p, dist);
        let aim_err = wrap_to_pi(math::atan2(cx, cy) + flip - p.theta) * RAD_TO_DEG;

        let next = match phase {
            Some(Phase::FinalHeading) if dist <= REAPPROACH_IN => Phase::FinalHeading,
            _ if dist <= CORRECT_POS_TOL_IN => Phase::FinalHeading,
            Some(Phase::Pivot) if aim_err.abs() > CORRECT_PIVOT_UNTIL_DEG => Phase::Pivot,
            _ if aim_err.abs() > CORRECT_PIVOT_ABOVE_DEG => Phase::Pivot,
            _ => Phase::Approach,
        };
        if phase != Some(next) {
            console.log(format_args!(
                "  corrector {:>5} ms: {next:?} at ({:.2}, {:.2}, {:.1} deg), dist {dist:.2} in, aim err {aim_err:.1} deg{}",
                (now - start).as_millis(),
                p.x,
                p.y,
                p.theta.to_degrees(),
                if flip == 0.0 { "" } else { ", tail-first" }
            ));
            phase = Some(next);
            drive.drive_pid.reset();
            drive.turn_pid.reset();
            stall = Stall::default();
        }

        let (forward, turn, err, progress) = match next {
            Phase::Approach => {
                // Distance left along the robot's facing: negative once past the target, so it
                // backs up. Same sign convention whether driving nose- or tail-first.
                let (s, c) = math::sin_cos(p.theta);
                let along = dx * s + dy * c;
                let pid = drive.drive_pid.calculate(along * MOTOR_DEG_PER_IN, 0.0, CORRECT_DRIVE_SCALE);
                let mut forward = pid * math::cos(aim_err / RAD_TO_DEG);
                if forward * along > 0.0 && forward.abs() < CORRECT_DRIVE_MIN_V {
                    forward = CORRECT_DRIVE_MIN_V.copysign(along);
                }
                let turn = drive.turn_pid.calculate(aim_err, 0.0, CORRECT_TURN_SCALE);
                (forward, turn, dist, DRIVE_PROGRESS_IN)
            }
            Phase::Pivot | Phase::FinalHeading => {
                let err = if next == Phase::Pivot { aim_err } else { heading_err };
                let pid = drive.turn_pid.calculate(err, 0.0, CORRECT_TURN_SCALE);
                (0.0, with_floor(pid, err, HEADING_DONE_DEG, CORRECT_TURN_MIN_V), err.abs(), TURN_PROGRESS_DEG)
            }
        };

        // Leave room for the turn, as in `straight()`.
        let max_forward = 12.0 - turn.abs();
        let forward = forward.clamp(-max_forward, max_forward);
        drive.move_raw(forward + turn, forward - turn);
        console.probe(&Probe::Correct {
            phase: next.name(),
            left_volts: (forward + turn).clamp(-12.0, 12.0),
            right_volts: (forward - turn).clamp(-12.0, 12.0),
        });

        if still.update(p, now) || stall.update(err, progress, now) {
            let in_tol = dist < CORRECT_POS_TOL_IN && heading_err.abs() < CORRECT_HEADING_TOL_DEG;
            break if in_tol { Outcome::Settled } else { Outcome::Stalled };
        }
        if now >= deadline {
            break Outcome::TimedOut;
        }
        ticker.tick().await;
    };
    drive.stop();
    let p = loc.pose();
    console.log(format_args!(
        "  corrector {:>5} ms: {outcome:?} at ({:.2}, {:.2}, {:.1} deg)",
        (clock.now() - start).as_millis(),
        p.x,
        p.y,
        p.theta.to_degrees()
    ));
    outcome
}

/// Push `out` up to at least `min_v` toward the target while |error| is at least `range`, so the
/// PID can't stall short against friction. When the PID is braking (output opposes the error)
/// it's left alone.
fn with_floor(out: f64, error: f64, range: f64, min_v: f64) -> f64 {
    if error.abs() >= range && out * error >= 0.0 && out.abs() < min_v {
        min_v.copysign(error)
    } else {
        out
    }
}

/// True once the error hasn't beaten its best by `progress` for `CORRECT_NO_PROGRESS_TIME`.
/// Reset at every phase change (each phase works on a different error).
#[derive(Default)]
struct Stall {
    best: Option<f64>,
    since: Option<Instant>,
}

impl Stall {
    fn update(&mut self, error: f64, progress: f64, now: Instant) -> bool {
        match self.best {
            Some(best) if error >= best - progress => {
                now - *self.since.get_or_insert(now) >= CORRECT_NO_PROGRESS_TIME
            }
            _ => {
                self.best = Some(error);
                self.since = Some(now);
                false
            }
        }
    }
}

/// True once the robot has stayed within `STILL_IN` / `STILL_DEG` of one pose for
/// `CORRECT_STALL_TIME`, i.e. it isn't moving at all.
#[derive(Default)]
struct Still {
    anchor: Option<(Pose, Instant)>,
}

impl Still {
    fn update(&mut self, p: Pose, now: Instant) -> bool {
        match self.anchor {
            Some((a, since))
                if math::hypot(p.x - a.x, p.y - a.y) < STILL_IN
                    && (wrap_to_pi(p.theta - a.theta) * RAD_TO_DEG).abs() < STILL_DEG =>
            {
                now - since >= CORRECT_STALL_TIME
            }
            _ => {
                self.anchor = Some((p, now));
                false
            }
        }
    }
}
