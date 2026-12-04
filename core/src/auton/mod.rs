//! Phase 4: autons as a list of steps (move, action, move, action, ...).
//!
//! - The start pose is set once; odometry runs continuously, so every move starts from
//!   wherever the robot actually is.
//! - Each `Move` gets its own trajectory.
//! - **Chaining:** a move flows into the next one without stopping when the next step is
//!   another move (instant `Do` actions in between are fine), it isn't `.stop()` or
//!   `.precise()`, and both go the same direction. The first move then ends at cruise speed
//!   instead of 0, and the next profile starts from the measured current speed.
//!   Otherwise the move ramps down to a stop.
//!
//! `Bot` is everything an auton drives with (drivetrain, odometry, follower, screen). The robot
//! wraps it together with its mechanisms; the sim runs it on its own. Step lists are generic over
//! the context `A` their `Do` actions get, so robot-only actions can still take `&mut Robot`.

pub mod calib;
pub mod fit;
pub mod tests;

pub use calib::Routine;

use crate::drive::Drivetrain;
use crate::hal::{Clock, Hal};
use crate::localization::{Localizer, Pose};
use crate::ramsete::{Follower, Move, MoveReport};
use crate::time::Duration;

/// Drivetrain + odometry + trajectory follower + controller screen.
pub struct Bot<H: Hal> {
    pub drive: Drivetrain<H>,
    /// Handle to the background odometry task.
    pub loc: Localizer<H>,
    /// Ramsete trajectory follower (owns the trajectory buffer).
    pub motion: Follower,
    pub console: H::Console,
}

impl<H: Hal> Bot<H> {
    pub fn new(drive: Drivetrain<H>, loc: Localizer<H>, console: H::Console) -> Self {
        Self { drive, loc, motion: Follower::new(), console }
    }

    pub fn clock(&self) -> &H::Clock {
        self.drive.clock()
    }

    /// Run one move from rest and stop at the end. Use this to write an auton as plain code:
    /// `bot.loc.reset(start); bot.go(Move::to(0.0, 24.0, 0.0)).await;`
    pub async fn go(&mut self, mv: Move) -> MoveReport {
        let report = self.motion.run_move(&mut self.drive, &self.loc, &mv, &self.console, 0.0, 0.0).await;
        self.drive.stop();
        report
    }

    /// Run a routine from the registry, as `autonomous()` does. Returns `false` (doing nothing)
    /// for a robot-only routine (CALIB): the robot crate runs those itself.
    pub async fn run_routine(&mut self, routine: Routine) -> bool {
        match routine {
            Routine::TEST_MOVE => self.test_move().await,
            _ => return false,
        }
        true
    }

    /// `TEST_MOVE`: the simple test auton.
    pub async fn test_move(&mut self) {
        // Track-width test: swap this in when the drivetrain changes.
        // self.measure_track_width().await;

        // Simple test auton: drive from the origin to (24, 48) facing 90 deg, then show the
        // result on the controller.
        self.loc.reset(Pose::ORIGIN);
        let report = self.go(Move::to(50.0, 50.0, 45.0)).await;
        self.show_report(&report).await;
    }
}

/// Anything a step list can run on: it has a `Bot`, and its `Do` actions get the whole thing.
pub trait Auton {
    type H: Hal;
    fn bot(&mut self) -> &mut Bot<Self::H>;
}

impl<H: Hal> Auton for Bot<H> {
    type H = H;
    fn bot(&mut self) -> &mut Bot<H> {
        self
    }
}

pub enum Step<A> {
    Move(Move),
    /// Instant action (set a motor, fire a piston). Doesn't break a chain.
    Do(fn(&mut A)),
    /// Pause. The move before it always stops first.
    Wait(Duration),
}

/// Run a step list starting from field pose `start` (inches, radians).
pub async fn run_steps<A: Auton>(a: &mut A, start: Pose, steps: &[Step<A>]) {
    a.bot().loc.reset(start);
    // Path speed carried into the next move by a chain (0 = starting from rest).
    let mut carried = 0.0;

    for (i, step) in steps.iter().enumerate() {
        match step {
            Step::Move(mv) => {
                let v_end = exit_speed(mv, next_move(&steps[i + 1..]));
                let bot = a.bot();
                bot.motion.run_move(&mut bot.drive, &bot.loc, mv, &bot.console, carried, v_end).await;
                carried = if v_end > 0.0 {
                    // Measured speed along the direction of travel. If the motors can't be
                    // read, assume the profile's end speed was reached.
                    let (l, r) = bot.drive.wheel_speeds_mps();
                    let forward = match (l, r) {
                        (Some(l), Some(r)) => 0.5 * (l + r),
                        _ => if mv.reverse { -v_end } else { v_end },
                    };
                    (if mv.reverse { -forward } else { forward }).max(0.0)
                } else {
                    0.0
                };
            }
            Step::Do(action) => action(a),
            Step::Wait(time) => {
                let clock = a.bot().clock().clone();
                clock.sleep(*time).await;
            }
        }
    }
    a.bot().drive.stop();
}

/// The next move, if only instant `Do` steps come before it. A `Wait` or the end of the list
/// means the robot should stop.
fn next_move<A>(rest: &[Step<A>]) -> Option<&Move> {
    for step in rest {
        match step {
            Step::Move(mv) => return Some(mv),
            Step::Do(_) => {}
            Step::Wait(_) => return None,
        }
    }
    None
}

/// Speed to end `mv` at: 0 to stop, or the slower of the two moves' top speeds to chain.
fn exit_speed(mv: &Move, next: Option<&Move>) -> f64 {
    match next {
        Some(next) if !mv.stop && !mv.correct_final && next.reverse == mv.reverse => {
            mv.limits().v_max.min(next.limits().v_max)
        }
        _ => 0.0,
    }
}
