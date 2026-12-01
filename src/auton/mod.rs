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

pub mod calib;
pub mod tests;

use std::time::Duration;

use vexide::time::sleep;

use crate::localization::Pose;
use crate::ramsete::{Move, MoveReport};
use crate::robot::Robot;

/// Every autonomous routine, picked by name with `config::AUTON`.
#[allow(non_camel_case_types, reason = "names match how routines are referred to: CALIB_ALL etc.")]
#[allow(dead_code, reason = "only the routine chosen in config::AUTON is constructed")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Routine {
    /// The simple test move to (24, 48, 90 deg), result shown on the controller.
    TEST_MOVE,
    /// Drivetrain calibration (see `calib.rs`; needs 10-20 ft of clear floor).
    CALIB_ALL,
    CALIB_RAMP_FWD,
    CALIB_RAMP_REV,
    CALIB_STEP_FWD,
    CALIB_STEP_REV,
    CALIB_ANG_RAMP,
    CALIB_ANG_STEP,
    CALIB_SPIN,
}

impl Routine {
    /// The calibration test this routine runs: `Some(None)` = all of them, `None` = not CALIB.
    pub const fn calib(self) -> Option<Option<calib::Test>> {
        use calib::Test;
        match self {
            Self::TEST_MOVE => None,
            Self::CALIB_ALL => Some(None),
            Self::CALIB_RAMP_FWD => Some(Some(Test::RampFwd)),
            Self::CALIB_RAMP_REV => Some(Some(Test::RampRev)),
            Self::CALIB_STEP_FWD => Some(Some(Test::StepFwd)),
            Self::CALIB_STEP_REV => Some(Some(Test::StepRev)),
            Self::CALIB_ANG_RAMP => Some(Some(Test::AngRamp)),
            Self::CALIB_ANG_STEP => Some(Some(Test::AngStep)),
            Self::CALIB_SPIN => Some(Some(Test::Spin)),
        }
    }
}

#[allow(dead_code, reason = "step-list autons; unused while autonomous runs single moves")]
pub enum Step {
    Move(Move),
    /// Instant action (set a motor, fire a piston). Doesn't break a chain.
    Do(fn(&mut Robot)),
    /// Pause. The move before it always stops first.
    Wait(Duration),
}

impl Robot {
    /// Run one move from rest and stop at the end. Use this to write an auton as plain code:
    /// `self.loc.reset(start); self.go(Move::to(0.0, 24.0, 0.0)).await;`
    pub async fn go(&mut self, mv: Move) -> MoveReport {
        let report =
            self.motion.run_move(&mut self.drive, &self.loc, &mv, self.controller.id(), 0.0, 0.0).await;
        self.drive.stop();
        report
    }

    /// Run a step list starting from field pose `start` (inches, radians).
    #[allow(dead_code, reason = "step-list autons; unused while autonomous runs single moves")]
    pub async fn run_steps(&mut self, start: Pose, steps: &[Step]) {
        self.loc.reset(start);
        // Path speed carried into the next move by a chain (0 = starting from rest).
        let mut carried = 0.0;

        for (i, step) in steps.iter().enumerate() {
            match step {
                Step::Move(mv) => {
                    let v_end = exit_speed(mv, next_move(&steps[i + 1..]));
                    self.motion.run_move(&mut self.drive, &self.loc, mv, self.controller.id(), carried, v_end).await;
                    carried = if v_end > 0.0 {
                        // Measured speed along the direction of travel. If the motors can't be
                        // read, assume the profile's end speed was reached.
                        let (l, r) = self.drive.wheel_speeds_mps();
                        let forward = match (l, r) {
                            (Some(l), Some(r)) => 0.5 * (l + r),
                            _ => if mv.reverse { -v_end } else { v_end },
                        };
                        (if mv.reverse { -forward } else { forward }).max(0.0)
                    } else {
                        0.0
                    };
                }
                Step::Do(action) => action(self),
                Step::Wait(time) => sleep(*time).await,
            }
        }
        self.drive.stop();
    }
}

#[allow(dead_code, reason = "step-list autons; unused while autonomous runs single moves")]
/// The next move, if only instant `Do` steps come before it. A `Wait` or the end of the list
/// means the robot should stop.
fn next_move(rest: &[Step]) -> Option<&Move> {
    for step in rest {
        match step {
            Step::Move(mv) => return Some(mv),
            Step::Do(_) => {}
            Step::Wait(_) => return None,
        }
    }
    None
}

#[allow(dead_code, reason = "step-list autons; unused while autonomous runs single moves")]
/// Speed to end `mv` at: 0 to stop, or the slower of the two moves' top speeds to chain.
fn exit_speed(mv: &Move, next: Option<&Move>) -> f64 {
    match next {
        Some(next) if !mv.stop && !mv.correct_final && next.reverse == mv.reverse => {
            mv.limits().v_max.min(next.limits().v_max)
        }
        _ => 0.0,
    }
}
