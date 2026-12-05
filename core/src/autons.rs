//! # THE autons file: write, add and pick autonomous routines here.
//!
//! Everything about which auton runs lives in this one file. The robot and the simulator both
//! read it, so what you see in the sim is what the robot runs.
//!
//! ## Pick which auton runs
//! Change [`AUTON`] below (one line). On a computer you can also run `./v5 auton NAME`, which
//! edits that line for you, and `./v5 autons` lists the names.
//!
//! ## Add an auton (2 steps)
//! 1. Write a function below: `pub async fn my_auton<H: Hal>(bot: &mut Bot<H>) { ... }`.
//!    Use `bot.go(Move::to(x, y, heading_deg)).await` for each move, or
//!    `run_steps(bot, start, &[...])` for chained moves.
//! 2. Add one line to the `autons { }` list at the bottom: `MY_AUTON @ start_pose => my_auton;`
//!
//! That's it. The name shows up in `./v5 autons`, `cargo run -p sim -- --auton MY_AUTON`, and the
//! visualizer's picker (Tab). Nothing else needs editing.

use crate::auton::calib::{CalibRun, Test};
use crate::auton::Bot;
use crate::hal::Hal;
use crate::localization::Pose;
use crate::ramsete::Move;

// ============================================================================================
//  1. WHICH AUTON RUNS (change this line)
// ============================================================================================

/// The routine `autonomous()` runs on the robot, and the simulator's default.
pub const AUTON: Routine = Routine::TEST_MOVE;

// ============================================================================================
//  2. YOUR AUTONS (add functions here)
// ============================================================================================
//
// Coordinates are field inches, +Y forward, heading in degrees. The routine's start pose (in the
// list at the bottom) is where odometry starts; place the robot there.

/// Simple test: drive to (50, 50) facing 45 deg, then show the result on the controller.
pub async fn test_move<H: Hal>(bot: &mut Bot<H>) {
    // Track-width test: swap this in when the drivetrain changes.
    // bot.measure_track_width().await;
    let report = bot.go(Move::to(50.0, 50.0, 45.0)).await;
    bot.show_report(&report).await;
}

// ============================================================================================
//  3. THE LIST (one line per auton)
// ============================================================================================
//
//   NAME @ start_pose => function;
//
// Calibration routines (robot-only, SD card / terminal) are at the bottom; they rarely change.

routines! {
    autons {
        TEST_MOVE @ Pose::ORIGIN => test_move;
        // MY_AUTON @ Pose::new(-48.0, -60.0, 0.0) => my_auton;
    }
    calibs {
        CALIB_ALL      => CalibRun::All;
        CALIB_RAMP_FWD => CalibRun::One(Test::RampFwd);
        CALIB_RAMP_REV => CalibRun::One(Test::RampRev);
        CALIB_STEP_FWD => CalibRun::One(Test::StepFwd);
        CALIB_STEP_REV => CalibRun::One(Test::StepRev);
        CALIB_ANG_RAMP => CalibRun::One(Test::AngRamp);
        CALIB_ANG_STEP => CalibRun::One(Test::AngStep);
        CALIB_SPIN     => CalibRun::One(Test::Spin);
        // Every test with slow ramps inside one 10 ft lane, then fit + terminal summary.
        CALIB_PRINT    => CalibRun::Print;
    }
}

// ============================================================================================
//  Plumbing below: generated from the list above. You shouldn't need to touch it.
// ============================================================================================

macro_rules! routines {
    (
        autons { $( $a:ident @ $start:expr => $f:ident; )* }
        calibs { $( $c:ident => $run:expr; )* }
    ) => {
        /// Every autonomous routine: your autons plus the robot-only CALIB ones.
        #[allow(non_camel_case_types, reason = "names match how routines are referred to")]
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        pub enum Routine {
            $( $a, )*
            $( $c, )*
        }

        impl Routine {
            /// All routines, autons first.
            pub const ALL: &'static [Self] = &[ $( Self::$a, )* $( Self::$c, )* ];

            pub const fn name(self) -> &'static str {
                match self {
                    $( Self::$a => stringify!($a), )*
                    $( Self::$c => stringify!($c), )*
                }
            }

            /// Look a routine up by name, ignoring case.
            pub fn from_name(name: &str) -> Option<Self> {
                Self::ALL.iter().copied().find(|r| r.name().eq_ignore_ascii_case(name))
            }

            /// The calibration run this routine is, or `None` for a normal auton.
            pub const fn calib(self) -> Option<CalibRun> {
                match self {
                    $( Self::$a => None, )*
                    $( Self::$c => Some($run), )*
                }
            }

            /// Runs only on the robot (CALIB writes to the SD card / terminal).
            pub const fn robot_only(self) -> bool {
                self.calib().is_some()
            }

            /// Where to place the robot: the pose odometry is set to when the routine starts.
            pub const fn start_pose(self) -> Pose {
                match self {
                    $( Self::$a => $start, )*
                    $( Self::$c => Pose::ORIGIN, )* // CALIB is open-loop
                }
            }
        }

        impl<H: Hal> Bot<H> {
            /// Run a routine from the list, as `autonomous()` does: sets odometry to its start
            /// pose, then runs it. Returns `false` (doing nothing) for a robot-only CALIB routine.
            pub async fn run_routine(&mut self, routine: Routine) -> bool {
                match routine {
                    $( Routine::$a => {
                        self.loc.reset(routine.start_pose());
                        $f(self).await;
                    } )*
                    _ => return false,
                }
                true
            }
        }
    };
}
use routines;
