//! The autonomous routine registry: every routine `autonomous()` can run, picked with
//! `config::AUTON`. The robot and the simulator both dispatch through this list, so the sim
//! can only ever run what the robot's `autonomous()` runs.
//!
//! The CALIB routines' test definitions live here too (pure data); the runner that drives them
//! and logs to the SD card is robot-only (`robot/src/calib.rs`, which documents the tests).

use crate::localization::Pose;
use crate::time::Duration;

/// Every autonomous routine, picked by name with `config::AUTON`.
#[allow(non_camel_case_types, reason = "names match how routines are referred to: CALIB_ALL etc.")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Routine {
    /// The simple test move to (24, 48, 90 deg), result shown on the controller.
    TEST_MOVE,
    /// Drivetrain calibration (see robot/src/calib.rs; needs 10-20 ft of clear floor).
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
    pub const ALL: [Self; 9] = [
        Self::TEST_MOVE,
        Self::CALIB_ALL,
        Self::CALIB_RAMP_FWD,
        Self::CALIB_RAMP_REV,
        Self::CALIB_STEP_FWD,
        Self::CALIB_STEP_REV,
        Self::CALIB_ANG_RAMP,
        Self::CALIB_ANG_STEP,
        Self::CALIB_SPIN,
    ];

    pub const fn name(self) -> &'static str {
        match self {
            Self::TEST_MOVE => "TEST_MOVE",
            Self::CALIB_ALL => "CALIB_ALL",
            Self::CALIB_RAMP_FWD => "CALIB_RAMP_FWD",
            Self::CALIB_RAMP_REV => "CALIB_RAMP_REV",
            Self::CALIB_STEP_FWD => "CALIB_STEP_FWD",
            Self::CALIB_STEP_REV => "CALIB_STEP_REV",
            Self::CALIB_ANG_RAMP => "CALIB_ANG_RAMP",
            Self::CALIB_ANG_STEP => "CALIB_ANG_STEP",
            Self::CALIB_SPIN => "CALIB_SPIN",
        }
    }

    /// Look a routine up by name, ignoring case.
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|r| r.name().eq_ignore_ascii_case(name))
    }

    /// The calibration test this routine runs: `Some(None)` = all of them, `None` = not CALIB.
    pub const fn calib(self) -> Option<Option<Test>> {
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

    /// Runs only on the robot (CALIB writes its CSVs to the SD card).
    pub const fn robot_only(self) -> bool {
        self.calib().is_some()
    }

    /// The pose the routine sets odometry to when it starts (where to place the robot).
    /// Must match the `loc.reset(..)` at the top of the routine.
    pub const fn start_pose(self) -> Pose {
        match self {
            Self::TEST_MOVE => Pose::ORIGIN,
            // CALIB never resets odometry; it's open-loop.
            _ => Pose::ORIGIN,
        }
    }
}

/// Constant voltage for `CALIB_SPIN`. Low, so it doesn't overshoot 360 deg by much.
pub const SPIN_V: f64 = 4.0;
/// Ramp rates, volts per second. Straight ramps are faster so they fit on a field.
pub const LINEAR_RAMP_V_PER_S: f64 = 2.5;
pub const ANG_RAMP_V_PER_S: f64 = 1.0;
/// Step tests: voltage and duration.
pub const STEP_V: f64 = 7.0;
pub const LINEAR_STEP_TIME: Duration = Duration::from_millis(1500);
pub const ANG_STEP_TIME: Duration = Duration::from_secs(3);
/// Hard limit on any test's drive phase.
pub const MAX_TEST_TIME: Duration = Duration::from_secs(10);

/// One calibration test.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Test {
    RampFwd,
    RampRev,
    StepFwd,
    StepRev,
    AngRamp,
    AngStep,
    Spin,
}

impl Test {
    /// `CALIB_ALL` order.
    pub const ALL: [Self; 7] = [
        Self::RampFwd,
        Self::RampRev,
        Self::StepFwd,
        Self::StepRev,
        Self::AngRamp,
        Self::AngStep,
        Self::Spin,
    ];

    pub const fn name(self) -> &'static str {
        match self {
            Self::RampFwd => "CALIB_RAMP_FWD",
            Self::RampRev => "CALIB_RAMP_REV",
            Self::StepFwd => "CALIB_STEP_FWD",
            Self::StepRev => "CALIB_STEP_REV",
            Self::AngRamp => "CALIB_ANG_RAMP",
            Self::AngStep => "CALIB_ANG_STEP",
            Self::Spin => "CALIB_SPIN",
        }
    }

    pub const fn file(self) -> &'static str {
        match self {
            Self::RampFwd => "calib_ramp_fwd.csv",
            Self::RampRev => "calib_ramp_rev.csv",
            Self::StepFwd => "calib_step_fwd.csv",
            Self::StepRev => "calib_step_rev.csv",
            Self::AngRamp => "calib_ang_ramp.csv",
            Self::AngStep => "calib_ang_step.csv",
            Self::Spin => "calib_spin.csv",
        }
    }

    /// Left/right volts at `t` seconds into the drive phase.
    pub fn command(self, t: f64) -> (f64, f64) {
        let linear_ramp = (LINEAR_RAMP_V_PER_S * t).min(12.0);
        let ang_ramp = (ANG_RAMP_V_PER_S * t).min(12.0);
        match self {
            Self::RampFwd => (linear_ramp, linear_ramp),
            Self::RampRev => (-linear_ramp, -linear_ramp),
            Self::StepFwd => (STEP_V, STEP_V),
            Self::StepRev => (-STEP_V, -STEP_V),
            Self::AngRamp => (ang_ramp, -ang_ramp),
            Self::AngStep => (STEP_V, -STEP_V),
            Self::Spin => (SPIN_V, -SPIN_V),
        }
    }

    /// Drive-phase length (the spin also ends early at 360 deg, straight tests at 6 ft).
    pub const fn duration(self) -> Duration {
        match self {
            Self::StepFwd | Self::StepRev => LINEAR_STEP_TIME,
            Self::AngStep => ANG_STEP_TIME,
            _ => MAX_TEST_TIME,
        }
    }

    /// Drives in a straight line (so it has the travel limit).
    pub const fn is_straight(self) -> bool {
        matches!(self, Self::RampFwd | Self::RampRev | Self::StepFwd | Self::StepRev)
    }
}
