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
    /// Drivetrain calibration (see robot/src/calib.rs; needs a ~9 ft straight lane).
    CALIB_ALL,
    CALIB_RAMP_FWD,
    CALIB_RAMP_REV,
    CALIB_STEP_FWD,
    CALIB_STEP_REV,
    CALIB_ANG_RAMP,
    CALIB_ANG_STEP,
    CALIB_SPIN,
    /// Every CALIB test with slow ramps and long steps, kept inside one 10 ft lane
    /// (`Profile::PRINT`), then a straight 48 in and a 90 deg turn to check against a tape. Fits
    /// kS/kV/kA, tau and track width on the brain and prints them to the terminal
    /// (`cargo v5 terminal`). Terminal only: no SD card needed.
    CALIB_PRINT,
}

impl Routine {
    pub const ALL: [Self; 10] = [
        Self::TEST_MOVE,
        Self::CALIB_ALL,
        Self::CALIB_RAMP_FWD,
        Self::CALIB_RAMP_REV,
        Self::CALIB_STEP_FWD,
        Self::CALIB_STEP_REV,
        Self::CALIB_ANG_RAMP,
        Self::CALIB_ANG_STEP,
        Self::CALIB_SPIN,
        Self::CALIB_PRINT,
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
            Self::CALIB_PRINT => "CALIB_PRINT",
        }
    }

    /// Look a routine up by name, ignoring case.
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|r| r.name().eq_ignore_ascii_case(name))
    }

    /// The calibration run this routine is, or `None` if it isn't CALIB.
    pub const fn calib(self) -> Option<CalibRun> {
        match self {
            Self::TEST_MOVE => None,
            Self::CALIB_ALL => Some(CalibRun::All),
            Self::CALIB_PRINT => Some(CalibRun::Print),
            Self::CALIB_RAMP_FWD => Some(CalibRun::One(Test::RampFwd)),
            Self::CALIB_RAMP_REV => Some(CalibRun::One(Test::RampRev)),
            Self::CALIB_STEP_FWD => Some(CalibRun::One(Test::StepFwd)),
            Self::CALIB_STEP_REV => Some(CalibRun::One(Test::StepRev)),
            Self::CALIB_ANG_RAMP => Some(CalibRun::One(Test::AngRamp)),
            Self::CALIB_ANG_STEP => Some(CalibRun::One(Test::AngStep)),
            Self::CALIB_SPIN => Some(CalibRun::One(Test::Spin)),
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

/// What a CALIB routine runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibRun {
    /// One test, `Profile::FIELD` settings.
    One(Test),
    /// Every test, `Profile::FIELD` settings (`CALIB_ALL`).
    All,
    /// Every test with `Profile::PRINT`, then the validation moves, fit, terminal summary
    /// (`CALIB_PRINT`).
    Print,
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

/// The voltages, times and travel limit a set of tests runs with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Profile {
    /// Ramp rates, volts per second.
    pub linear_ramp_v_per_s: f64,
    pub ang_ramp_v_per_s: f64,
    /// Step voltage, straight and in place.
    pub step_v: f64,
    pub linear_step_time: Duration,
    pub ang_step_time: Duration,
    /// Where straight tests cut the motors (safety only; then they coast).
    pub travel: Travel,
}

/// Travel limit for the straight tests.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Travel {
    /// Each test cuts after this many inches from where it started.
    PerTest(f64),
    /// Every test stays in one lane: lane position 0 is where the routine started, forward
    /// tests cut at `+length`, reverse tests cut at 0. The robot coasts a little past either end
    /// after the cut, so the floor needs a margin beyond the lane (see `LANE_MARGIN_IN`).
    Lane(f64),
}

impl Travel {
    /// Whether a straight test should cut the motors now. `moved_in`: travel since this test
    /// started; `lane_in`: travel since the routine started (forward positive).
    pub fn cut(self, test: Test, moved_in: f64, lane_in: f64) -> bool {
        if !test.is_straight() {
            return false;
        }
        match self {
            Self::PerTest(max) => moved_in.abs() >= max,
            Self::Lane(length) if test.is_forward() => lane_in >= length,
            Self::Lane(_) => lane_in <= 0.0,
        }
    }
}

/// `CALIB_PRINT` floor budget, inches. Total floor needed along the lane is
/// `LANE_MARGIN_IN + ROBOT_LENGTH_IN + LANE_IN + LANE_MARGIN_IN` = 120 in (10 ft).
pub const LANE_IN: f64 = 60.0;
/// Coast room past each end of the lane after a cut.
pub const LANE_MARGIN_IN: f64 = 21.0;
/// Robot length the budget assumes (front to back, over the bumpers/frame).
pub const ROBOT_LENGTH_IN: f64 = 18.0;

impl Profile {
    /// `CALIB_ALL` and the single tests: shortened to fit a 12 x 12 ft field (unchanged).
    pub const FIELD: Self = Self {
        linear_ramp_v_per_s: LINEAR_RAMP_V_PER_S,
        ang_ramp_v_per_s: ANG_RAMP_V_PER_S,
        step_v: STEP_V,
        linear_step_time: LINEAR_STEP_TIME,
        ang_step_time: ANG_STEP_TIME,
        travel: Travel::PerTest(72.0),
    };
    /// `CALIB_PRINT`: slow 1 V/s ramps (better kS/kV) and 3 s steps everywhere, every straight
    /// test kept inside one `LANE_IN` lane, so the whole routine fits in 10 ft of floor.
    pub const PRINT: Self = Self {
        linear_ramp_v_per_s: 1.0,
        ang_ramp_v_per_s: 1.0,
        step_v: 7.0,
        linear_step_time: Duration::from_secs(3),
        ang_step_time: Duration::from_secs(3),
        travel: Travel::Lane(LANE_IN),
    };
}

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

    /// Left/right volts at `t` seconds into the drive phase, `Profile::FIELD` settings.
    pub fn command(self, t: f64) -> (f64, f64) {
        self.command_in(&Profile::FIELD, t)
    }

    /// Left/right volts at `t` seconds into the drive phase.
    pub fn command_in(self, p: &Profile, t: f64) -> (f64, f64) {
        let linear_ramp = (p.linear_ramp_v_per_s * t).min(12.0);
        let ang_ramp = (p.ang_ramp_v_per_s * t).min(12.0);
        match self {
            Self::RampFwd => (linear_ramp, linear_ramp),
            Self::RampRev => (-linear_ramp, -linear_ramp),
            Self::StepFwd => (p.step_v, p.step_v),
            Self::StepRev => (-p.step_v, -p.step_v),
            Self::AngRamp => (ang_ramp, -ang_ramp),
            Self::AngStep => (p.step_v, -p.step_v),
            Self::Spin => (SPIN_V, -SPIN_V),
        }
    }

    /// Drive-phase length, `Profile::FIELD` settings (the spin also ends early at 360 deg,
    /// straight tests at the travel limit).
    pub const fn duration(self) -> Duration {
        self.duration_in(&Profile::FIELD)
    }

    pub const fn duration_in(self, p: &Profile) -> Duration {
        match self {
            Self::StepFwd | Self::StepRev => p.linear_step_time,
            Self::AngStep => p.ang_step_time,
            _ => MAX_TEST_TIME,
        }
    }

    /// Drives forward in a straight line.
    pub const fn is_forward(self) -> bool {
        matches!(self, Self::RampFwd | Self::StepFwd)
    }

    /// Drives in a straight line (so it has the travel limit).
    pub const fn is_straight(self) -> bool {
        matches!(self, Self::RampFwd | Self::RampRev | Self::StepFwd | Self::StepRev)
    }
}
