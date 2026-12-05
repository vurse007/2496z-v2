//! The CALIB routines' test definitions (pure data). The routine list itself is in
//! `autons.rs`; the runner that drives these tests is robot-only (`robot/src/calib.rs`, which
//! documents them).

use crate::localization::Pose;
use crate::time::Duration;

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
    /// Every test stays in one lane (`Lane`): position 0 is where the routine started, `length`
    /// the far end. A test heading down the lane cuts at `length`, one heading back cuts at 0,
    /// whichever way the robot faces. The robot coasts a little past either end after the cut,
    /// so the floor needs a margin beyond the lane (see `LANE_MARGIN_IN`).
    Lane(f64),
}

impl Travel {
    /// Whether a straight test should cut the motors now. `moved_in`: travel since this test
    /// started; `lane_in`: position along the lane (`Lane::pos`); `back`: the robot faces back
    /// up the lane (toward 0), so its forward tests head toward 0.
    pub fn cut(self, test: Test, moved_in: f64, lane_in: f64, back: bool) -> bool {
        if !test.is_straight() {
            return false;
        }
        match self {
            Self::PerTest(max) => moved_in.abs() >= max,
            Self::Lane(length) if test.is_forward() != back => lane_in >= length,
            Self::Lane(_) => lane_in <= 0.0,
        }
    }
}

/// The lane on the field: where the routine started and which way is "down the lane".
#[derive(Clone, Copy, Debug)]
pub struct Lane {
    pub origin: Pose,
}

impl Lane {
    /// Position along the lane (inches from the start, down the lane positive) of odometry pose
    /// `p`.
    pub fn pos(&self, p: Pose) -> f64 {
        let (s, c) = crate::math::sin_cos(self.origin.theta);
        (p.x - self.origin.x) * s + (p.y - self.origin.y) * c
    }

    /// The field point `at_in` down the lane from the start.
    pub fn point(&self, at_in: f64) -> (f64, f64) {
        let (s, c) = crate::math::sin_cos(self.origin.theta);
        (self.origin.x + at_in * s, self.origin.y + at_in * c)
    }

    /// Heading (radians) facing down the lane, or back up it.
    pub fn heading(&self, back: bool) -> f64 {
        if back { self.origin.theta + core::f64::consts::PI } else { self.origin.theta }
    }
}

/// One step of `CALIB_PRINT`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PrintStep {
    /// Run a test, facing down the lane (`back = false`) or back up it.
    Run { test: Test, back: bool },
    /// Ramsete to this lane position, keeping the way the robot faces (`back`); drives in
    /// reverse when the point is behind it. Ends stopped.
    Go { lane_in: f64, back: bool },
    /// Turn in place to face down the lane or back up it.
    Face { back: bool },
    /// The two validation moves (Ramsete straight 48 in, 90 deg point turn), from lane 0
    /// facing down the lane.
    Validate,
}

/// Lane middle: the in-place tests run here, with room to spin.
pub const LANE_MID_IN: f64 = 30.0;

/// `CALIB_PRINT`'s whole sequence. The straight tests run twice, facing down the lane and then
/// facing back up it, so a floor slope (which helps one way down the lane and hurts the other)
/// can be told apart from the robot driving differently forward and in reverse. Facing back,
/// the reverse tests go first so the robot heads down the lane first, as when facing down.
pub const PRINT_PLAN: [PrintStep; 17] = {
    use PrintStep::{Face, Go, Run, Validate};
    [
        Run { test: Test::RampFwd, back: false },
        Run { test: Test::RampRev, back: false },
        Run { test: Test::StepFwd, back: false },
        Run { test: Test::StepRev, back: false },
        Go { lane_in: LANE_MID_IN, back: false },
        Run { test: Test::AngRamp, back: false },
        Run { test: Test::AngStep, back: false },
        Run { test: Test::Spin, back: false },
        Face { back: true },
        Go { lane_in: 0.0, back: true },
        Run { test: Test::RampRev, back: true },
        Run { test: Test::RampFwd, back: true },
        Run { test: Test::StepRev, back: true },
        Run { test: Test::StepFwd, back: true },
        Go { lane_in: 0.0, back: true },
        Face { back: false },
        Validate,
    ]
};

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
    /// test kept inside one `LANE_IN` lane, so the whole routine fits in 10 ft of floor
    /// (`PRINT_PLAN`).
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

    /// The test named `name` (`CALIB_RAMP_FWD` etc.), ignoring case.
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|t| t.name().eq_ignore_ascii_case(name))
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
