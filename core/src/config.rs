//! Every pure tuning number: loop timing, geometry, motion limits, controller gains. Values are
//! unchanged from the single-crate `config.rs` (copied 1:1 from v1 where noted there).
//! Ports, motor directions, gearsets and brake modes are hardware facts and live in the robot
//! crate's `config.rs`, which also checks at compile time that it agrees with this file.
//!
//! Everything is `const`, so the compiler folds it straight into the code that uses it.

use core::f64::consts::PI;

use crate::auton::Routine;
use crate::pid::PidConfig;
use crate::time::Duration;

// ---------------------------------------------------------------- timing

/// Every control loop (driver and auton motions) runs on this fixed period.
/// The per-loop PID gains below assume it, so retune them if you change it.
pub const LOOP_PERIOD: Duration = Duration::from_millis(10);
/// `LOOP_PERIOD` in seconds, and its inverse, for the trajectory math.
pub const LOOP_DT: f64 = LOOP_PERIOD.as_secs_f64();
pub const INV_LOOP_DT: f64 = 1.0 / LOOP_DT;

// ---------------------------------------------------------------- autonomous

/// Which routine `autonomous()` runs (on the robot, and by default in the simulator). Options:
/// `TEST_MOVE`, `CALIB_ALL`, `CALIB_RAMP_FWD`, `CALIB_RAMP_REV`, `CALIB_STEP_FWD`,
/// `CALIB_STEP_REV`, `CALIB_ANG_RAMP`, `CALIB_ANG_STEP`, `CALIB_SPIN`. CALIB routines need
/// 10-20 ft of clear floor (see `robot/src/calib.rs`) and are robot-only.
pub const AUTON: Routine = Routine::TEST_MOVE;

// ---------------------------------------------------------------- driver control

/// Exponential stick curve strength (0 = steepest, bigger = closer to linear).
pub const DRIVE_CURVE_T: f64 = 2.8;

// ---------------------------------------------------------------- odometry
//
// Each tracking wheel is optional. `None` for the vertical pod = use the drive motors instead.
// See the table in `localization/mod.rs` for all four setups. The robot crate's
// `VERTICAL_POD_PORT` / `HORIZONTAL_POD_PORT` must be `Some` exactly when these are.

/// One tracking wheel's geometry (a rotation sensor on an unpowered omni).
#[derive(Clone, Copy)]
pub struct PodConfig {
    pub wheel_diameter_in: f64,
    /// Distance from the tracking center in inches. Vertical pod: + = left of center.
    /// Horizontal pod: + = forward of center. Sanity check: spinning in place should leave
    /// x/y near 0. If it drifts, the sign or value is wrong.
    pub offset_in: f64,
}

// Both pods are set, so odometry uses them and not the drive motors.
// PLACEHOLDERS: set wheel size / offset to match the robot. Check:
//   - spin in place: x/y on the controller should stay near 0 (else fix the offsets)
// 2 in for the vertical pod is v1's placeholder value.

/// Forward/backward tracking wheel.
pub const VERTICAL_POD: Option<PodConfig> = Some(PodConfig { wheel_diameter_in: 2.0, offset_in: 0.0 });

/// Sideways tracking wheel.
pub const HORIZONTAL_POD: Option<PodConfig> = Some(PodConfig { wheel_diameter_in: 2.0, offset_in: 0.0 });

/// Drive wheel geometry. Used by the Ramsete wheel velocity loop (and by odometry only in the
/// motor fallback, `VERTICAL_POD = None`).
/// PLACEHOLDERS: rampage-v3's values, not measured on this robot. Measure before tuning.
pub const DRIVE_WHEEL_DIAMETER_IN: f64 = 2.75;
/// Wheel revolutions per motor revolution.
pub const DRIVE_GEAR_RATIO: f64 = 0.75;
/// Effective track width: what the drive behaves like when turning, from
/// `Bot::measure_track_width` (tape-measured 11.25 in; skid-steer scrub makes it act wider).
pub const DRIVE_TRACK_WIDTH_IN: f64 = 12.37;
/// Cartridge free speed in rpm. Must match the robot's `DRIVE_GEARSET` (Blue = 600); the robot
/// crate checks this at compile time.
pub const DRIVE_MOTOR_MAX_RPM: f64 = 600.0;

/// Inches of travel per degree of wheel rotation: pi * d / 360.
pub const fn inches_per_deg(wheel_diameter_in: f64) -> f64 {
    PI * wheel_diameter_in / 360.0
}

/// Precomputed at compile time, so the fallback costs one multiply per tick.
pub const DRIVE_IN_PER_MOTOR_DEG: f64 = inches_per_deg(DRIVE_WHEEL_DIAMETER_IN) * DRIVE_GEAR_RATIO;

// ---------------------------------------------------------------- Ramsete motion
//
// Field positions (move targets, pose) are inches like odometry. Everything dynamic is SI
// (m, m/s, m/s^2, V per m/s), because the Ramsete gains b and zeta are defined in metres.

pub const IN_TO_M: f64 = 0.0254;
/// Half the track width in metres, for wheel speed = v +/- omega * half_track.
pub const HALF_TRACK_M: f64 = DRIVE_TRACK_WIDTH_IN * IN_TO_M * 0.5;
/// Wheel surface speed per motor rpm (motor.velocity() reports rpm at the cartridge output).
pub const WHEEL_MPS_PER_MOTOR_RPM: f64 =
    PI * DRIVE_WHEEL_DIAMETER_IN * IN_TO_M * DRIVE_GEAR_RATIO / 60.0;
/// Theoretical no-load wheel speed at 12 V (~1.65 m/s with the placeholder geometry).
pub const DRIVE_FREE_SPEED_MPS: f64 = DRIVE_MOTOR_MAX_RPM * WHEEL_MPS_PER_MOTOR_RPM;

/// Biggest trajectory, in 10 ms samples (10 s). Allocated once at boot, never per move.
pub const TRAJECTORY_MAX_SAMPLES: usize = 1000;

// Profile limits for a normal move at `speed(1.0)`. `Move::speed(s)` scales v_max.
/// Max path speed. Tight curves are slowed further so neither wheel exceeds this.
pub const PATH_V_MAX: f64 = 0.8 * DRIVE_FREE_SPEED_MPS;
pub const PATH_A_MAX: f64 = 2.5;
/// Time to ramp acceleration up or down (S-curve). 0 = plain trapezoid.
pub const PATH_JERK_TIME_S: f64 = 0.1;
/// Bezier handle length as a fraction of the start-to-end distance. Bigger = wider curves.
pub const PATH_TANGENT_SCALE: f64 = 0.4;

/// WPILib Ramsete gains (b in rad^2/m^2, zeta unitless). The WPILib defaults rarely need changing.
pub const RAMSETE_B: f64 = 2.0;
pub const RAMSETE_ZETA: f64 = 0.7;

// Wheel velocity loop under Ramsete: volts = kS*sign(v) + kV*v + kA*a + kP*(v - measured).
/// Volts to overcome static friction. Measure: the voltage where the robot just starts creeping.
pub const WHEEL_KS: f64 = 0.5;
/// Volts per m/s. Starting estimate from the free speed; real robots usually need a bit more.
pub const WHEEL_KV: f64 = 12.0 / DRIVE_FREE_SPEED_MPS;
/// Volts per m/s^2.
pub const WHEEL_KA: f64 = 1.0;
/// Volts per m/s of wheel speed error.
pub const WHEEL_KP: f64 = 2.0;

// Final corrector (`Move::precise()`): one continuous move-to-pose (boomerang) after the Ramsete
// move. Reuses DRIVE_PID (distance) and TURN_PID (angle); these set tolerance, speed and limits.
pub const CORRECT_POS_TOL_IN: f64 = 1.0;
pub const CORRECT_HEADING_TOL_DEG: f64 = 3.0;
/// Boomerang lead (0..1): the robot aims at a point this fraction of the remaining distance
/// behind the target, along the target heading, so it curves in already facing the right way.
/// 0 = drive straight at the point; bigger = wider approach curve.
pub const CORRECT_LEAD: f64 = 0.5;
/// Aim error above which the robot stops driving and pivots toward its aim point, and the error
/// it pivots down to before driving again. The gap keeps it from flicking between the two.
pub const CORRECT_PIVOT_ABOVE_DEG: f64 = 45.0;
pub const CORRECT_PIVOT_UNTIL_DEG: f64 = 20.0;
/// PID output caps (fraction of 12 V): keeps the mop-up slow and predictable.
pub const CORRECT_DRIVE_SCALE: f64 = 0.4;
pub const CORRECT_TURN_SCALE: f64 = 0.5;
/// Hard limit on the whole correction.
pub const CORRECT_TIMEOUT: Duration = Duration::from_secs(15);
/// Minimum volts while still outside tolerance. Without it the PID output shrinks with the error
/// and stalls against friction short of the target. Set each to the smallest voltage that
/// reliably moves the robot (turn: in place, sides opposite; drive: straight). Too low and the
/// robot stalls short; too high and it chatters at the end.
pub const CORRECT_TURN_MIN_V: f64 = 2.5;
pub const CORRECT_DRIVE_MIN_V: f64 = 1.5;
/// The correction ends early if the error being worked on stops shrinking for this long.
pub const CORRECT_STALL_TIME: Duration = Duration::from_millis(300);

// ---------------------------------------------------------------- PID gains
//
// Gains are per loop, not per second:
//   kp: V per unit of error, ki: V per (error summed each loop),
//   kd: V per (change in error since the last loop), slew: max V change per loop.

/// Heading hold during `straight()`.
pub const HEADING_PID: PidConfig = PidConfig {
    general: (0.3, 0.0, 0.0),
    refined: (0.0, 0.0, 0.0),
    refined_range: 0.0,
    settle_range: 0.0,
    slew: 12.0,
    integral_threshold: 0.0,
    max_integral: 0.0,
    deadband: 0.0,
    settle_ms: 0,
};

/// Point turns and swings (degrees).
pub const TURN_PID: PidConfig = PidConfig {
    general: (0.6, 0.0, 3.73),
    refined: (0.6, 0.0, 3.73),
    refined_range: 3.0,
    settle_range: 1.0,
    slew: 3.0,
    integral_threshold: 5.0,
    max_integral: 100.0,
    deadband: 0.0,
    settle_ms: 150,
};

/// `straight()` (motor-encoder degrees).
pub const DRIVE_PID: PidConfig = PidConfig {
    general: (0.3, 0.0, 3.21),
    refined: (0.05, 0.0, 0.205),
    refined_range: 25.0,
    settle_range: 5.0,
    slew: 2.0,
    integral_threshold: 7.0,
    max_integral: 100.0,
    deadband: 3.0,
    settle_ms: 200,
};
