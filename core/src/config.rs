//! Every pure tuning number: loop timing, geometry, motion limits, controller gains. Values are
//! unchanged from the single-crate `config.rs` (copied 1:1 from v1 where noted there).
//! Ports, motor directions, gearsets and brake modes are hardware facts and live in the robot
//! crate's `config.rs`, which also checks at compile time that it agrees with this file.
//!
//! Everything is `const`, so the compiler folds it straight into the code that uses it.

use core::f64::consts::PI;

use crate::pid::PidConfig;
use crate::time::Duration;
//lebron
// ---------------------------------------------------------------- timing

/// Every control loop (driver and auton motions) runs on this fixed period.
/// The per-loop PID gains below assume it, so retune them if you change it.
pub const LOOP_PERIOD: Duration = Duration::from_millis(10);
/// `LOOP_PERIOD` in seconds, and its inverse, for the trajectory math.
pub const LOOP_DT: f64 = LOOP_PERIOD.as_secs_f64();
pub const INV_LOOP_DT: f64 = 1.0 / LOOP_DT;

// ---------------------------------------------------------------- autonomous

// Which routine `autonomous()` runs is `AUTON` in `autons.rs` (re-exported here).
pub use crate::autons::AUTON;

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
// Wheel diameter 2.0 in: CHECKED on the robot, Dec 4, 2026: TEST_MOVE's end pose by odometry
// matched the tape measure (and the pods read 0.984 of the drive encoders on straights). Offsets
// APPROXIMATED from the turn tests of two CALIB_PRINT runs (Dec 4, 2026; pod travel on IMU angle,
// least squares). The turning centre moves with turn speed, so a spin alone
// gives different numbers (0.10 / 0.19-0.52); see SIM_AUDIT.md section 21.
// Check: spin in place, x/y on the controller should stay near 0.

/// Forward/backward tracking wheel.
pub const VERTICAL_POD: Option<PodConfig> = Some(PodConfig { wheel_diameter_in: 2.0, offset_in: 0.02 });

/// Sideways tracking wheel.
pub const HORIZONTAL_POD: Option<PodConfig> = Some(PodConfig { wheel_diameter_in: 2.0, offset_in: 0.12 });

/// Drive wheel geometry. Used by the Ramsete wheel velocity loop (and by odometry only in the
/// motor fallback, `VERTICAL_POD = None`).
/// MEASURED Dec 4, 2026: 2.75 in wheels. The 0.75 ratio is checked by the encoders: tracking
/// wheel / drive-encoder travel over CALIB_PRINT's straight tests is 0.984 with these numbers.
pub const DRIVE_WHEEL_DIAMETER_IN: f64 = 2.75;
/// Wheel revolutions per motor revolution.
pub const DRIVE_GEAR_RATIO: f64 = 0.75;
/// Effective track width: what the drive behaves like when turning (tape-measured 11.25 in;
/// skid-steer scrub makes it act wider). MEASURED: CALIB_SPIN in CALIB_PRINT, Dec 4, 2026 (12.32 in
/// both complete runs; sim/calib_runs/2026-12-04c_calib_print.txt, SIM_AUDIT.md section 20).
pub const DRIVE_TRACK_WIDTH_IN: f64 = 12.32;
/// Tape-measured track width (centre of left wheels to centre of right wheels). Only used to
/// compare with the effective width CALIB_PRINT measures.
pub const DRIVE_TRACK_WIDTH_TAPE_IN: f64 = 11.25;
/// Set to `true` once `DRIVE_WHEEL_DIAMETER_IN` and `DRIVE_GEAR_RATIO` have been measured on
/// the robot (CALIB_PRINT's summary flags them as placeholders until then).
pub const DRIVE_GEOMETRY_MEASURED: bool = true;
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
/// Theoretical no-load wheel speed at 12 V (~1.65 m/s).
pub const DRIVE_FREE_SPEED_MPS: f64 = DRIVE_MOTOR_MAX_RPM * WHEEL_MPS_PER_MOTOR_RPM;

/// Biggest trajectory, in 10 ms samples (10 s). Allocated once at boot, never per move.
pub const TRAJECTORY_MAX_SAMPLES: usize = 1000;

// Profile limits for a normal move at `speed(1.0)`. `Move::speed(s)` scales v_max.
/// Max path speed. Tight curves are slowed further so neither wheel exceeds this.
pub const PATH_V_MAX: f64 = 0.8 * DRIVE_FREE_SPEED_MPS;
pub const PATH_A_MAX: f64 = 2.5;
/// Volts the feedforward may plan to use on the busier wheel. The rest of the 12 V is headroom
/// for Ramsete and the wheel P loop to correct with. Each trajectory is slowed (whole move) so
/// the feedforward model (`WHEEL_K*`, `TURN_K*`) needs at most this at the tightest point of
/// the path. Without it the profile can ask for the drive's whole 12 V top speed, and then
/// there's nothing left to correct with.
pub const PATH_VOLTS: f64 = 10.0;
/// Time to ramp acceleration up or down (S-curve). 0 = plain trapezoid.
pub const PATH_JERK_TIME_S: f64 = 0.1;
/// Bezier handle length as a fraction of the start-to-end distance. Bigger = wider curves.
pub const PATH_TANGENT_SCALE: f64 = 0.4;

/// Reference pacing. The reference normally advances one 10 ms sample per tick. If the robot
/// falls behind it along the path by more than `FOLLOW_LAG_START_IN`, the reference slows down,
/// and it waits completely at `FOLLOW_LAG_STOP_IN` until the robot catches up. Without this the
/// reference runs to the end on the clock and the move finishes wherever the robot has got to,
/// with Ramsete's gain already near 0 (it scales with the reference speed, which is 0 at the end).
pub const FOLLOW_LAG_START_IN: f64 = 0.5;
pub const FOLLOW_LAG_STOP_IN: f64 = 2.0;
/// Most the reference may be held back, as a fraction of the trajectory's own duration. After
/// that it runs on the clock again, so a robot that's blocked can't hang the auton.
pub const FOLLOW_MAX_HOLD: f64 = 1.0;

/// WPILib Ramsete gains (b in rad^2/m^2, zeta unitless). The WPILib defaults rarely need changing.
pub const RAMSETE_B: f64 = 2.0;
pub const RAMSETE_ZETA: f64 = 0.7;
/// Floor on Ramsete's gain k = 2*zeta*sqrt(omega^2 + b*v^2), in 1/s. WPILib's k goes to 0 as
/// the reference slows to its stop, so the last stretch of every move has no along-track or
/// heading feedback, and a robot a little behind just stops short. With the floor it keeps
/// closing the gap at this rate. 2.0 is about the k of a 1 m/s cruise with the gains above,
/// so it doesn't make the controller any stiffer than it already is while moving.
pub const RAMSETE_K_MIN: f64 = 2.0;

// Drive feedforward + wheel velocity loop under Ramsete. Split into a linear and an angular
// part, which is how CALIB measures the drive (CALIB_RAMP_* / CALIB_STEP_* vs CALIB_ANG_*) and
// how the simulator models it:
//   V_lin = kS*sgn(v)         + kV*v         + kA*a           (path speed, m/s)
//   V_ang = kS_ang*sgn(omega) + kV_ang*omega + kA_ang*alpha   (turn rate, rad/s clockwise)
//   left  = V_lin + V_ang + kP*(left wheel speed error)
//   right = V_lin - V_ang + kP*(right wheel speed error)
// A skid-steer drive needs its own angular numbers: turning scrubs the wheels sideways, so it
// takes more volts (and a separate static-friction kick) than two independent wheels would.
// With a per-wheel-only model the two kS terms cancel whenever both wheels drive forward, so a
// curve gets no static-friction help at all and the robot drives straight until a big heading
// error builds up (SIM_AUDIT.md, Ramsete diagnosis).

// MEASURED with CALIB_PRINT, Dec 4, 2026, third run (sim/calib_runs/2026-12-04c_calib_print.txt,
// SIM_AUDIT.md section 20). kV/kA are in m/s with the measured wheel geometry above.

/// Linear kS: volts to overcome friction driving straight (ramp fit, R^2 0.997, all four
/// ramps; forward and reverse need the same within 0.06 V).
pub const WHEEL_KS: f64 = 1.279;
/// Linear kV, volts per m/s.
pub const WHEEL_KV: f64 = 6.265;
/// Linear kA, volts per m/s^2, given DRIVE_LAG_S (a lag and kA can't be told apart from a run:
/// the fit trades one for the other). Matched to the 7 V steps' travel at 1 s and 2 s, t63
/// 0.22 s and 3.66 m/s^2 peak (the sim with these numbers reproduces all four).
pub const WHEEL_KA: f64 = 1.28;
/// Angular kS, volts (per side, sides opposite) to start the robot turning (angular ramp
/// fit, R^2 0.963). Higher than the linear kS: turning scrubs the wheels sideways.
pub const TURN_KS: f64 = 2.21;
/// Below this commanded turn rate (rad/s) the angular kS is scaled down linearly, so tiny
/// heading corrections on a straight line don't flick +/- kS every tick.
pub const TURN_KS_RAMP_RADPS: f64 = 0.1;
/// Angular kV, volts per rad/s.
pub const TURN_KV: f64 = 1.038;
/// Angular kA, volts per rad/s^2, given DRIVE_LAG_S (matched to CALIB_ANG_STEP's t63 0.21 s,
/// the same in both complete runs).
pub const TURN_KA: f64 = 0.20;
/// Volts per m/s of wheel speed error.
pub const WHEEL_KP: f64 = 2.0;
/// Motor response lag (s): how long the applied voltage trails the command (first-order time
/// constant). The feedforward is taken this far ahead on the reference so the volts arrive on
/// time; uncorrected, a lag of tau overshoots every stop by about v*tau. ASSUMED 0.01: a run
/// can't measure it separately from kA (CALIB_PRINT fits kA given this value).
pub const DRIVE_LAG_S: f64 = 0.01;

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
/// The correction ends early (`Stalled`) if the robot hasn't moved at all for this long (stuck
/// against something, or the output is below static friction)...
pub const CORRECT_STALL_TIME: Duration = Duration::from_millis(300);
/// ...or if the error being worked on hasn't reached a new low for this long (not converging,
/// e.g. chattering around the target). This has to be longer than it takes momentum from the
/// previous phase to die out: right after a phase change (or after the Ramsete move hands
/// over at speed) the error can grow for a few hundred ms while the correction is working.
pub const CORRECT_NO_PROGRESS_TIME: Duration = Duration::from_millis(1000);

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
