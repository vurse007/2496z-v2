//! Robot hardware: ports, directions, gearsets, brake modes, mechanism voltages and the lift
//! PID. Values are copied 1:1 from v1. Pure tuning numbers (geometry, drive/turn/Ramsete gains,
//! loop timing) live in `v2_core::config` and are re-exported here.
//!
//! Everything is `const`, so the compiler folds it straight into the code that
//! uses it. There's nothing to compute or look up at runtime.

use std::time::Duration;

use vexide::prelude::{Direction, Gearset};
use vexide::smart::motor::BrakeMode;

pub use v2_core::config::*;
use v2_core::config as core_config;
use v2_core::pid::PidConfig;

use Direction::{Forward, Reverse};

/// `(smart port, direction)`. Reverse flips that one motor.
pub type MotorPort = (u8, Direction);

// `AUTON` (which routine `autonomous()` runs) is in `v2_core::config`, re-exported above, so the
// simulator runs the same one by default.

// ---------------------------------------------------------------- drivetrain

pub const DRIVE_LEFT: [MotorPort; 3] = [(4, Reverse), (10, Reverse), (21, Reverse)];
pub const DRIVE_RIGHT: [MotorPort; 3] = [(3, Forward), (14, Forward), (20, Forward)];
pub const DRIVE_GEARSET: Gearset = Gearset::Blue;
/// What `Drivetrain::stop()` does at the end of every auton motion.
pub const DRIVE_BRAKE: BrakeMode = BrakeMode::Coast;

// ---------------------------------------------------------------- sensors

pub const IMU_PORT: u8 = 2;

// ---------------------------------------------------------------- controller screen

/// How often the pose readout writes a line. The controller only takes one write per ~50 ms
/// anyway, and the readout alternates lines 2 and 3, so each line refreshes every 100 ms.
pub const TELEMETRY_PERIOD: Duration = Duration::from_millis(50);

// ---------------------------------------------------------------- odometry
//
// Tracking-wheel ports. Wheel size and offset are geometry, in `v2_core::config::VERTICAL_POD` /
// `HORIZONTAL_POD`; a port here must be `Some` exactly when its geometry there is (checked below).
// PLACEHOLDERS: set port / direction to match the robot. Check:
//   - push straight forward: the vertical pod reads positive (else flip direction)
//   - push straight right:   the horizontal pod reads positive (else flip direction)
// Port 5 / Forward for the vertical pod were v1's placeholder values. Port 9 is just a free port.

/// Forward/backward tracking wheel: `(port, direction)`. Direction must make forward travel read
/// positive.
pub const VERTICAL_POD_PORT: Option<(u8, Direction)> = Some((9, Forward));
/// Sideways tracking wheel: `(port, direction)`. Direction must make rightward travel read
/// positive.
pub const HORIZONTAL_POD_PORT: Option<(u8, Direction)> = Some((7, Forward));

const _: () = assert!(
    VERTICAL_POD_PORT.is_some() == core_config::VERTICAL_POD.is_some()
        && HORIZONTAL_POD_PORT.is_some() == core_config::HORIZONTAL_POD.is_some(),
    "pod ports in robot/src/config.rs and pod geometry in core/src/config.rs disagree"
);
const _: () = assert!(
    DRIVE_GEARSET.max_rpm() == core_config::DRIVE_MOTOR_MAX_RPM,
    "DRIVE_GEARSET doesn't match v2_core::config::DRIVE_MOTOR_MAX_RPM"
);

// ---------------------------------------------------------------- lift

pub const LIFT_MOTORS: [MotorPort; 2] = [(13, Forward), (1, Forward)];
pub const LIFT_GEARSET: Gearset = Gearset::Green;
pub const LIFT_BRAKE: BrakeMode = BrakeMode::Coast;
/// Lift angle sensor. Direction must make "lift up" read positive.
pub const LIFT_ROTATION_PORT: u8 = 8;
pub const LIFT_ROTATION_DIR: Direction = Reverse;
/// Constant volts added to the lift PID output to fight gravity (feedforward).
pub const LIFT_KG: f64 = 0.0;

// ---------------------------------------------------------------- claw / toggles / pneumatics

pub const CLAW: [MotorPort; 1] = [(11, Forward)];
pub const CLAW_GEARSET: Gearset = Gearset::Blue;
pub const CLAW_BRAKE: BrakeMode = BrakeMode::Coast;

pub const TOGGLE_MOTORS: [MotorPort; 2] = [(6, Forward), (16, Reverse)];
pub const TOGGLE_GEARSET: Gearset = Gearset::Green;
pub const TOGGLE_BRAKE: BrakeMode = BrakeMode::Coast;

/// Three-wire ports: 1 = A ... 8 = H.
pub const FLIPPER_ADI_PORT: u8 = 1; // A
pub const PARK_ADI_PORT: u8 = 8; // H

// ---------------------------------------------------------------- driver control voltages
//
// Bindings (see `Robot::driver`):
//   left stick Y / right stick X  split arcade
//   L1                            lift up
//   L2                            lift down
//   R1                            claw open + lift down (slower)
//   R2                            claw close
//   Y (hold)                      toggles
//   D-pad left (press)            flipper piston toggle
//   D-pad right (press)           park piston toggle

#[expect(dead_code, reason = "driver control is commented out while calibrating (robot.rs)")]
pub const LIFT_UP_V: f64 = 12.0;
#[expect(dead_code, reason = "driver control is commented out while calibrating (robot.rs)")]
pub const LIFT_DOWN_V: f64 = -6.0;
/// Lift voltage while R1 is held. R1 overrides L1/L2 for the lift, like in v1.
#[expect(dead_code, reason = "documented as the R1 lift voltage, but `Robot::driver` has never used it (see SIM_AUDIT.md)")]
pub const LIFT_DOWN_WITH_CLAW_V: f64 = -7.0;
#[expect(dead_code, reason = "driver control is commented out while calibrating (robot.rs)")]
pub const CLAW_OPEN_V: f64 = 12.0;
#[expect(dead_code, reason = "driver control is commented out while calibrating (robot.rs)")]
pub const CLAW_CLOSE_V: f64 = -7.0;
#[expect(dead_code, reason = "driver control is commented out while calibrating (robot.rs)")]
pub const TOGGLES_V: f64 = 12.0;

// ---------------------------------------------------------------- PID gains
//
// Gains are per loop, not per second (see `v2_core::config` for the drive/turn/heading PIDs):
//   kp: V per unit of error, ki: V per (error summed each loop),
//   kd: V per (change in error since the last loop), slew: max V change per loop.

/// Lift position (rotation-sensor degrees).
pub const LIFT_PID: PidConfig = PidConfig {
    general: (0.2, 0.0, 0.0),
    refined: (0.2, 0.0, 0.0),
    refined_range: 0.0,
    settle_range: 2.0,
    slew: 12.0,
    integral_threshold: 0.0,
    max_integral: 0.0,
    deadband: 0.0,
    settle_ms: 200,
};
