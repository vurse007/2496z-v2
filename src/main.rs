//! 2496Z v2. Module map:
//!
//! - `config`        every port, direction, gearset, voltage, and PID gain
//! - `robot`         `Robot` struct, driver-control loop, competition dispatch
//! - `auton`         step-list autons (move / action / wait) + on-robot phase tests
//! - `ramsete`       trajectory generation, Ramsete + wheel velocity loop, final corrector
//! - `motion`        v1 straight / turn / swing PID motions
//! - `drive`, `lift` subsystems
//! - `motor_group`   fixed-size motor groups with write-on-change
//! - `localization`  `Pose`, `Encoder`, `Localizer` (odometry + MCL plug in here)
//! - `telemetry`     background pose readout on the controller
//! - `pid`, `ticker`, `display`, `angle`  control building blocks

mod angle;
mod auton;
mod config;
mod display;
mod drive;
mod lift;
mod localization;
#[expect(dead_code, reason = "auton motion stack; used again once autons come back")]
mod motion;
mod motor_group;
mod pid;
mod ramsete;
mod robot;
mod telemetry;
mod ticker;

use vexide::peripherals::DynamicPeripherals;
use vexide::prelude::*;

use robot::Robot;

#[vexide::main]
async fn main(peripherals: Peripherals) {
    let mut peripherals = DynamicPeripherals::new(peripherals);
    let robot = Robot::new(&mut peripherals).await;
    robot.compete().await;
}
