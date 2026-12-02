//! 2496Z v2, the robot binary. All control logic (odometry, Ramsete, PID motions, autons) is in
//! the `v2-core` crate; this crate owns the hardware. Module map:
//!
//! - `config`        every port, direction, gearset and mechanism voltage (+ core's tuning numbers)
//! - `hal`           vexide implementations of core's `Motor` / `Encoder` / `Gyro` / `Clock` /
//!                   `Console` traits
//! - `robot`         `Robot` struct, driver-control loop, competition dispatch
//! - `odometry`      IMU + tracking-wheel bring-up, spawns core's odometry task
//! - `calib`         CALIB drivetrain logging routines (SD card)
//! - `lift`          lift subsystem
//! - `motor_group`   fixed-size motor groups with write-on-change
//! - `telemetry`     background pose readout on the controller
//! - `display`       allocation-free controller text

mod calib;
mod config;
mod display;
mod hal;
mod lift;
mod motor_group;
mod odometry;
mod robot;
mod telemetry;

use vexide::peripherals::DynamicPeripherals;
use vexide::prelude::*;

use robot::Robot;

#[vexide::main]
async fn main(peripherals: Peripherals) {
    let mut peripherals = DynamicPeripherals::new(peripherals);
    let robot = Robot::new(&mut peripherals).await;
    robot.compete().await;
}
