//! 2496Z v2 control logic, shared by the robot and the simulator. Module map:
//!
//! - `hal`           the traits hardware comes in through: `Motor`, `Encoder`, `Gyro`, `Clock`,
//!                   `Console`, bundled as `Hal`
//! - `config`        every pure tuning number (geometry, gains, loop timing). Ports,
//!                   directions and gearsets live in the robot crate.
//! - `auton`         `Bot` (drive + odometry + follower), step-list autons, phase tests
//! - `ramsete`       trajectory generation, Ramsete + wheel velocity loop, final corrector
//! - `motion`        v1 straight / turn / swing PID motions
//! - `drive`         drivetrain logic over two `Motor` sides, split-arcade stick mapping
//! - `localization`  `Pose`, `Localizer` (odometry task; MCL plugs in here)
//! - `pid`, `ticker`, `display`, `angle`, `time`, `math`  building blocks
//! - `probe`         optional per-tick data for the simulator's trace (a no-op on the robot)
//!
//! `no_std` + `alloc`: nothing here touches vexide or the host OS, so the exact same code runs on
//! the brain and in the simulator.

#![no_std]

extern crate alloc;
#[cfg(feature = "std")]
extern crate std;

#[cfg(not(any(feature = "std", feature = "libm")))]
compile_error!("v2-core needs the `std` or the `libm` feature for its float functions");

pub mod angle;
pub mod auton;
pub mod autons;
pub mod config;
pub mod display;
pub mod drive;
pub mod hal;
pub mod localization;
pub mod math;
pub mod motion;
pub mod pid;
pub mod probe;
pub mod ramsete;
pub mod ticker;
pub mod time;

pub use time::{Duration, Instant};

#[cfg(test)]
mod tests;
