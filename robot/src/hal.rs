//! The robot's implementations of the `v2_core::hal` traits: vexide devices and timers.
//! Everything here is a thin forward to the same vexide call the code made before the
//! workspace split.

use std::fmt;
use std::sync::LazyLock;

use vex_sdk::V5_ControllerId;
use vexide::controller::{ControllerConnection, ControllerId};
use vexide::prelude::{InertialSensor, RotationSensor};

use v2_core::hal::{Clock, Console, Encoder, Gyro, Hal};
use v2_core::time::{Duration, Instant};

use crate::display::write_line;
use crate::motor_group::MotorGroup;
use crate::telemetry;

/// The brain.
pub struct Vex;

impl Hal for Vex {
    type Clock = VexClock;
    type Motor = MotorGroup<3>;
    type Gyro = Imu;
    type Encoder = Rotation;
    type Console = ControllerConsole;
}

// ---------------------------------------------------------------- clock

/// `v2_core::time::Instant` is time since this fixed point, taken the first time anything asks.
/// Converting back adds the same point, so `std` and core instants round-trip exactly and the
/// timers fire exactly when vexide's own `sleep_until` would have.
static EPOCH: LazyLock<std::time::Instant> = LazyLock::new(std::time::Instant::now);

fn to_std(t: Instant) -> std::time::Instant {
    *EPOCH + t.since_epoch()
}

/// vexide's timer and executor.
#[derive(Clone, Copy)]
pub struct VexClock;

impl Clock for VexClock {
    fn now(&self) -> Instant {
        let epoch = *EPOCH; // first use sets the epoch before `now` is read, never after
        Instant::from_epoch(std::time::Instant::now().duration_since(epoch))
    }

    fn sleep_until(&self, deadline: Instant) -> impl Future<Output = ()> {
        vexide::time::sleep_until(to_std(deadline))
    }

    fn sleep(&self, d: Duration) -> impl Future<Output = ()> {
        vexide::time::sleep(d)
    }
}

// ---------------------------------------------------------------- sensors

/// Tracking wheel.
pub struct Rotation(pub RotationSensor);

impl Encoder for Rotation {
    // position() keeps counting past 360 (angle() would wrap), so errors never jump.
    fn position_deg(&self) -> Option<f64> {
        self.0.position().ok().map(|a| a.as_degrees())
    }
}

pub struct Imu(pub InertialSensor);

impl Gyro for Imu {
    fn heading_deg(&self) -> Option<f64> {
        self.0.heading().ok().map(|a| a.as_degrees())
    }

    fn rotation_deg(&self) -> Option<f64> {
        self.0.rotation().ok().map(|a| a.as_degrees())
    }

    fn rate_z_dps(&self) -> Option<f64> {
        self.0.gyro_rate().ok().map(|r| r.z)
    }
}

// ---------------------------------------------------------------- controller screen + log

/// The primary controller's screen, and `println!` for log lines.
#[derive(Clone, Copy)]
pub struct ControllerConsole(pub ControllerId);

impl Console for ControllerConsole {
    fn write_line(&self, line: u8, text: fmt::Arguments) -> bool {
        write_line(self.0, line, text)
    }

    /// Same SDK call as `Controller::connection()`.
    fn is_connected(&self) -> bool {
        let id = V5_ControllerId::from(self.0);
        ControllerConnection::from(unsafe { vex_sdk::vexControllerConnectionStatusGet(id) })
            != ControllerConnection::Offline
    }

    fn log(&self, text: fmt::Arguments) {
        println!("{text}");
    }

    fn pause_readout(&self) {
        telemetry::pause();
    }
}
