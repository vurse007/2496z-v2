//! The hardware abstraction: everything `core` needs from the outside world. The robot crate
//! implements these with vexide devices; the sim implements them with physics. Nothing in
//! `core` knows which one it is talking to.

use core::cell::RefCell;
use core::fmt;
use core::future::Future;

use crate::probe::Probe;
use crate::time::{Duration, Instant};

/// Anything that measures accumulated rotation in degrees: motor encoders, tracking wheels,
/// the lift sensor, the drivetrain as a whole. `None` means unplugged or unreadable.
pub trait Encoder {
    fn position_deg(&self) -> Option<f64>;
}

/// Shared encoders (the drive motors) are read through a `RefCell`. `try_borrow` means a read
/// that somehow collided with a write just counts as "unreadable this tick". Odometry then
/// picks up the full distance on the next tick, so nothing is lost and nothing can panic.
impl<T: Encoder> Encoder for RefCell<T> {
    fn position_deg(&self) -> Option<f64> {
        self.try_borrow().ok()?.position_deg()
    }
}

/// One side of the drive: a motor (or a group of motors driven as one). Its `Encoder`
/// position is motor degrees at the cartridge output.
pub trait Motor: Encoder {
    /// Volts, -12..=12. Callers clamp.
    fn set_voltage(&mut self, volts: f64);
    /// Stop with the configured brake mode.
    fn brake(&mut self);
    /// Speed in rpm at the cartridge output (the motor's own filtered estimate).
    fn velocity_rpm(&self) -> Option<f64>;
    /// Make the next command go out even if it looks unchanged (e.g. after a disable).
    fn resync(&mut self);
}

/// The IMU. All angles clockwise positive.
pub trait Gyro {
    /// Compass heading in degrees, 0..360, or `None` if unplugged or calibrating.
    fn heading_deg(&self) -> Option<f64>;
    /// Continuous rotation in degrees (doesn't wrap at 360).
    fn rotation_deg(&self) -> Option<f64>;
    /// Z-axis gyro rate in degrees per second, exactly as the sensor reports it.
    fn rate_z_dps(&self) -> Option<f64>;
}

/// Monotonic time and sleeping. On the robot this is vexide's timer and executor; in the sim
/// it's simulated time, and sleeping is what lets the physics advance.
pub trait Clock: Clone + 'static {
    fn now(&self) -> Instant;
    fn sleep_until(&self, deadline: Instant) -> impl Future<Output = ()>;
    fn sleep(&self, d: Duration) -> impl Future<Output = ()> {
        self.sleep_until(self.now() + d)
    }
}

/// The controller screen and the program's log output.
pub trait Console: Clone + 'static {
    /// Best-effort write of one formatted line (1-3) at column 1. Returns `false` if the screen
    /// was busy or offline. Never waits.
    fn write_line(&self, line: u8, text: fmt::Arguments) -> bool;
    /// `false` when the controller is offline.
    fn is_connected(&self) -> bool;
    /// One line of log output (`println!` on the robot).
    fn log(&self, text: fmt::Arguments);
    /// Stop the background pose readout from overwriting the screen until the next autonomous.
    fn pause_readout(&self);
    /// Per-tick data for the simulator's trace. Does nothing unless overridden; the robot
    /// doesn't, so the compiler removes the calls.
    #[inline(always)]
    fn probe(&self, _probe: &Probe) {}
}

/// One platform's set of devices. The drivetrain, odometry and autons are generic over this.
pub trait Hal: 'static {
    type Clock: Clock;
    /// One side of the drivetrain.
    type Motor: Motor + 'static;
    type Gyro: Gyro + 'static;
    /// A tracking wheel.
    type Encoder: Encoder + 'static;
    type Console: Console;
}
