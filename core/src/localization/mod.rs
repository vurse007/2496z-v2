//! Where the robot is: IMU heading plus tracking-wheel odometry.
//!
//! The localization sensors (IMU, tracking wheels) live in a `Tracker` that a background task
//! owns and updates every 10 ms, no matter what auton or driver code is doing (sleeps, lift
//! moves, controller waits). It doesn't own the drive motors. When there's no vertical
//! tracking wheel, it reads them through a shared `Encoder` handle (see `drive::DriveMotors`).
//! `Localizer` is the handle the rest of the code uses to read heading/pose or reset.
//!
//! Wheel setups (each axis is picked independently in `config.rs`):
//!
//! | vertical pod | horizontal pod | rampage-v3 name | forward from        | sideways from |
//! |--------------|----------------|-----------------|---------------------|---------------|
//! | yes          | yes            | DUAL            | vertical pod        | horizontal pod|
//! | yes          | no             | VERT            | vertical pod        | none (0)      |
//! | no           | yes            | HORIZ           | drive motors        | horizontal pod|
//! | no           | no             | (not in v3)     | drive motors        | none (0)      |
//!
//! **Update rate:** a fixed 10 ms `Ticker` grid in `Localizer::task()`, which the platform
//! spawns once at boot (vexide task on the robot, the sim's executor in the sim). The loop
//! itself never allocates.
//!
//! **MCL plugs in here.** Each tick, `odom.update()` produces the robot-frame step
//! (`local_x`, `local_y`, `d_theta` in `odom.rs`). That's the motion model input. Add a
//! fixed-size particle array to `Tracker` (no heap), apply that step plus noise to each
//! particle in `Tracker::update()`, weight the particles with distance-sensor readings, and
//! have `pose()` return the weighted estimate. It already runs in the background task, so
//! callers keep using `Localizer::pose()` unchanged.

mod odom;

use alloc::rc::Rc;
use core::cell::RefCell;

use crate::config::{self, LOOP_PERIOD, PodConfig};
use crate::hal::{Encoder, Gyro, Hal};
use crate::ticker::Ticker;
pub use odom::{Odometry, Reading};

/// Field-relative robot pose: x, y in inches; theta in radians, 0 = +Y, clockwise positive,
/// wrapped to [-pi, pi). The same frame as rampage-v3, so its mtp/chase math ports directly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub theta: f64,
}

impl Pose {
    pub const ORIGIN: Self = Self { x: 0.0, y: 0.0, theta: 0.0 };
}

/// Unprocessed sensor readings for logging (CALIB). `None` = no sensor or unreadable.
pub struct RawSensors {
    /// Tracking wheel rotation in sensor degrees (no wheel-size conversion).
    pub vertical_deg: Option<f64>,
    pub horizontal_deg: Option<f64>,
    /// IMU rotation in degrees, clockwise positive, continuous (doesn't wrap at 360).
    pub imu_rotation_deg: Option<f64>,
    /// IMU z-axis gyro rate in degrees per second, exactly as the sensor reports it.
    pub imu_rate_z_dps: Option<f64>,
}

/// A tracking wheel: its encoder + precomputed inches-per-degree.
pub struct TrackingWheel<E: Encoder> {
    sensor: E,
    inches_per_deg: f64,
}

impl<E: Encoder> TrackingWheel<E> {
    /// `sensor` must already be set up so forward (vertical pod) / rightward (horizontal pod)
    /// travel reads positive.
    pub fn new(sensor: E, cfg: PodConfig) -> Self {
        Self { sensor, inches_per_deg: config::inches_per_deg(cfg.wheel_diameter_in) }
    }

    fn inches(&self) -> Option<f64> {
        Some(self.sensor.position_deg()? * self.inches_per_deg)
    }
}

/// Everything the background odometry task owns.
struct Tracker<H: Hal> {
    imu: H::Gyro,
    vertical: Option<TrackingWheel<H::Encoder>>,
    horizontal: Option<TrackingWheel<H::Encoder>>,
    /// Drive-motor encoders. Only read when there's no vertical pod.
    drive: Rc<dyn Encoder>,
    odom: Odometry,
}

impl<H: Hal> Tracker<H> {
    /// Raw IMU compass heading in degrees, 0..360, or `None` if unplugged/calibrating.
    fn heading_deg(&self) -> Option<f64> {
        self.imu.heading_deg()
    }

    fn update(&mut self) {
        let reading = self.read();
        self.odom.update(&reading);
    }

    fn reset(&mut self, pose: Pose) {
        let reading = self.read();
        self.odom.reset(pose, &reading);
    }

    fn read(&self) -> Reading {
        let vertical_in = match &self.vertical {
            Some(wheel) => wheel.inches(),
            None => self.drive.position_deg().map(|deg| deg * config::DRIVE_IN_PER_MOTOR_DEG),
        };
        Reading {
            vertical_in,
            horizontal_in: self.horizontal.as_ref().and_then(TrackingWheel::inches),
            imu_heading_deg: self.heading_deg(),
        }
    }
}

/// Handle to the running odometry. Cloning it is cheap (an `Rc` clone), and each clone sees
/// the same pose. Every method borrows the tracker briefly and never across
/// an `.await`, so it can't collide with the background task (see `drive::DriveMotors`).
pub struct Localizer<H: Hal> {
    tracker: Rc<RefCell<Tracker<H>>>,
}

impl<H: Hal> Clone for Localizer<H> {
    fn clone(&self) -> Self {
        Self { tracker: Rc::clone(&self.tracker) }
    }
}

impl<H: Hal> Localizer<H> {
    /// Build odometry from a ready IMU (already calibrated) and the tracking wheels the config
    /// asks for, and set the pose to the origin. `drive` is the drive-motor encoder, used only
    /// as the fallback when there's no vertical tracking wheel. Spawn `task()` next.
    pub fn new(
        imu: H::Gyro,
        vertical: Option<TrackingWheel<H::Encoder>>,
        horizontal: Option<TrackingWheel<H::Encoder>>,
        drive: Rc<dyn Encoder>,
    ) -> Self {
        // A missing wheel (or the motor fallback, which measures the track center) has no
        // offset to correct for.
        let offset = |cfg: Option<PodConfig>| cfg.map_or(0.0, |c| c.offset_in);
        let odom = Odometry::new(offset(config::VERTICAL_POD), offset(config::HORIZONTAL_POD));

        let mut tracker = Tracker::<H> { imu, vertical, horizontal, drive, odom };
        tracker.reset(Pose::ORIGIN); // baseline the encoders; autons set their own start pose
        Self { tracker: Rc::new(RefCell::new(tracker)) }
    }

    /// The background task: one odometry step every 10 ms, forever (all competition modes,
    /// including disabled, so the pose survives the robot being pushed between modes).
    pub fn task(&self, clock: H::Clock) -> impl core::future::Future<Output = ()> + 'static {
        let tracker = Rc::clone(&self.tracker);
        async move {
            let mut ticker = Ticker::new(&clock, LOOP_PERIOD);
            loop {
                tracker.borrow_mut().update(); // borrow ends here, before the await
                ticker.tick().await;
            }
        }
    }

    /// Raw IMU compass heading in degrees, 0..360, or `None` if unplugged/calibrating.
    /// The v1 turn/straight motions use this directly, so their behavior is unchanged
    /// regardless of any odometry `reset()`.
    pub fn heading_deg(&self) -> Option<f64> {
        self.tracker.borrow().heading_deg()
    }

    /// Current best pose estimate. MCL replaces what this returns; callers don't change.
    pub fn pose(&self) -> Pose {
        self.tracker.borrow().odom.pose()
    }

    /// Raw tracking-wheel and IMU readings, untouched by odometry (for CALIB logging).
    pub fn raw(&self) -> RawSensors {
        let t = self.tracker.borrow();
        RawSensors {
            vertical_deg: t.vertical.as_ref().and_then(|w| w.sensor.position_deg()),
            horizontal_deg: t.horizontal.as_ref().and_then(|w| w.sensor.position_deg()),
            imu_rotation_deg: t.imu.rotation_deg(),
            imu_rate_z_dps: t.imu.rate_z_dps(),
        }
    }

    /// Set the pose, e.g. the starting position of an auton. Heading is matched by storing an
    /// IMU offset, so the IMU itself is never re-zeroed.
    pub fn reset(&self, pose: Pose) {
        self.tracker.borrow_mut().reset(pose);
    }
}

#[cfg(test)]
mod tests;
