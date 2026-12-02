//! Tank drivetrain over two `Motor` sides, and the driver-control stick mapping.

use alloc::rc::Rc;
use core::cell::RefCell;

use crate::config;
use crate::hal::{Encoder, Hal, Motor};
use crate::math;
use crate::pid::Pid;

/// The drive motors, one `Motor` per side. Kept in an `Rc<RefCell<..>>` so the background
/// odometry task can read their encoders (the fallback when there's no vertical tracking wheel)
/// while auton motions hold `&mut Drivetrain` across `.await`s.
///
/// Borrow rule: only borrow inside a plain (non-async) block, never across an `.await`.
/// Both platforms run every task on one thread and only switch at `.await`, so two borrows can
/// never overlap and `borrow_mut()` can't panic. Odometry also uses `try_borrow` as a
/// second safeguard.
pub struct DriveMotors<M: Motor> {
    left: M,
    right: M,
}

/// Distance driven in motor-encoder degrees: the average of both sides.
impl<M: Motor> Encoder for DriveMotors<M> {
    fn position_deg(&self) -> Option<f64> {
        Some((self.left.position_deg()? + self.right.position_deg()?) * 0.5)
    }
}

pub struct Drivetrain<H: Hal> {
    motors: Rc<RefCell<DriveMotors<H::Motor>>>,
    /// Timing for the motions in `motion.rs`.
    pub(crate) clock: H::Clock,
    /// Heading that `straight()` holds, which is the target of the last turn. Holding this
    /// instead of wherever the robot drifted keeps errors from stacking up over an auton.
    pub target_heading: f64,
    pub heading_pid: Pid,
    pub turn_pid: Pid,
    pub drive_pid: Pid,
    curve: StickCurve,
}

impl<H: Hal> Drivetrain<H> {
    pub fn new(left: H::Motor, right: H::Motor, clock: H::Clock) -> Self {
        Self {
            motors: Rc::new(RefCell::new(DriveMotors { left, right })),
            clock,
            target_heading: 0.0,
            heading_pid: Pid::new(config::HEADING_PID),
            turn_pid: Pid::new(config::TURN_PID),
            drive_pid: Pid::new(config::DRIVE_PID),
            curve: StickCurve::new(config::DRIVE_CURVE_T),
        }
    }

    /// Read-only encoder access for odometry. It shares the same motors; nothing is copied.
    pub fn encoders(&self) -> Rc<RefCell<DriveMotors<H::Motor>>> {
        Rc::clone(&self.motors)
    }

    pub fn clock(&self) -> &H::Clock {
        &self.clock
    }

    /// Split arcade from raw stick values (-127..=127). Same output as v1. When saturated, it
    /// multiplies by `12 / max` instead of dividing by `max`, which can differ in the last bit
    /// of the f64. That's far below the 1 mV the motor can resolve.
    pub fn split_arcade(&mut self, forward_raw: i8, turn_raw: i8) {
        let forward = self.curve.get(forward_raw);
        let turn = self.curve.get(turn_raw);

        let left = forward + turn;
        let right = forward - turn;

        // If either side would exceed full power, scale both down so the left/right ratio is
        // kept. Only then do we need a division (one, shared by both sides).
        let max = left.abs().max(right.abs());
        let to_volts = if max > 1.0 { 12.0 / max } else { 12.0 };

        let mut m = self.motors.borrow_mut();
        m.left.set_voltage(left * to_volts);
        m.right.set_voltage(right * to_volts);
    }

    /// Volts, clamped to -12..=12.
    pub fn move_raw(&mut self, left: f64, right: f64) {
        let mut m = self.motors.borrow_mut();
        m.left.set_voltage(left.clamp(-12.0, 12.0));
        m.right.set_voltage(right.clamp(-12.0, 12.0));
    }

    pub fn stop(&mut self) {
        let mut m = self.motors.borrow_mut();
        m.left.brake();
        m.right.brake();
    }

    /// Measured left/right wheel surface speeds in m/s (for the Ramsete wheel loop).
    /// `None` for a side whose motors couldn't be read.
    pub fn wheel_speeds_mps(&self) -> (Option<f64>, Option<f64>) {
        let m = self.motors.borrow();
        let to_mps = |rpm: f64| rpm * config::WHEEL_MPS_PER_MOTOR_RPM;
        (m.left.velocity_rpm().map(to_mps), m.right.velocity_rpm().map(to_mps))
    }

    /// Left and right average motor velocity in rpm at the cartridge output (for CALIB logging).
    pub fn side_velocities_rpm(&self) -> (Option<f64>, Option<f64>) {
        let m = self.motors.borrow();
        (m.left.velocity_rpm(), m.right.velocity_rpm())
    }

    /// Left and right motor positions in motor degrees (for the track-width test).
    pub fn side_positions_deg(&self) -> (Option<f64>, Option<f64>) {
        let m = self.motors.borrow();
        (m.left.position_deg(), m.right.position_deg())
    }

    pub fn resync(&mut self) {
        let mut m = self.motors.borrow_mut();
        m.left.resync();
        m.right.resync();
    }
}

/// `straight()` measures distance with this.
impl<H: Hal> Encoder for Drivetrain<H> {
    fn position_deg(&self) -> Option<f64> {
        self.motors.borrow().position_deg()
    }
}

/// v1's exponential drive curve, precomputed for every possible stick value.
///
/// The controller only ever reports integers -127..=127, and the curve is odd
/// (`f(-x) == -f(x)`), so a 128-entry table covers every input. That turns two `exp()` calls
/// per stick per loop into one array read. Entries are computed with v1's exact formula,
/// so the output is bit-identical.
struct StickCurve([f64; 128]);

impl StickCurve {
    fn new(t: f64) -> Self {
        Self(core::array::from_fn(|i| drive_curve(i as f64 / 127.0, t)))
    }

    fn get(&self, raw: i8) -> f64 {
        // min(127): the SDK never reports -128, but v1 clamped the input, so do the same.
        let magnitude = self.0[usize::from(raw.unsigned_abs().min(127))];
        if raw < 0 { -magnitude } else { magnitude }
    }
}

/// y = (e^(-t/10) + e^((|x|-127)/10) * (1 - e^(-t/10))) * x with x in -127..=127, scaled to -1..=1.
/// Only runs at startup to fill the table.
fn drive_curve(input: f64, t: f64) -> f64 {
    let x = input.clamp(-1.0, 1.0) * 127.0;
    let a = math::exp(-t / 10.0);
    let y = (a + math::exp((x.abs() - 127.0) / 10.0) * (1.0 - a)) * x;
    y / 127.0
}
