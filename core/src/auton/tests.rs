//! On-robot tests, one per phase, run in order while tuning. To run one, call it from
//! `autonomous()` in the robot's `robot.rs`, e.g.
//! `run_steps(self, Pose::ORIGIN, tests::phase_2()).await`.
//! Every test starts at pose (0, 0, 0 deg): place the robot on a mark facing "forward" (+Y),
//! with about 5 ft clear in front and 4 ft to the right.
//!
//! Results print over `cargo v5 terminal`, one line per move: duration and final error.
//!
//! The step lists are functions only because a `const` can't be generic over the auton context
//! `A`; each returns the same `'static` list every time.

use core::fmt;

use super::{Auton, Bot, Step};
use crate::config::{DRIVE_IN_PER_MOTOR_DEG, DRIVE_TRACK_WIDTH_IN, LOOP_PERIOD};
use crate::hal::{Clock, Console, Hal};
use crate::ramsete::{Move, MoveReport};
use crate::ticker::Ticker;
use crate::time::Duration;

/// 36 in straight at half speed, feedforward + wheel loop only (no Ramsete correction).
/// Checks the profile and the kS/kV/kA/kP values: it should land close to (0, 36).
pub fn phase_1<A: Auton>() -> &'static [Step<A>] {
    const { &[Step::Move(Move::to(0.0, 36.0, 0.0).speed(0.5).open_loop())] }
}

/// Curve out to (24, 36) facing +X, pause, then reverse back to the start.
pub fn phase_2<A: Auton>() -> &'static [Step<A>] {
    const {
        &[
            Step::Move(Move::to(24.0, 36.0, 90.0)),
            Step::Wait(Duration::from_millis(500)),
            Step::Move(Move::to(0.0, 0.0, 0.0).reverse()),
        ]
    }
}

/// Same as phase 2, with the corrector on both moves: each should end within 1 in / 3 deg.
pub fn phase_3<A: Auton>() -> &'static [Step<A>] {
    const {
        &[
            Step::Move(Move::to(24.0, 36.0, 90.0).precise()),
            Step::Wait(Duration::from_millis(500)),
            Step::Move(Move::to(0.0, 0.0, 0.0).reverse().precise()),
        ]
    }
}

/// Three chained moves with an instant action in the middle (no stop until the last one),
/// then a separate stop-and-go move.
pub fn phase_4<A: Auton>() -> &'static [Step<A>] {
    const {
        &[
            Step::Move(Move::to(0.0, 24.0, 0.0)),
            Step::Do(mark::<A>),
            Step::Move(Move::to(24.0, 48.0, 90.0)),
            Step::Move(Move::to(40.0, 48.0, 90.0).stop()),
            Step::Move(Move::to(48.0, 48.0, 90.0).precise()),
        ]
    }
}

/// 48 in straight ahead at full speed, Ramsete on, no corrector. Added for the simulator's
/// straight-line check; also runnable on the robot.
pub fn straight_48<A: Auton>() -> &'static [Step<A>] {
    const { &[Step::Move(Move::to(0.0, 48.0, 0.0))] }
}

/// Stand-in action for the chaining test. It should print without the robot slowing down.
fn mark<A: Auton>(a: &mut A) {
    a.bot().console.log(format_args!("  action ran mid-chain"));
}

impl<H: Hal> Bot<H> {
    /// Effective track width test. Put the robot somewhere it can spin freely, then call this
    /// from `autonomous()`. It spins in place clockwise, then counter-clockwise, and compares how
    /// far the wheels travelled with how far the IMU says it turned:
    /// `track = (left distance - right distance) / turn angle`.
    /// A skid-steer drive scrubs when it turns, so the result is usually bigger than the
    /// tape-measured width. Put the average into `DRIVE_TRACK_WIDTH_IN`.
    pub async fn measure_track_width(&mut self) {
        let cw = self.spin_and_measure(6.0).await;
        self.clock().clone().sleep(Duration::from_millis(500)).await;
        let ccw = self.spin_and_measure(-6.0).await;
        match (cw, ccw) {
            (Some((a, bal_cw)), Some((b, bal_ccw))) => {
                let avg = 0.5 * (a + b);
                self.console.log(format_args!(
                    "track width: cw {a:.2} in, ccw {b:.2} in, average {avg:.2} in (config {DRIVE_TRACK_WIDTH_IN:.2})"
                ));
                // Controller: track width, then left/right travel ratio for each spin
                // (1.00 = both sides moved the same). Stays up until the next autonomous.
                self.console.pause_readout();
                self.show(1, format_args!("track {avg:.2} in")).await;
                self.show(2, format_args!("cw  L/R {bal_cw:.2}")).await;
                self.show(3, format_args!("ccw L/R {bal_ccw:.2}")).await;
            }
            _ => {
                self.console.log(format_args!("track width: couldn't read the motors or the IMU"));
                self.console.pause_readout();
                self.show(1, format_args!("track: no motor/IMU")).await;
            }
        }
    }

    /// Write one controller line, retrying until the screen takes it.
    pub async fn show(&self, line: u8, text: fmt::Arguments<'_>) {
        while !self.console.write_line(line, text) {
            self.clock().sleep(Duration::from_millis(10)).await;
        }
    }

    /// Spin in place at `volts` (positive = clockwise) for 3 s, then coast to a stop.
    /// Returns the effective track width in inches and the left/right travel ratio.
    async fn spin_and_measure(&mut self, volts: f64) -> Option<(f64, f64)> {
        let (l0, r0) = self.drive.side_positions_deg();
        let mut prev = self.loc.heading_deg()?;
        let mut turned_deg = 0.0;
        let mut ticker = Ticker::new(self.clock(), LOOP_PERIOD);

        // 300 ticks spinning, then 100 ticks stopped so the coast-down is counted too.
        for tick in 0..400 {
            if tick < 300 {
                self.drive.move_raw(volts, -volts);
            } else {
                self.drive.stop();
            }
            if let Some(h) = self.loc.heading_deg() {
                // Heading wraps at 360, so add up the wrapped change each tick.
                let mut d = h - prev;
                if d > 180.0 {
                    d -= 360.0;
                } else if d < -180.0 {
                    d += 360.0;
                }
                turned_deg += d;
                prev = h;
            }
            ticker.tick().await;
        }

        let (l1, r1) = self.drive.side_positions_deg();
        let left_in = (l1? - l0?) * DRIVE_IN_PER_MOTOR_DEG;
        let right_in = (r1? - r0?) * DRIVE_IN_PER_MOTOR_DEG;
        let turned = turned_deg.to_radians();
        self.console.log(format_args!(
            "  spin {volts:+.0} V: left {left_in:.1} in, right {right_in:.1} in, turned {turned_deg:.1} deg"
        ));
        (turned.abs() > 0.5 && right_in != 0.0)
            .then(|| ((left_in - right_in) / turned, (left_in / right_in).abs()))
    }

    /// Show a move's result on all three controller lines (pose readout paused until the next
    /// autonomous):
    ///
    /// ```text
    /// R17.4,53.4 64      where Ramsete ended (x, y, heading)
    /// C settled 1.2s     how the corrector finished (settled / STALLED / TIMEOUT / off)
    /// E24.1,47.8 66      where the robot ended (x, y, heading)
    /// ```
    pub async fn show_report(&self, r: &MoveReport) {
        self.console.pause_readout();
        let deg = |p: crate::localization::Pose| p.theta.to_degrees();
        self.show(1, format_args!("R{:.1},{:.1} {:.0}", r.ramsete_end.x, r.ramsete_end.y, deg(r.ramsete_end)))
            .await;
        match r.corrector {
            Some(o) => self.show(2, format_args!("C {} {:.1}s", o.short_name(), r.corrector_s)).await,
            None => self.show(2, format_args!("C off")).await,
        }
        self.show(3, format_args!("E{:.1},{:.1} {:.0}", r.end.x, r.end.y, deg(r.end))).await;
    }
}
