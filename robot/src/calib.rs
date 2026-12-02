//! CALIB: open-loop drivetrain tests that log the raw data a simulator's physics fitter needs.
//!
//! ┌──────────────────────────────────────────────────────────────────────────────────────────┐
//! │ WARNING: needs a clear, flat, straight lane about 9 ft long (fits a 12 x 12 ft VEX field:│
//! │ start against a wall facing across, game elements out of the lane) plus room to spin.   │
//! │ Straight tests cut the motors after 6 ft of travel and then coast. Stand clear.          │
//! └──────────────────────────────────────────────────────────────────────────────────────────┘
//!
//! Voltage commands only: no Ramsete, no corrector, no odometry feedback, no PID. Each test
//! drives a fixed voltage profile, stops, and logs every 10 ms (the drive phase and the 2 s stop
//! after it, so the coast-down is in the data too).
//!
//! | name             | command                                               | ends             |
//! |------------------|-------------------------------------------------------|------------------|
//! | `CALIB_RAMP_FWD` | both sides 0 -> +12 V at 2.5 V/s                      | 6 ft or 10 s     |
//! | `CALIB_RAMP_REV` | both sides 0 -> -12 V at 2.5 V/s                      | 6 ft or 10 s     |
//! | `CALIB_STEP_FWD` | both sides +7 V                                       | 1.5 s or 6 ft    |
//! | `CALIB_STEP_REV` | both sides -7 V                                       | 1.5 s or 6 ft    |
//! | `CALIB_ANG_RAMP` | left 0 -> +12 V, right 0 -> -12 V at 1 V/s (in place) | 10 s             |
//! | `CALIB_ANG_STEP` | left +7 V, right -7 V (in place)                      | 3 s              |
//! | `CALIB_SPIN`     | left +`SPIN_V`, right -`SPIN_V` until 360 deg turned  | 360 deg or 10 s  |
//! | `CALIB_ALL`      | all of the above in that order, 2 s stop between each |                  |
//!
//! **Field-sized.** The straight tests are shortened to fit a VEX field: ramps run at 2.5 V/s
//! (they typically reach 8-9 V before the 6 ft cut, plenty of range for kS/kV, and a fitter that
//! solves kS/kV/kA together handles the faster ramp), and steps last 1.5 s (steady speed is
//! reached well before that). The 6 ft cut uses the forward tracking wheel, purely as a safety
//! stop: it never changes the commanded voltage. `CALIB_ALL` alternates forward and reverse, so
//! the robot ends near where it started. Running a single straight test, reposition between runs.
//!
//! Every test also has a hard 10 s limit, and the drive is stopped after each test and at the
//! end of the routine.
//!
//! **Output.** One CSV per test on the brain's SD card, `calib_<test>.csv`, written in the stop
//! after the test (not during it, so the 10 ms timing isn't disturbed). Columns, in order:
//!
//! ```text
//! t, commanded_voltage_left, commanded_voltage_right, battery_voltage,
//! motor_velocity_left, motor_velocity_right, motor_position_left, motor_position_right,
//! tracking_wheel_left, tracking_wheel_right, imu_heading, imu_angular_rate,
//! tracking_wheel_vertical, tracking_wheel_horizontal
//! ```
//!
//! - `t`: seconds since the test started. Voltages in volts (commanded = what was sent, after
//!   the +/-12 V clamp; 0 during the stop, where the drive is in its configured brake mode).
//! - `motor_velocity_*`: rpm at the cartridge output, average of the 3 motors on that side.
//! - `motor_position_*`: motor degrees at the cartridge output, average of the side.
//! - `tracking_wheel_left/right`: always `nan`. This robot has no left/right tracking wheels;
//!   it has one forward (vertical) and one sideways (horizontal) wheel, logged in the two extra
//!   columns at the end, in raw sensor degrees.
//! - `imu_heading`: IMU rotation in degrees, clockwise positive, continuous (no 360 wrap).
//! - `imu_angular_rate`: IMU z-axis gyro in deg/s, exactly as reported. Its sign convention
//!   isn't guaranteed to match `imu_heading`; check against d(imu_heading)/dt.
//! - Missing readings (unplugged sensor) are `nan`.
//!
//! **Inputs the fitter needs alongside the CSV.** These come from `config.rs` and are NOT
//! measured by this routine; check them on the robot:
//! - `DRIVE_WHEEL_DIAMETER_IN` (drive wheel diameter)
//! - `DRIVE_GEAR_RATIO` (wheel revolutions per motor revolution)
//! - `DRIVE_TRACK_WIDTH_IN` (effective track width; `CALIB_SPIN` gives data to re-check it)
//! - `DRIVE_GEARSET` (cartridge, for the motor rpm scale)
//! - `VERTICAL_POD` / `HORIZONTAL_POD` `wheel_diameter_in` and `offset_in` (tracking wheels)
//! - robot mass and moment of inertia (not in the code at all)
//!
//! **Controller.** Before starting it shows the floor warning for 3 s. During each test: the
//! test name and start time. After each test: start/end time, then a few summary numbers
//! (rough estimates for a quick look, not a substitute for the fitter).

use std::fmt::Write as _;
use std::io::Write as _;
use std::time::{Duration, Instant};

use vexide::time::sleep;

use v2_core::ticker::Ticker;

use crate::config::LOOP_PERIOD;
use crate::hal::VexClock;
use crate::robot::Robot;
use crate::telemetry;

/// Every autonomous routine, picked by name with `config::AUTON`. `TEST_MOVE` and the phase
/// tests are in `v2_core::auton`; the CALIB tests below are robot-only (they log to the SD card).
#[allow(non_camel_case_types, reason = "names match how routines are referred to: CALIB_ALL etc.")]
#[allow(dead_code, reason = "only the routine chosen in config::AUTON is constructed")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Routine {
    /// The simple test move to (24, 48, 90 deg), result shown on the controller.
    TEST_MOVE,
    /// Drivetrain calibration (see below; needs 10-20 ft of clear floor).
    CALIB_ALL,
    CALIB_RAMP_FWD,
    CALIB_RAMP_REV,
    CALIB_STEP_FWD,
    CALIB_STEP_REV,
    CALIB_ANG_RAMP,
    CALIB_ANG_STEP,
    CALIB_SPIN,
}

impl Routine {
    /// The calibration test this routine runs: `Some(None)` = all of them, `None` = not CALIB.
    pub const fn calib(self) -> Option<Option<Test>> {
        match self {
            Self::TEST_MOVE => None,
            Self::CALIB_ALL => Some(None),
            Self::CALIB_RAMP_FWD => Some(Some(Test::RampFwd)),
            Self::CALIB_RAMP_REV => Some(Some(Test::RampRev)),
            Self::CALIB_STEP_FWD => Some(Some(Test::StepFwd)),
            Self::CALIB_STEP_REV => Some(Some(Test::StepRev)),
            Self::CALIB_ANG_RAMP => Some(Some(Test::AngRamp)),
            Self::CALIB_ANG_STEP => Some(Some(Test::AngStep)),
            Self::CALIB_SPIN => Some(Some(Test::Spin)),
        }
    }
}

/// Constant voltage for `CALIB_SPIN`. Low, so it doesn't overshoot 360 deg by much.
const SPIN_V: f64 = 4.0;
/// Ramp rates, volts per second. Straight ramps are faster so they fit on a field.
const LINEAR_RAMP_V_PER_S: f64 = 2.5;
const ANG_RAMP_V_PER_S: f64 = 1.0;
/// Step tests: voltage and duration.
const STEP_V: f64 = 7.0;
const LINEAR_STEP_TIME: Duration = Duration::from_millis(1500);
const ANG_STEP_TIME: Duration = Duration::from_secs(3);
/// Straight tests cut the motors after this much travel (safety only; then they coast).
const MAX_TRAVEL_IN: f64 = 72.0;
/// Hard limit on any test's drive phase.
const MAX_TEST_TIME: Duration = Duration::from_secs(10);
/// Stop between tests (logged, so the coast-down is in each CSV).
const STOP_TIME: Duration = Duration::from_secs(2);
/// "Moving" threshold for the summary's breakaway-voltage estimate, rpm.
const MOVING_RPM: f64 = 5.0;

const CSV_HEADER: &str = "t,commanded_voltage_left,commanded_voltage_right,battery_voltage,\
motor_velocity_left,motor_velocity_right,motor_position_left,motor_position_right,\
tracking_wheel_left,tracking_wheel_right,imu_heading,imu_angular_rate,\
tracking_wheel_vertical,tracking_wheel_horizontal\n";

/// One calibration test.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Test {
    RampFwd,
    RampRev,
    StepFwd,
    StepRev,
    AngRamp,
    AngStep,
    Spin,
}

impl Test {
    /// `CALIB_ALL` order.
    pub const ALL: [Self; 7] = [
        Self::RampFwd,
        Self::RampRev,
        Self::StepFwd,
        Self::StepRev,
        Self::AngRamp,
        Self::AngStep,
        Self::Spin,
    ];

    pub const fn name(self) -> &'static str {
        match self {
            Self::RampFwd => "CALIB_RAMP_FWD",
            Self::RampRev => "CALIB_RAMP_REV",
            Self::StepFwd => "CALIB_STEP_FWD",
            Self::StepRev => "CALIB_STEP_REV",
            Self::AngRamp => "CALIB_ANG_RAMP",
            Self::AngStep => "CALIB_ANG_STEP",
            Self::Spin => "CALIB_SPIN",
        }
    }

    const fn file(self) -> &'static str {
        match self {
            Self::RampFwd => "calib_ramp_fwd.csv",
            Self::RampRev => "calib_ramp_rev.csv",
            Self::StepFwd => "calib_step_fwd.csv",
            Self::StepRev => "calib_step_rev.csv",
            Self::AngRamp => "calib_ang_ramp.csv",
            Self::AngStep => "calib_ang_step.csv",
            Self::Spin => "calib_spin.csv",
        }
    }

    /// Left/right volts at `t` seconds into the drive phase.
    fn command(self, t: f64) -> (f64, f64) {
        let linear_ramp = (LINEAR_RAMP_V_PER_S * t).min(12.0);
        let ang_ramp = (ANG_RAMP_V_PER_S * t).min(12.0);
        match self {
            Self::RampFwd => (linear_ramp, linear_ramp),
            Self::RampRev => (-linear_ramp, -linear_ramp),
            Self::StepFwd => (STEP_V, STEP_V),
            Self::StepRev => (-STEP_V, -STEP_V),
            Self::AngRamp => (ang_ramp, -ang_ramp),
            Self::AngStep => (STEP_V, -STEP_V),
            Self::Spin => (SPIN_V, -SPIN_V),
        }
    }

    /// Drive-phase length (the spin also ends early at 360 deg, straight tests at 6 ft).
    const fn duration(self) -> Duration {
        match self {
            Self::StepFwd | Self::StepRev => LINEAR_STEP_TIME,
            Self::AngStep => ANG_STEP_TIME,
            _ => MAX_TEST_TIME,
        }
    }

    /// Drives in a straight line (so it has the travel limit).
    const fn is_straight(self) -> bool {
        matches!(self, Self::RampFwd | Self::RampRev | Self::StepFwd | Self::StepRev)
    }
}

/// One 10 ms log row. `None` = reading unavailable, written as `nan`.
struct Row {
    t: f64,
    volts_left: f64,
    volts_right: f64,
    battery: f64,
    vel_left: Option<f64>,
    vel_right: Option<f64>,
    pos_left: Option<f64>,
    pos_right: Option<f64>,
    imu_heading: Option<f64>,
    imu_rate: Option<f64>,
    vertical: Option<f64>,
    horizontal: Option<f64>,
}

/// How a test's drive phase ended.
#[derive(Clone, Copy, PartialEq, Eq)]
enum End {
    /// Ran its planned time.
    Done,
    /// Spin reached 360 deg.
    Turned,
    /// Straight test reached the travel limit.
    Travel,
    /// Hit the 10 s limit.
    Timeout,
}

impl Robot {
    /// Run one calibration test, or all of them (`None`) in `CALIB_ALL` order.
    pub async fn run_calib(&mut self, only: Option<Test>) {
        telemetry::pause(); // the controller shows calibration status instead of the pose
        let routine_start = Instant::now();

        println!("CALIB: WARNING needs a clear ~9 ft straight lane (start against a wall) plus room to spin");
        for left in (1..=3).rev() {
            self.bot.show(1, format_args!("CALIB: CLEAR LANE")).await;
            self.bot.show(2, format_args!("9 FT AHEAD, NO ONE")).await;
            self.bot.show(3, format_args!("starting in {left}...")).await;
            sleep(Duration::from_secs(1)).await;
        }

        let tests: &[Test] = match only {
            Some(ref t) => std::slice::from_ref(t),
            None => &Test::ALL,
        };
        let mut saved = 0;
        for &test in tests {
            if self.run_test(test, routine_start).await {
                saved += 1;
            }
        }

        self.bot.drive.stop();
        println!("CALIB: finished, {saved}/{} CSV files saved", tests.len());
        self.bot.show(1, format_args!("CALIB finished")).await;
        self.bot.show(2, format_args!("csv saved {saved}/{}", tests.len())).await;
        self.bot.show(3, format_args!("{}", if saved == tests.len() { "SD ok" } else { "CHECK SD CARD" }))
            .await;
    }

    /// Drive one test, log it, stop, save the CSV. Returns whether the CSV was saved.
    async fn run_test(&mut self, test: Test, routine_start: Instant) -> bool {
        let start_s = routine_start.elapsed().as_secs_f64();
        println!("{} start {start_s:.2} s", test.name());
        self.bot.show(1, format_args!("{}", test.name())).await;
        self.bot.show(2, format_args!("start {start_s:.2}s")).await;
        self.bot.show(3, format_args!("running")).await;

        // Capacity for the longest test: 10 s drive + 2 s stop at 10 ms, plus slack.
        let mut rows: Vec<Row> = Vec::with_capacity(1300);
        let t0 = Instant::now();
        let spin_start = self.bot.loc.raw().imu_rotation_deg;
        let travel_start = self.travel_in();
        let mut ticker = Ticker::new(&VexClock, LOOP_PERIOD);

        // Drive phase.
        let end = loop {
            let elapsed = t0.elapsed();
            if elapsed >= test.duration() {
                break if test.duration() >= MAX_TEST_TIME { End::Timeout } else { End::Done };
            }
            let (left, right) = test.command(elapsed.as_secs_f64());
            let (left, right) = (left.clamp(-12.0, 12.0), right.clamp(-12.0, 12.0));
            self.bot.drive.move_raw(left, right);
            let row = self.sample(t0, left, right);
            let turned = match (row.imu_heading, spin_start) {
                (Some(h), Some(s)) => (h - s).abs(),
                _ => 0.0,
            };
            rows.push(row);
            if test == Test::Spin && turned >= 360.0 {
                break End::Turned;
            }
            if test.is_straight() {
                if let (Some(now), Some(start)) = (self.travel_in(), travel_start) {
                    if (now - start).abs() >= MAX_TRAVEL_IN {
                        break End::Travel;
                    }
                }
            }
            ticker.tick().await;
        };
        self.bot.drive.stop();
        let end_s = routine_start.elapsed().as_secs_f64();
        let how = match end {
            End::Done => "done",
            End::Turned => "turned 360",
            End::Travel => "6 ft travel limit",
            End::Timeout => "10 s timeout",
        };
        println!("{} end {end_s:.2} s ({how})", test.name());
        if test == Test::Spin {
            let last = rows.last().and_then(|r| r.imu_heading);
            println!("{} imu heading start {spin_start:?} deg, end {last:?} deg", test.name());
        }

        // Stop phase: keep logging the coast-down with 0 V commanded.
        let stop_until = Instant::now() + STOP_TIME;
        while Instant::now() < stop_until {
            self.bot.drive.stop();
            rows.push(self.sample(t0, 0.0, 0.0));
            ticker.tick().await;
        }

        let saved = match save_csv(test.file(), &rows) {
            Ok(()) => {
                println!("{} saved {} rows to {}", test.name(), rows.len(), test.file());
                true
            }
            Err(err) => {
                println!("{} could not save {}: {err}", test.name(), test.file());
                false
            }
        };

        let (a, b) = summary(test, &rows);
        self.bot.show(1, format_args!("{} {}", short(test), if saved { "saved" } else { "NO SD" })).await;
        self.bot.show(2, format_args!("{a}")).await;
        self.bot.show(3, format_args!("{b}")).await;
        println!("{} start {start_s:.2} s, end {end_s:.2} s | {a} | {b}", test.name());
        saved
    }

    /// Forward travel in inches for the safety limit: the vertical tracking wheel (its size was
    /// checked with the 48 in push test), or the drive motors if there's no vertical wheel.
    fn travel_in(&self) -> Option<f64> {
        match crate::config::VERTICAL_POD {
            Some(pod) => self
                .bot
                .loc
                .raw()
                .vertical_deg
                .map(|deg| deg * crate::config::inches_per_deg(pod.wheel_diameter_in)),
            None => {
                let (l, r) = self.bot.drive.side_positions_deg();
                Some(0.5 * (l? + r?) * crate::config::DRIVE_IN_PER_MOTOR_DEG)
            }
        }
    }

    /// Read every logged quantity once.
    fn sample(&self, t0: Instant, volts_left: f64, volts_right: f64) -> Row {
        let (vel_left, vel_right) = self.bot.drive.side_velocities_rpm();
        let (pos_left, pos_right) = self.bot.drive.side_positions_deg();
        let raw = self.bot.loc.raw();
        Row {
            t: t0.elapsed().as_secs_f64(),
            volts_left,
            volts_right,
            battery: vexide::battery::voltage(),
            vel_left,
            vel_right,
            pos_left,
            pos_right,
            imu_heading: raw.imu_rotation_deg,
            imu_rate: raw.imu_rate_z_dps,
            vertical: raw.vertical_deg,
            horizontal: raw.horizontal_deg,
        }
    }
}

/// Short name for the 19-column controller screen.
const fn short(test: Test) -> &'static str {
    match test {
        Test::RampFwd => "RAMP_FWD",
        Test::RampRev => "RAMP_REV",
        Test::StepFwd => "STEP_FWD",
        Test::StepRev => "STEP_REV",
        Test::AngRamp => "ANG_RAMP",
        Test::AngStep => "ANG_STEP",
        Test::Spin => "SPIN",
    }
}

/// Two rough numbers per test for the controller (each line fits 19 columns).
fn summary(test: Test, rows: &[Row]) -> (String, String) {
    let both = |r: &Row| match (r.vel_left, r.vel_right) {
        (Some(l), Some(rt)) => Some(0.5 * (l.abs() + rt.abs())),
        _ => None,
    };
    // Drive phase only: rows with a nonzero command.
    let drive: Vec<&Row> = rows.iter().filter(|r| r.volts_left != 0.0 || r.volts_right != 0.0).collect();
    match test {
        Test::RampFwd | Test::RampRev | Test::AngRamp => {
            // Breakaway: first commanded voltage where the drive is clearly moving.
            let breakaway = drive.iter().find(|r| both(r).is_some_and(|v| v > MOVING_RPM));
            let top = drive.last();
            (
                breakaway.map_or("kS ? (no motion)".into(), |r| format!("kS~{:.2}V", r.volts_left.abs())),
                top.and_then(|r| both(r).map(|v| format!("{v:.0}rpm @{:.1}V", r.volts_left.abs())))
                    .unwrap_or_else(|| "rpm ?".into()),
            )
        }
        Test::StepFwd | Test::StepRev | Test::AngStep => {
            // Steady speed: average of the last 0.5 s of the drive phase; t63: time to 63% of it.
            let tail: Vec<f64> = drive.iter().rev().take(50).filter_map(|r| both(r)).collect();
            if tail.is_empty() {
                return ("rpm ?".into(), "t63 ?".into());
            }
            let steady = tail.iter().sum::<f64>() / tail.len() as f64;
            let t63 = drive.iter().find(|r| both(r).is_some_and(|v| v >= 0.63 * steady)).map(|r| r.t);
            let (l, r) = drive.last().map_or((None, None), |r| (r.vel_left, r.vel_right));
            (
                format!("L{:.0} R{:.0} rpm", l.unwrap_or(f64::NAN).abs(), r.unwrap_or(f64::NAN).abs()),
                t63.map_or("t63 ?".into(), |t| format!("t63 {t:.2}s ss{steady:.0}")),
            )
        }
        Test::Spin => {
            let first = drive.first();
            let last = drive.last();
            let turned = match (first.and_then(|r| r.imu_heading), last.and_then(|r| r.imu_heading)) {
                (Some(a), Some(b)) => format!("turned {:.1}deg", b - a),
                _ => "turned ?".into(),
            };
            let travel = match (first, last) {
                (Some(a), Some(b)) => match (a.pos_left, b.pos_left, a.pos_right, b.pos_right) {
                    (Some(l0), Some(l1), Some(r0), Some(r1)) => {
                        format!("motor L{:.0} R{:.0}", l1 - l0, r1 - r0)
                    }
                    _ => "motor deg ?".into(),
                },
                _ => "motor deg ?".into(),
            };
            (turned, travel)
        }
    }
}

/// Write `rows` as CSV to the SD card. Built in memory first, then written in one go.
fn save_csv(file: &str, rows: &[Row]) -> std::io::Result<()> {
    let mut text = String::with_capacity(CSV_HEADER.len() + rows.len() * 160);
    text.push_str(CSV_HEADER);
    let opt = |v: Option<f64>| v.unwrap_or(f64::NAN);
    for r in rows {
        // `write!` to a String can't fail.
        let _ = writeln!(
            text,
            "{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},nan,nan,{:.3},{:.3},{:.3},{:.3}",
            r.t,
            r.volts_left,
            r.volts_right,
            r.battery,
            opt(r.vel_left),
            opt(r.vel_right),
            opt(r.pos_left),
            opt(r.pos_right),
            opt(r.imu_heading),
            opt(r.imu_rate),
            opt(r.vertical),
            opt(r.horizontal),
        );
    }
    let mut f = std::fs::File::create(file)?;
    f.write_all(text.as_bytes())?;
    f.flush()
}
