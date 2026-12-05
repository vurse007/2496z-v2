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
//! | `CALIB_PRINT`    | see below                                             |                  |
//!
//! **`CALIB_PRINT`** runs every test above in one go with slower, longer settings
//! (`Profile::PRINT`: ramps 1 V/s, linear and angular steps 7 V for 3 s), all kept inside **one
//! 10 ft lane**: put the robot's back 21 in (`LANE_MARGIN_IN`) from one end, facing down the
//! lane. Forward tests cut the motors 60 in (`LANE_IN`) from the start, reverse tests cut back
//! at the start, and the 21 in margins take the coast. Budget: 21 + 18 robot + 60 + 21 = 120 in.
//! The ramps reach about 5-6 V before the cut (enough for kS/kV), steps reach steady speed well
//! inside the lane. The sequence is `PRINT_PLAN` (core): the straight tests facing down the lane,
//! a Ramsete move to the lane middle for the in-place tests (room to spin), a turn to face back
//! up the lane and the straight tests again (`*_BACK`, so a floor slope can be told from the
//! robot driving differently forward and in reverse), back to the start facing down the lane,
//! and two validation moves: a Ramsete straight 48 in and a 90 deg point turn, to compare
//! odometry/IMU with a tape. 2 s stop between everything; about 2 minutes. **Terminal only, no
//! SD card needed**: it prints a line at the start and end of each test (name, time, pose),
//! fits the drivetrain on the brain (`v2_core::auton::fit`), prints a summary block ready to
//! paste into `sim_params.json` / `config.rs`, then the raw data (`RAW ...` lines, every 20 ms;
//! `PRINT_RAW`), then `CALIB DONE`. Save it with `cargo v5 terminal | tee calib.txt` (USB to the
//! brain is best; the controller link can drop output).
//!
//! **When it runs.** Single CALIB tests (and `CALIB_ALL`) run in `autonomous()` when
//! `AUTON` (core/src/autons.rs) names them. `CALIB_PRINT` is too long for the auton period: uncomment the
//! block at the top of `Robot::driver` (robot.rs) and it runs at the start of driver control
//! instead (start the program from the brain with no competition switch).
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

use v2_core::auton::calib::{
    CalibRun, LANE_IN, LANE_MARGIN_IN, Lane, MAX_TEST_TIME, PRINT_PLAN, PrintStep, Profile, Test,
};
use v2_core::auton::fit::{self, Log, Sample, Validation};
use v2_core::localization::Pose;
use v2_core::motion::SwingSide;
use v2_core::ramsete::Move;
use v2_core::ticker::Ticker;

use crate::config::LOOP_PERIOD;
use crate::hal::VexClock;
use crate::robot::Robot;
use crate::telemetry;

/// Stop between tests (logged, so the coast-down is in each CSV).
const STOP_TIME: Duration = Duration::from_secs(2);

const CSV_HEADER: &str = "t,commanded_voltage_left,commanded_voltage_right,battery_voltage,\
motor_velocity_left,motor_velocity_right,motor_position_left,motor_position_right,\
tracking_wheel_left,tracking_wheel_right,imu_heading,imu_angular_rate,\
tracking_wheel_vertical,tracking_wheel_horizontal\n";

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

impl Row {
    /// The fitter's view of this row (`NAN` for missing readings).
    fn sample(&self) -> Sample {
        let n = |v: Option<f64>| v.unwrap_or(f64::NAN);
        Sample {
            t: self.t,
            volts_left: self.volts_left,
            volts_right: self.volts_right,
            vel_left_rpm: n(self.vel_left),
            vel_right_rpm: n(self.vel_right),
            pos_left_deg: n(self.pos_left),
            pos_right_deg: n(self.pos_right),
            imu_rotation_deg: n(self.imu_heading),
            vertical_deg: n(self.vertical),
            horizontal_deg: n(self.horizontal),
        }
    }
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
    /// Run one calibration test, all of them (`CALIB_ALL`), or `CALIB_PRINT`.
    pub async fn run_calib(&mut self, run: CalibRun) {
        let only = match run {
            CalibRun::Print => return self.run_calib_print().await,
            CalibRun::All => None,
            CalibRun::One(test) => Some(test),
        };
        telemetry::pause(); // the controller shows calibration status instead of the pose
        let routine_start = Instant::now();

        println!("CALIB: WARNING needs a clear ~9 ft straight lane (start against a wall) plus room to spin");
        self.countdown("9 FT AHEAD, NO ONE").await;

        let tests: &[Test] = match only {
            Some(ref t) => std::slice::from_ref(t),
            None => &Test::ALL,
        };
        let mut saved = 0;
        for &test in tests {
            if self.run_test(test, &Profile::FIELD, routine_start, None, true).await.0 {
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

    /// `CALIB_PRINT`: `PRINT_PLAN` (every test with `Profile::PRINT`, the straight ones again
    /// facing back up the lane, the validation moves), the on-brain fit, the terminal summary,
    /// then the raw data. Ends with `CALIB DONE`.
    async fn run_calib_print(&mut self) {
        telemetry::pause();
        let routine_start = Instant::now();
        let battery_start = vexide::battery::voltage();
        println!(
            "CALIB_PRINT: WARNING needs a clear, flat 10 ft lane. Put the robot's BACK {LANE_MARGIN_IN:.0} in from one end,"
        );
        println!(
            "CALIB_PRINT: facing down the lane. It drives {LANE_IN:.0} in forward and back (coasting up to ~{LANE_MARGIN_IN:.0} in"
        );
        println!("CALIB_PRINT: past either end), spins in the middle, turns around and repeats the straight tests");
        println!("CALIB_PRINT: facing back, then drives 48 in. About 2 minutes. Stand clear. Starting in 3 s.");
        self.countdown("10FT LANE BACK 21in").await;

        let lane = Lane { origin: self.bot.loc.pose() };
        let heading0 = self.bot.loc.heading_deg();
        let mut logs: Vec<(Test, bool, Vec<Sample>)> = Vec::with_capacity(PRINT_PLAN.len());
        let mut validation = Validation::default();
        for step in PRINT_PLAN {
            match step {
                PrintStep::Run { test, back } => {
                    let (_, rows) =
                        self.run_test(test, &Profile::PRINT, routine_start, Some((lane, back)), false).await;
                    logs.push((test, back, rows.iter().map(Row::sample).collect()));
                }
                PrintStep::Go { lane_in, back } => self.go_lane(&lane, lane_in, back).await,
                PrintStep::Face { back } => {
                    println!("FACE {} the lane", if back { "back up" } else { "down" });
                    if let Some(h) = heading0 {
                        let target = (h + if back { 180.0 } else { 0.0 }).rem_euclid(360.0);
                        let bot = &mut self.bot;
                        bot.drive.turn_to(&bot.loc, &bot.console, SwingSide::Both, target, 3000, 1.0).await;
                    }
                    self.bot.drive.stop();
                    sleep(STOP_TIME).await;
                }
                PrintStep::Validate => validation = self.validate(routine_start).await,
            }
        }
        self.bot.drive.stop();
        println!("CALIB_PRINT: all tests done (terminal only, nothing written to SD); fitting...");

        let logs: Vec<Log> =
            logs.iter().map(|(test, back, samples)| Log { test: *test, back: *back, samples }).collect();
        let summary = fit::summarize(&logs, validation, (Some(battery_start), Some(vexide::battery::voltage())));
        let mut text = String::new();
        let _ = summary.write(&mut text); // writing to a String can't fail
        print_paced(&text).await;
        if PRINT_RAW {
            print_raw(&logs).await;
            // Again, in case the link dropped part of the first copy.
            println!("CALIB_PRINT: the summary again:");
            print_paced(&text).await;
        }

        self.bot.drive.stop();
        self.bot.show(1, format_args!("CALIB_PRINT done")).await;
        self.bot.show(2, format_args!("see terminal")).await;
        self.bot.show(3, format_args!("")).await;
        println!("CALIB DONE");
    }

    /// Ramsete to `lane_in` along the lane, facing down it or back up it (`back`), in reverse
    /// if the point is behind the robot. Ends stopped.
    async fn go_lane(&mut self, lane: &Lane, lane_in: f64, back: bool) {
        let p = self.bot.loc.pose();
        let (x, y) = lane.point(lane_in);
        let heading = lane.heading(back);
        // Along the robot's facing: negative = the point is behind it.
        let along = (x - p.x) * p.theta.sin() + (y - p.y) * p.theta.cos();
        println!("GO to lane {lane_in:.0} in ({:.1} in {})", along.abs(), if along < 0.0 { "back" } else { "ahead" });
        if along.abs() > 1.0 {
            let mv = Move::to(x, y, heading.to_degrees()).stop();
            self.bot.go(if along < 0.0 { mv.reverse() } else { mv }).await;
        }
        self.bot.drive.stop();
        sleep(STOP_TIME).await;
    }

    /// The two ground-truth moves: Ramsete straight 48 in, then a 90 deg point turn, from the
    /// lane start facing down it (`PRINT_PLAN` gets it there).
    async fn validate(&mut self, routine_start: Instant) -> Validation {
        let mut out = Validation::default();
        let start_s = routine_start.elapsed().as_secs_f64();
        println!("VALIDATE_STRAIGHT start {start_s:.2} s: Ramsete straight 48 in (mark the start)");
        self.bot.show(1, format_args!("VALID straight 48")).await;
        self.bot.loc.reset(Pose::ORIGIN);
        // Bounded: the follower holds the reference at most its own duration (~1.6 s) extra.
        self.bot.go(Move::to(0.0, 48.0, 0.0)).await;
        self.bot.drive.stop();
        let p = self.bot.loc.pose();
        out.straight = Some((p.x, p.y, p.theta.to_degrees()));
        println!(
            "VALIDATE_STRAIGHT end {:.2} s pose ({:.2}, {:.2}) in, {:.1} deg | tape it: should be 48.0 in",
            routine_start.elapsed().as_secs_f64(),
            p.x,
            p.y,
            p.theta.to_degrees()
        );
        sleep(STOP_TIME).await;

        let start_s = routine_start.elapsed().as_secs_f64();
        println!("VALIDATE_TURN start {start_s:.2} s: point turn 90 deg clockwise");
        self.bot.show(1, format_args!("VALID turn 90")).await;
        let (h0, rot0) = (self.bot.loc.heading_deg(), self.bot.loc.raw().imu_rotation_deg);
        if let Some(h0) = h0 {
            let bot = &mut self.bot;
            bot.drive.turn_to(&bot.loc, &bot.console, SwingSide::Both, (h0 + 90.0) % 360.0, 3000, 1.0).await;
        }
        self.bot.drive.stop();
        let rot1 = self.bot.loc.raw().imu_rotation_deg;
        out.turn_deg = rot0.zip(rot1).map(|(a, b)| b - a);
        let p = self.bot.loc.pose();
        println!(
            "VALIDATE_TURN end {:.2} s pose ({:.2}, {:.2}) in, {:.1} deg | turned {}",
            routine_start.elapsed().as_secs_f64(),
            p.x,
            p.y,
            p.theta.to_degrees(),
            out.turn_deg.map_or("? (no IMU)".into(), |t| format!("{t:.1} deg"))
        );
        sleep(STOP_TIME).await;
        out
    }

    /// Floor warning on the controller for 3 s.
    async fn countdown(&mut self, line2: &str) {
        for left in (1..=3).rev() {
            self.bot.show(1, format_args!("CALIB: CLEAR LANE")).await;
            self.bot.show(2, format_args!("{line2}")).await;
            self.bot.show(3, format_args!("starting in {left}...")).await;
            sleep(Duration::from_secs(1)).await;
        }
    }

    /// Drive one test, log it, stop, save the CSV. Returns whether the CSV was saved, and the
    /// rows.
    /// `lane`: the lane and whether the robot faces back up it, for `Travel::Lane` (`None` for
    /// `Profile::FIELD`'s per-test limit). `sd`: write the CSV to the SD card (`CALIB_PRINT`
    /// doesn't; it's terminal-only). Terminal lines use `label(test, back)`.
    async fn run_test(
        &mut self,
        test: Test,
        profile: &Profile,
        routine_start: Instant,
        lane: Option<(Lane, bool)>,
        sd: bool,
    ) -> (bool, Vec<Row>) {
        let back = lane.is_some_and(|(_, b)| b);
        let name = label(test, back);
        let start_s = routine_start.elapsed().as_secs_f64();
        println!("{name} start {start_s:.2} s");
        self.bot.show(1, format_args!("{}", test.name())).await;
        self.bot.show(2, format_args!("start {start_s:.2}s")).await;
        self.bot.show(3, format_args!("running")).await;

        // Capacity for the longest test: 10 s drive + 2 s stop at 10 ms, plus slack.
        let mut rows: Vec<Row> = Vec::with_capacity(1300);
        let t0 = Instant::now();
        let spin_start = self.bot.loc.raw().imu_rotation_deg;
        let travel_start = self.travel_in();
        let mut ticker = Ticker::new(&VexClock, LOOP_PERIOD);
        let mut next_progress = 1.0_f64;

        // Drive phase.
        let end = loop {
            let elapsed = t0.elapsed();
            // Once-a-second heartbeat so a silent terminal means dropped output, not a quiet test.
            if elapsed.as_secs_f64() >= next_progress {
                next_progress += 1.0;
                let travel = match (self.travel_in(), travel_start) {
                    (Some(now), Some(start)) => now - start,
                    _ => f64::NAN,
                };
                println!(
                    "{name} t={:.1} s volts=({:.2}, {:.2}) travel={travel:.1} in",
                    elapsed.as_secs_f64(),
                    test.command_in(profile, elapsed.as_secs_f64()).0,
                    test.command_in(profile, elapsed.as_secs_f64()).1
                );
            }
            if elapsed >= test.duration_in(profile) {
                break if test.duration_in(profile) >= MAX_TEST_TIME { End::Timeout } else { End::Done };
            }
            let (left, right) = test.command_in(profile, elapsed.as_secs_f64());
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
            let lane_in = lane.map_or(f64::NAN, |(l, _)| l.pos(self.bot.loc.pose()));
            if let (Some(now), Some(start)) = (self.travel_in(), travel_start)
                && profile.travel.cut(test, now - start, lane_in, back)
            {
                break End::Travel;
            }
            ticker.tick().await;
        };
        self.bot.drive.stop();
        let end_s = routine_start.elapsed().as_secs_f64();
        let how = match end {
            End::Done => "done",
            End::Turned => "turned 360",
            End::Travel => "travel limit",
            End::Timeout => "10 s timeout",
        };
        let p = self.bot.loc.pose();
        println!(
            "{name} end {end_s:.2} s ({how}) pose ({:.2}, {:.2}) in, {:.1} deg",
            p.x,
            p.y,
            p.theta.to_degrees()
        );
        if test == Test::Spin {
            let last = rows.last().and_then(|r| r.imu_heading);
            println!("{name} imu heading start {spin_start:?} deg, end {last:?} deg");
        }

        // Stop phase: keep logging the coast-down with 0 V commanded.
        let stop_until = Instant::now() + STOP_TIME;
        while Instant::now() < stop_until {
            self.bot.drive.stop();
            rows.push(self.sample(t0, 0.0, 0.0));
            ticker.tick().await;
        }

        let saved = match if sd { Some(save_csv(test.file(), &rows)) } else { None } {
            None => false,
            Some(Ok(())) => {
                println!("{} saved {} rows to {}", test.name(), rows.len(), test.file());
                true
            }
            Some(Err(err)) => {
                println!("{} could not save {}: {err}", test.name(), test.file());
                false
            }
        };

        let samples: Vec<Sample> = rows.iter().map(Row::sample).collect();
        let (a, b) = fit::quick_summary(test, &samples);
        let sd_note = match (sd, saved) {
            (false, _) => "done",
            (true, true) => "saved",
            (true, false) => "NO SD",
        };
        self.bot.show(1, format_args!("{} {sd_note}", short(test))).await;
        self.bot.show(2, format_args!("{a}")).await;
        self.bot.show(3, format_args!("{b}")).await;
        println!("{name} start {start_s:.2} s, end {end_s:.2} s | {a} | {b}");
        (saved, rows)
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

/// `CALIB_PRINT` prints the raw data after the summary (for refitting off the robot with
/// `cargo run -p sim --example refit`). Off: ~7000 lines, and over the links used on Dec 4
/// only ~15% arrived (the summary, printed paced, arrives whole). Turn on to debug the fitter.
const PRINT_RAW: bool = false;
/// Raw dump pacing: a pause every `RAW_BURST` lines so the serial link keeps up (~7000 lines:
/// about 30 s; keep the terminal open until `RAW END`). Over a slow link (the controller
/// radio) rows still get dropped; each carries a checksum, so `refit` skips the damaged ones.
const RAW_BURST: usize = 5;
const RAW_PAUSE: Duration = Duration::from_millis(20);
/// A progress line every this many raw rows.
const RAW_PROGRESS: usize = 500;

/// Print a block a line at a time with a pause between lines: the summary is ~3 KB, and
/// printed in one go part of it was lost on Dec 4.
async fn print_paced(text: &str) {
    for line in text.lines() {
        println!("{line}");
        sleep(RAW_PAUSE).await;
    }
}

/// Terminal name for a test: `CALIB_RAMP_FWD`, or `CALIB_RAMP_FWD_BACK` facing back up the lane.
fn label(test: Test, back: bool) -> String {
    fit::raw_label(test, back)
}

/// Every log's samples in the `fit::raw_row` format (see `fit::RAW_EVERY`). Save the terminal
/// to keep it: `cargo v5 terminal | tee calib.txt`.
async fn print_raw(logs: &[Log<'_>]) {
    let total: usize = logs.iter().map(|l| l.samples.len().div_ceil(fit::RAW_EVERY)).sum();
    let secs = |rows: usize| rows / RAW_BURST * RAW_PAUSE.as_millis() as usize / 1000;
    println!("CALIB_PRINT: raw data for refitting: {total} lines, about {} s.", secs(total));
    println!("CALIB_PRINT: the robot sits still while it prints. KEEP THE TERMINAL OPEN until RAW END.");
    println!("RAW BEGIN every {} ms: {}", 10 * fit::RAW_EVERY, fit::RAW_COLUMNS);
    let mut lines = 0;
    for (i, log) in logs.iter().enumerate() {
        let rows: Vec<&Sample> = log.samples.iter().step_by(fit::RAW_EVERY).collect();
        println!("RAW {} {}", label(log.test, log.back), rows.len());
        for r in rows {
            println!("{}", fit::raw_row(i, r));
            lines += 1;
            if lines % RAW_BURST == 0 {
                sleep(RAW_PAUSE).await;
            }
            if lines % RAW_PROGRESS == 0 {
                println!("RAW progress {lines}/{total} (~{} s left): keep the terminal open", secs(total - lines));
            }
        }
    }
    println!("RAW END");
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
