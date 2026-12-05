//! `CALIB_PRINT` on the sim physics, to check the on-brain fitter (`v2_core::auton::fit`)
//! against a drive whose numbers are known (`sim_params.json`), and to compare the sim with a
//! real run line by line. The CALIB runner itself is robot-only; this runs the same
//! `PRINT_PLAN` with the same `Test::command_in(&Profile::PRINT, ..)` voltages and stop rules,
//! logs the same readings through the same core APIs, and can print the same terminal lines as
//! robot/src/calib.rs (start/progress/end/quick summary), with times from the first test.

use std::cell::RefCell;
use std::rc::Rc;

use v2_core::auton::calib::{Lane, MAX_TEST_TIME, PRINT_PLAN, PrintStep, Profile, Test};
use v2_core::auton::fit::{self, Log, Sample, Summary, Validation};
use v2_core::config::{self, LOOP_PERIOD};
use v2_core::hal::Clock;
use v2_core::localization::Pose;
use v2_core::motion::SwingSide;
use v2_core::ramsete::Move;
use v2_core::ticker::Ticker;
use v2_core::time::{Duration, Instant};

use crate::hal::SimHal;
use crate::{Options, Params, Sim};

type Bot = v2_core::auton::Bot<SimHal>;

const STOP_TIME: Duration = Duration::from_secs(2);

/// Forward travel from the vertical pod, inches (the robot's `travel_in`).
fn travel(bot: &Bot) -> f64 {
    let pod = config::VERTICAL_POD.expect("vertical pod");
    bot.loc.raw().vertical_deg.unwrap_or(0.0) * config::inches_per_deg(pod.wheel_diameter_in)
}

fn sample(bot: &Bot, t0: Instant, l: f64, r: f64) -> Sample {
    let (vl, vr) = bot.drive.side_velocities_rpm();
    let (pl, pr) = bot.drive.side_positions_deg();
    let raw = bot.loc.raw();
    let n = |v: Option<f64>| v.unwrap_or(f64::NAN);
    Sample {
        t: (bot.clock().now() - t0).as_secs_f64(),
        volts_left: l,
        volts_right: r,
        vel_left_rpm: n(vl),
        vel_right_rpm: n(vr),
        pos_left_deg: n(pl),
        pos_right_deg: n(pr),
        imu_rotation_deg: n(raw.imu_rotation_deg),
        vertical_deg: n(raw.vertical_deg),
        horizontal_deg: n(raw.horizontal_deg),
    }
}

fn pose_str(bot: &Bot) -> String {
    let p = bot.loc.pose();
    format!("pose ({:.2}, {:.2}) in, {:.1} deg", p.x, p.y, p.theta.to_degrees())
}

use fit::raw_label as label;

/// Run `PRINT_PLAN` and fit.
pub fn run_print(params: Params, opts: &Options) -> Summary {
    run(params, opts).0
}

/// `run_print`, plus everything the robot would print to the terminal (test lines, summary,
/// raw dump), as one string.
pub fn run_print_text(params: Params, opts: &Options) -> (Summary, String) {
    run(params, opts)
}

fn run(params: Params, opts: &Options) -> (Summary, String) {
    let out: Rc<RefCell<Option<Summary>>> = Rc::default();
    let text: Rc<RefCell<String>> = Rc::default();
    let (result, lines) = (Rc::clone(&out), Rc::clone(&text));
    let mut sim = Sim::with_bot(params, Pose::ORIGIN, opts, "CALIB_PRINT", move |mut bot| async move {
        let say = |s: String| {
            let mut t = lines.borrow_mut();
            t.push_str(&s);
            t.push('\n');
        };
        let profile = Profile::PRINT;
        let clock = bot.clock().clone();
        let routine_start = clock.now();
        let secs = |now: Instant| (now - routine_start).as_secs_f64();
        let lane = Lane { origin: bot.loc.pose() };
        let heading0 = bot.loc.heading_deg();
        let mut logs: Vec<(Test, bool, Vec<Sample>)> = Vec::new();
        let mut validation = Validation::default();
        for step in PRINT_PLAN {
            match step {
                PrintStep::Run { test, back } => {
                    let name = label(test, back);
                    let start_s = secs(clock.now());
                    say(format!("{name} start {start_s:.2} s"));
                    let t0 = clock.now();
                    let mut rows = Vec::new();
                    let (spin0, travel0) = (bot.loc.raw().imu_rotation_deg.unwrap_or(0.0), travel(&bot));
                    let mut ticker = Ticker::new(&clock, LOOP_PERIOD);
                    let mut next_progress = 1.0;
                    let how = loop {
                        let elapsed = clock.now() - t0;
                        let e = elapsed.as_secs_f64();
                        if e >= next_progress {
                            next_progress += 1.0;
                            let (l, r) = test.command_in(&profile, e);
                            say(format!("{name} t={e:.1} s volts=({l:.2}, {r:.2}) travel={:.1} in", travel(&bot) - travel0));
                        }
                        if elapsed >= test.duration_in(&profile) || elapsed >= MAX_TEST_TIME {
                            break if test.duration_in(&profile) >= MAX_TEST_TIME { "10 s timeout" } else { "done" };
                        }
                        let (l, r) = test.command_in(&profile, e);
                        let (l, r) = (l.clamp(-12.0, 12.0), r.clamp(-12.0, 12.0));
                        bot.drive.move_raw(l, r);
                        let row = sample(&bot, t0, l, r);
                        let turned = (row.imu_rotation_deg - spin0).abs();
                        rows.push(row);
                        if test == Test::Spin && turned >= 360.0 {
                            break "turned 360";
                        }
                        if profile.travel.cut(test, travel(&bot) - travel0, lane.pos(bot.loc.pose()), back) {
                            break "travel limit";
                        }
                        ticker.tick().await;
                    };
                    bot.drive.stop();
                    let end_s = secs(clock.now());
                    say(format!("{name} end {end_s:.2} s ({how}) {}", pose_str(&bot)));
                    let stop_until = clock.now() + STOP_TIME;
                    while clock.now() < stop_until {
                        bot.drive.stop();
                        rows.push(sample(&bot, t0, 0.0, 0.0));
                        ticker.tick().await;
                    }
                    let (a, b) = fit::quick_summary(test, &rows);
                    say(format!("{name} start {start_s:.2} s, end {end_s:.2} s | {a} | {b}"));
                    logs.push((test, back, rows));
                }
                PrintStep::Go { lane_in, back } => {
                    let p = bot.loc.pose();
                    let (x, y) = lane.point(lane_in);
                    let along = (x - p.x) * p.theta.sin() + (y - p.y) * p.theta.cos();
                    say(format!("GO to lane {lane_in:.0} in ({:.1} in {})", along.abs(), if along < 0.0 { "back" } else { "ahead" }));
                    if along.abs() > 1.0 {
                        let mv = Move::to(x, y, lane.heading(back).to_degrees()).stop();
                        bot.go(if along < 0.0 { mv.reverse() } else { mv }).await;
                    }
                    bot.drive.stop();
                    clock.sleep(STOP_TIME).await;
                }
                PrintStep::Face { back } => {
                    say(format!("FACE {} the lane", if back { "back up" } else { "down" }));
                    if let Some(h) = heading0 {
                        let target = (h + if back { 180.0 } else { 0.0 }).rem_euclid(360.0);
                        let b = &mut bot;
                        b.drive.turn_to(&b.loc, &b.console, SwingSide::Both, target, 3000, 1.0).await;
                    }
                    bot.drive.stop();
                    clock.sleep(STOP_TIME).await;
                }
                PrintStep::Validate => {
                    say(format!("VALIDATE_STRAIGHT start {:.2} s: Ramsete straight 48 in", secs(clock.now())));
                    bot.loc.reset(Pose::ORIGIN);
                    bot.go(Move::to(0.0, 48.0, 0.0)).await;
                    bot.drive.stop();
                    let p = bot.loc.pose();
                    say(format!("VALIDATE_STRAIGHT end {:.2} s {} | tape it: should be 48.0 in", secs(clock.now()), pose_str(&bot)));
                    validation.straight = Some((p.x, p.y, p.theta.to_degrees()));
                    clock.sleep(STOP_TIME).await;
                    let rot0 = bot.loc.raw().imu_rotation_deg;
                    if let Some(h0) = bot.loc.heading_deg() {
                        let b = &mut bot;
                        b.drive.turn_to(&b.loc, &b.console, SwingSide::Both, (h0 + 90.0) % 360.0, 3000, 1.0).await;
                    }
                    bot.drive.stop();
                    validation.turn_deg = rot0.zip(bot.loc.raw().imu_rotation_deg).map(|(a, b)| b - a);
                    let turned = validation.turn_deg.map_or("? (no IMU)".into(), |t| format!("{t:.1} deg"));
                    say(format!("VALIDATE_TURN end {:.2} s {} | turned {turned}", secs(clock.now()), pose_str(&bot)));
                }
            }
        }

        let logs: Vec<Log> =
            logs.iter().map(|(test, back, samples)| Log { test: *test, back: *back, samples }).collect();
        let summary = fit::summarize(&logs, validation, (None, None));
        // The summary and raw dump, as the robot prints them (so `refit` can read a sim run).
        let mut block = String::new();
        let _ = summary.write(&mut block);
        block.lines().for_each(|l| say(l.to_string()));
        say(format!("RAW BEGIN every {} ms: {}", 10 * fit::RAW_EVERY, fit::RAW_COLUMNS));
        for (i, log) in logs.iter().enumerate() {
            let rows: Vec<&Sample> = log.samples.iter().step_by(fit::RAW_EVERY).collect();
            say(format!("RAW {} {}", label(log.test, log.back), rows.len()));
            rows.iter().for_each(|r| say(fit::raw_row(i, r)));
        }
        say("RAW END".to_string());
        *result.borrow_mut() = Some(summary);
    });
    sim.run_auton(400.0, 0.0);
    let summary = out.take().expect("CALIB_PRINT finished in the sim");
    (summary, text.take())
}
