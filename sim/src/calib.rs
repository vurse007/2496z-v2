//! `CALIB_PRINT` on the sim physics, to check the on-brain fitter (`v2_core::auton::fit`)
//! against a drive whose numbers are known (`sim_params.json`). The CALIB runner itself is
//! robot-only (SD card, battery); this drives the same `Test::command_in(&Profile::PRINT, ..)`
//! voltages with the same stop rules and logs the same readings through the same core APIs.

use std::cell::RefCell;
use std::rc::Rc;

use v2_core::auton::calib::{self, MAX_TEST_TIME, Profile, Test};
use v2_core::auton::fit::{self, Log, Sample, Summary, Validation};
use v2_core::config::{self, LOOP_PERIOD};
use v2_core::hal::Clock;
use v2_core::localization::Pose;
use v2_core::motion::SwingSide;
use v2_core::ramsete::Move;
use v2_core::ticker::Ticker;
use v2_core::time::Duration;

use crate::{Options, Params, Sim};

const STOP_TIME: Duration = Duration::from_secs(2);

/// Run every CALIB test with `Profile::PRINT`, then the validation moves, and fit.
pub fn run_print(params: Params, opts: &Options) -> Summary {
    let out: Rc<RefCell<Option<Summary>>> = Rc::default();
    let result = Rc::clone(&out);
    let mut sim = Sim::with_bot(params, Pose::ORIGIN, opts, "CALIB_PRINT", move |mut bot| async move {
        let profile = Profile::PRINT;
        let mut logs: Vec<(Test, Vec<Sample>)> = Vec::new();
        let travel = |bot: &v2_core::auton::Bot<crate::hal::SimHal>| {
            let pod = config::VERTICAL_POD.expect("vertical pod");
            bot.loc.raw().vertical_deg.unwrap_or(0.0) * config::inches_per_deg(pod.wheel_diameter_in)
        };
        let lane0 = travel(&bot);
        let heading0 = bot.loc.heading_deg();
        let (mut lane_min, mut lane_max) = (0.0f64, 0.0f64);
        for test in Test::ALL {
            let clock = bot.clock().clone();
            let t0 = clock.now();
            let mut rows = Vec::new();
            let sample = |bot: &v2_core::auton::Bot<crate::hal::SimHal>, l: f64, r: f64| {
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
            };
            let (spin0, travel0) = (bot.loc.raw().imu_rotation_deg.unwrap_or(0.0), travel(&bot));
            let mut ticker = Ticker::new(&clock, LOOP_PERIOD);
            loop {
                let elapsed = clock.now() - t0;
                if elapsed >= test.duration_in(&profile) || elapsed >= MAX_TEST_TIME {
                    break;
                }
                let (l, r) = test.command_in(&profile, elapsed.as_secs_f64());
                let (l, r) = (l.clamp(-12.0, 12.0), r.clamp(-12.0, 12.0));
                bot.drive.move_raw(l, r);
                let row = sample(&bot, l, r);
                let turned = (row.imu_rotation_deg - spin0).abs();
                rows.push(row);
                if test == Test::Spin && turned >= 360.0 {
                    break;
                }
                let now = travel(&bot);
                if profile.travel.cut(test, now - travel0, now - lane0) {
                    break;
                }
                ticker.tick().await;
            }
            bot.drive.stop();
            let stop_until = clock.now() + STOP_TIME;
            while clock.now() < stop_until {
                bot.drive.stop();
                rows.push(sample(&bot, 0.0, 0.0));
                if test.is_straight() {
                    let p = travel(&bot) - lane0;
                    (lane_min, lane_max) = (lane_min.min(p), lane_max.max(p));
                }
                ticker.tick().await;
            }
            logs.push((test, rows));
        }

        // Validation moves, as on the robot.
        let mut validation = Validation::default();
        if let Some(h) = heading0 {
            let b = &mut bot;
            b.drive.turn_to(&b.loc, &b.console, SwingSide::Both, h, 3000, 1.0).await;
            b.drive.stop();
            bot.clock().clone().sleep(STOP_TIME).await;
        }
        bot.loc.reset(Pose::ORIGIN);
        bot.go(Move::to(0.0, 48.0, 0.0)).await;
        let p = bot.loc.pose();
        eprintln!("lane: straight tests reached {lane_min:.1} .. {lane_max:.1} in (lane 0 .. {:.0})", calib::LANE_IN);
        validation.straight = Some((p.x, p.y, p.theta.to_degrees()));
        bot.clock().clone().sleep(STOP_TIME).await;
        let rot0 = bot.loc.raw().imu_rotation_deg;
        if let Some(h0) = bot.loc.heading_deg() {
            let b = &mut bot;
            b.drive.turn_to(&b.loc, &b.console, SwingSide::Both, (h0 + 90.0) % 360.0, 3000, 1.0).await;
        }
        validation.turn_deg = rot0.zip(bot.loc.raw().imu_rotation_deg).map(|(a, b)| b - a);

        let logs: Vec<Log> = logs.iter().map(|(test, samples)| Log { test: *test, samples }).collect();
        *result.borrow_mut() = Some(fit::summarize(&logs, validation, (None, None)));
    });
    sim.run_auton(200.0, 0.0);
    out.take().expect("CALIB_PRINT finished in the sim")
}
