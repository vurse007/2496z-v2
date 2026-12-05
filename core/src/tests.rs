//! Host tests for the timing and motion-generation pieces.

use core::cell::Cell;
use core::future::Future;
use core::pin::pin;
use core::task::{Context, Poll, Waker};

use alloc::rc::Rc;

use crate::hal::Clock;
use crate::localization::Pose;
use crate::ramsete::profile::{Limits, Profile};
use crate::ramsete::trajectory::Trajectory;
use crate::ramsete::Move;
use crate::ramsete::controller::Gains;
use crate::ticker::Ticker;
use crate::time::{Duration, Instant};

/// A clock whose sleeps finish immediately by jumping time to the deadline.
#[derive(Clone, Default)]
struct JumpClock(Rc<Cell<Duration>>);

impl Clock for JumpClock {
    fn now(&self) -> Instant {
        Instant::from_epoch(self.0.get())
    }
    fn sleep_until(&self, deadline: Instant) -> impl Future<Output = ()> {
        if deadline.since_epoch() > self.0.get() {
            self.0.set(deadline.since_epoch());
        }
        core::future::ready(())
    }
}

fn block_on<F: Future>(f: F) -> F::Output {
    let mut f = pin!(f);
    let mut cx = Context::from_waker(Waker::noop());
    loop {
        if let Poll::Ready(v) = f.as_mut().poll(&mut cx) {
            return v;
        }
    }
}

#[test]
fn ticker_runs_on_a_fixed_grid_and_reanchors_after_overrun() {
    let clock = JumpClock::default();
    let mut t = Ticker::new(&clock, Duration::from_millis(10));
    block_on(t.tick());
    assert_eq!(clock.now().since_epoch(), Duration::from_millis(10));
    block_on(t.tick());
    assert_eq!(clock.now().since_epoch(), Duration::from_millis(20));
    // Work overran by 25 ms: the next tick is a full period after "now", not a burst.
    clock.0.set(Duration::from_millis(55));
    block_on(t.tick()); // deadline 30 ms already passed -> returns, re-anchors to 65
    block_on(t.tick());
    assert_eq!(clock.now().since_epoch(), Duration::from_millis(65));
}

#[test]
fn profile_starts_and_ends_at_rest_within_limits() {
    let lim = Limits { v_max: 1.3, a_max: 2.5, jerk_time: 0.1 };
    let p = Profile::new(1.2192, 0.0, 0.0, &lim);
    let v: alloc::vec::Vec<f64> = p.speeds().collect();
    assert_eq!(v[0], 0.0);
    assert!(v.last().unwrap().abs() < 1e-12);
    assert!(v.iter().all(|&s| s <= lim.v_max + 1e-9));
}

#[test]
fn straight_48_trajectory_ends_on_target() {
    let mut traj = Trajectory::new();
    let mv = Move::to(0.0, 48.0, 0.0);
    assert!(traj.path(Pose::ORIGIN, mv.target(), false, 0.0, 0.0, &mv.limits(), &Gains::CONFIG).is_ok());
    let last = traj.samples().last().copied().unwrap();
    assert!((last.y - 48.0 * 0.0254).abs() < 1e-3, "ends at y = {} m", last.y);
    assert!(last.x.abs() < 1e-9 && last.v.abs() < 1e-9);
    assert!(traj.samples().iter().all(|s| s.omega.abs() < 1e-9));
}

#[test]
fn angular_feedforward_applies_on_forward_curves() {
    use crate::ramsete::controller::{Ff, drive_volts};
    // A per-wheel-only model cancels the two kS terms whenever both wheels drive forward, so a
    // curve gets no static-friction help. The angular channel must add kS_ang there.
    let g = Gains { ks_ang: 1.2, kv_ang: 1.8, ka_ang: 0.3, kp: 0.0, ..Gains::CONFIG };
    let ff = Ff { v: 1.0, omega: 0.5, a: 0.0, alpha: 2.0 };
    let (l, r, lt, rt) = drive_volts(&g, (1.0, 0.5), ff, (None, None));
    assert!(lt > 0.0 && rt > 0.0, "both wheels forward");
    let v_ang = 0.5 * (l - r);
    assert!((v_ang - (1.2 + 1.8 * 0.5 + 0.3 * 2.0)).abs() < 1e-9, "V_ang = {v_ang}");
    let v_lin = 0.5 * (l + r);
    assert!((v_lin - (g.ks + g.kv * 1.0)).abs() < 1e-9, "V_lin = {v_lin}");

    // Straight: no angular volts at all, and tiny heading corrections get only a ramped kS.
    let (l, r, ..) = drive_volts(&g, (1.0, 0.0), Ff { v: 1.0, ..Ff::default() }, (None, None));
    assert_eq!(l, r);
    let (l, r, ..) = drive_volts(&g, (1.0, 0.001), Ff { v: 1.0, omega: 0.001, ..Ff::default() }, (None, None));
    assert!(0.5 * (l - r) < 0.05, "no kS flick for a 0.001 rad/s correction");
}

#[test]
fn trajectory_leaves_voltage_headroom_on_curves() {
    use crate::config::PATH_VOLTS;
    use crate::ramsete::controller::{Ff, drive_volts};
    // The cruise feedforward on the outer wheel must fit in PATH_VOLTS, so feedback has the
    // rest of the 12 V to correct with.
    let g = Gains { kp: 0.0, ..Gains::CONFIG };
    for mv in [Move::to(24.0, 48.0, 90.0), Move::to(0.0, 48.0, 0.0), Move::to(-30.0, 20.0, -120.0)] {
        let mut traj = Trajectory::new();
        assert!(traj.path(Pose::ORIGIN, mv.target(), false, 0.0, 0.0, &mv.limits(), &g).is_ok());
        for s in traj.samples() {
            let ff = Ff { v: s.v, omega: s.omega, ..Ff::default() };
            let (l, r, ..) = drive_volts(&g, (s.v, s.omega), ff, (None, None));
            // 0.5%: the cap uses the curvature at 64 arc-table points and the profile is rescaled
            // by well under 1% to land on the exact distance.
            assert!(l.abs().max(r.abs()) <= PATH_VOLTS * 1.005, "{} V at v {} omega {}", l.max(r), s.v, s.omega);
        }
    }
}

#[test]
fn trajectory_interpolates_between_samples() {
    let mut traj = Trajectory::new();
    let mv = Move::to(24.0, 48.0, 90.0);
    assert!(traj.path(Pose::ORIGIN, mv.target(), false, 0.0, 0.0, &mv.limits(), &Gains::CONFIG).is_ok());
    let s = traj.samples();
    let (a, b, mid) = (s[50], s[51], traj.at(50.5));
    assert!((mid.x - 0.5 * (a.x + b.x)).abs() < 1e-12 && (mid.v - 0.5 * (a.v + b.v)).abs() < 1e-12);
    assert_eq!(traj.at(50.0).x, a.x);
    let last = *s.last().unwrap();
    assert_eq!(traj.at(1e9).x, last.x, "clamped to the end");
}

#[test]
fn calib_summary_flags_bad_fits_and_never_invents_values() {
    use crate::auton::fit::{Ff, Summary};
    let mut text = alloc::string::String::new();
    // Nothing measured: every number must say so.
    Summary::default().write(&mut text).unwrap();
    assert!(!text.contains("pub const WHEEL_KS"), "{text}");
    for key in ["WHEEL_KS", "TURN_KV", "DRIVE_LAG_S", "DRIVE_TRACK_WIDTH_IN", "linear.kA", "motor.tau_s"] {
        assert!(text.lines().any(|l| l.contains(key) && l.contains("NOT MEASURED — retest")), "{key}: {text}");
    }
    // Poor fits: warnings, not silent numbers.
    let poor = Ff { ks: 0.9, kv: 8.2, ka: 0.8, r2_vel: 0.85, r2_acc: 0.1, n_ramp: 100, n_step: 50 };
    let good = Ff { r2_vel: 0.99, r2_acc: 0.9, ..poor };
    let mut text = alloc::string::String::new();
    Summary { linear: Some(poor), angular: Some(good), ..Summary::default() }.write(&mut text).unwrap();
    assert!(text.contains("WARNING: linear velocity R^2 0.850 < 0.9"), "{text}");
    assert!(text.contains("WARNING: linear acceleration R^2 0.100 < 0.2"), "{text}");
    assert!(!text.contains("WARNING: angular"), "{text}");
    assert!(text.contains("pub const WHEEL_KS: f64 = 0.9000;"), "{text}");
}

#[test]
fn calib_print_lane_keeps_straight_tests_in_10_ft() {
    use crate::auton::calib::{
        LANE_IN, LANE_MARGIN_IN, LANE_MID_IN, PRINT_PLAN, PrintStep, Profile, ROBOT_LENGTH_IN, Test, Travel,
    };
    assert!(LANE_MARGIN_IN * 2.0 + ROBOT_LENGTH_IN + LANE_IN <= 120.0);
    let lane = Profile::PRINT.travel;
    // Facing down the lane: forward tests cut at the far end, reverse tests at the start.
    assert!(!lane.cut(Test::RampFwd, 50.0, LANE_IN - 1.0, false));
    assert!(lane.cut(Test::StepFwd, 10.0, LANE_IN, false));
    assert!(!lane.cut(Test::RampRev, -50.0, 1.0, false));
    assert!(lane.cut(Test::StepRev, -5.0, 0.0, false));
    // Facing back up the lane it's the other way round.
    assert!(lane.cut(Test::RampRev, -60.0, LANE_IN, true));
    assert!(!lane.cut(Test::RampRev, -59.0, LANE_IN - 1.0, true));
    assert!(lane.cut(Test::StepFwd, 60.0, 0.0, true));
    assert!(!lane.cut(Test::StepFwd, 59.0, 1.0, true));
    // In-place tests never cut on travel.
    assert!(!lane.cut(Test::Spin, 500.0, 500.0, false));
    // CALIB_ALL / single tests keep their per-test 6 ft cut.
    assert_eq!(Profile::FIELD.travel, Travel::PerTest(72.0));
    assert!(Profile::FIELD.travel.cut(Test::RampRev, -72.0, -200.0, false));
    // The plan: every test once facing down the lane, the straight ones again facing back,
    // in-place tests at the lane middle, and it ends at the start facing down for the validation.
    let runs = |back: bool| PRINT_PLAN.iter().filter(|s| matches!(s, PrintStep::Run { back: b, .. } if *b == back)).count();
    assert_eq!((runs(false), runs(true)), (7, 4));
    assert!(PRINT_PLAN.contains(&PrintStep::Go { lane_in: LANE_MID_IN, back: false }));
    assert!(PRINT_PLAN.ends_with(&[PrintStep::Go { lane_in: 0.0, back: true }, PrintStep::Face { back: false }, PrintStep::Validate]));
}
