//! CALIB_PRINT's on-brain fitter (`v2_core::auton::fit`) against the sim physics, whose numbers
//! are known: the fit has to recover them. Plus: the sim with the measured `sim_params.json`
//! has to reproduce the real robot run they came from.

use sim::{Options, Params};
use v2_core::config;

/// The fitter checks run on a fixed plant (`Params::test_plant`), not on `sim_params.json`,
/// with the motor lag the fitter assumes (`DRIVE_LAG_S`: it fits kA given that lag).
fn known() -> Params {
    let mut p = Params::test_plant().unwrap();
    p.motor.tau_s.value = config::DRIVE_LAG_S;
    p
}

/// `kA + tau*kV`: the effective inertia, all a run can measure (lag and kA/kV trade off).
fn effective_ka(ka: f64, kv: f64, tau: f64) -> f64 {
    ka + tau * kv
}

fn close(name: &str, got: f64, want: f64, tol: f64) {
    assert!((got - want).abs() <= tol * want.abs().max(1e-9), "{name}: fitted {got:.4}, sim has {want:.4}");
}

fn check(p: &Params, opts: &Options) {
    let s = sim::calib::run_print(p.clone(), opts);
    let (lin, ang) = (s.linear.expect("linear fit"), s.angular.expect("angular fit"));
    close("linear kS", lin.ks, p.linear.kS.value, 0.03);
    close("linear kV", lin.kv, p.linear.kV.value, 0.03);
    close("linear kA", lin.ka, p.linear.kA.value, 0.05);
    close("angular kS", ang.ks, p.angular.kS.value, 0.03);
    close("angular kV", ang.kv, p.angular.kV.value, 0.03);
    close("angular kA", ang.ka, p.angular.kA.value, 0.05);
    assert_eq!(s.tau_s, Some(config::DRIVE_LAG_S), "tau is config's, not fitted");
    close("track width", s.spin.unwrap().track_in, p.drivetrain.track_width_in.value, 0.01);
    assert!(lin.r2_vel > 0.99 && lin.r2_acc > 0.9 && ang.r2_vel > 0.99 && ang.r2_acc > 0.9);
    // The sim's traction limit clips the 7 V step: it must be found, not fitted into kA.
    close("traction limit", s.traction_limit.expect("traction limit found"), p.motor.max_accel_mps2.value, 0.03);
    let (x, y, _) = s.validation.straight.unwrap();
    assert!(x.abs() < 0.5 && (y - 48.0).abs() < 2.0, "straight validation ended at ({x}, {y})");
    assert!((s.validation.turn_deg.unwrap() - 90.0).abs() < 5.0, "turn {:?}", s.validation.turn_deg);
}

#[test]
fn fit_recovers_the_sim_params() {
    check(&known(), &Options::default());
}

#[test]
fn fit_holds_up_under_sensor_noise() {
    check(&known(), &Options { noise: true, seed: 7, ..Options::default() });
}

#[test]
fn fit_does_not_call_an_untraction_limited_step_slipping() {
    let mut p = known();
    p.motor.max_accel_mps2.value = 0.0;
    let s = sim::calib::run_print(p.clone(), &Options::default());
    assert!(s.traction_limit.is_none());
    close("linear kA", s.linear.unwrap().ka, p.linear.kA.value, 0.05);
}

/// A lag and inertia can't be told apart (the Dec 4 robot runs fitted tau 0.15 / kA 0.08, the
/// sim tau 0.01 / kA 0.96: the same robot). Drives that split the same effective inertia
/// differently must fit the same kA, the one that goes with config's lag.
#[test]
fn fit_measures_the_effective_inertia_whatever_the_lag() {
    let base = Params::load_default().unwrap();
    let (ka, kv, tau) = (base.linear.kA.value, base.linear.kV.value, base.motor.tau_s.value);
    let eff = effective_ka(ka, kv, tau);
    for lag in [0.0, 0.01, 0.05, 0.15] {
        let mut p = base.clone();
        p.motor.tau_s.value = lag;
        p.motor.max_accel_mps2.value = 0.0; // no cap: it rounds the step start (reads as inertia)
        p.linear.kA.value = eff - lag * kv;
        p.angular.kA.value = effective_ka(base.angular.kA.value, base.angular.kV.value, tau) - lag * base.angular.kV.value;
        let s = sim::calib::run_print(p.clone(), &Options::default());
        let (lin, ang) = (s.linear.unwrap(), s.angular.unwrap());
        let at = format!("lag {lag} s");
        close(&format!("{at}: linear effective kA"), effective_ka(lin.ka, lin.kv, config::DRIVE_LAG_S), eff, 0.08);
        let ang_eff = effective_ka(base.angular.kA.value, base.angular.kV.value, tau);
        close(&format!("{at}: angular effective kA"), effective_ka(ang.ka, ang.kv, config::DRIVE_LAG_S), ang_eff, 0.12);
        assert!(lin.ka > 0.0 && lin.r2_acc > 0.8, "{at}: kA {:.3}, R^2 acc {:.3}", lin.ka, lin.r2_acc);
    }
}

/// `sim_params.json` came from CALIB_PRINT on the robot, Dec 4, 2026, third run
/// (sim/calib_runs/2026-12-04c_calib_print.txt). Running the same routine on the sim must give
/// back what the robot's fit printed for the numbers it measures directly, and what the robot
/// measured in the 7 V steps (lag and kA are matched to those, not fitted: see the fitter docs).
#[test]
fn sim_reproduces_the_dec_4_robot_run() {
    let p = Params::load_default().unwrap();
    let (s, text) = sim::calib::run_print_text(p.clone(), &Options::default());
    let (lin, ang) = (s.linear.unwrap(), s.angular.unwrap());
    close("linear kS", lin.ks, 1.279, 0.02);
    close("linear kV", lin.kv, 6.265, 0.02);
    close("angular kS", ang.ks, 2.210, 0.02);
    close("angular kV", ang.kv, 1.038, 0.02);
    close("track width", s.spin.unwrap().track_in, 12.32, 0.01);
    close("peak acceleration", s.max_accel_seen.unwrap(), 3.66, 0.04);
    assert!(s.traction_limit.is_none(), "the robot's steps weren't traction-limited");
    // kA fitted from the sim (whose truth is known) comes back: the fitter assumes config's lag.
    close("linear kA", lin.ka, p.linear.kA.value, 0.03);
    close("angular kA", ang.ka, p.angular.kA.value, 0.05);
    // The 7 V steps, from the terminal lines: travel at 1 s and 2 s (robot: 27.5-28.2 and
    // 62.4-64.4 in over the four steps) and t63 (robot 0.20-0.24 s).
    let travel = |at: &str| -> Vec<f64> {
        text.lines()
            .filter(|l| l.starts_with("CALIB_STEP_") && l.contains(&format!(" t={at} s ")))
            .map(|l| l.split("travel=").nth(1).unwrap().trim_end_matches(" in").parse::<f64>().unwrap().abs())
            .collect()
    };
    for (at, lo, hi) in [("1.0", 27.0, 29.0), ("2.0", 62.0, 65.0)] {
        let t = travel(at);
        assert_eq!(t.len(), 4, "four steps");
        assert!(t.iter().all(|&x| (lo..=hi).contains(&x)), "step travel at {at} s: {t:?}, robot {lo}-{hi}");
    }
    let t63: Vec<f64> = text.lines()
        .filter(|l| l.starts_with("CALIB_STEP_") && l.contains("t63 "))
        .map(|l| l.split("t63 ").nth(1).unwrap().split('s').next().unwrap().parse().unwrap())
        .collect();
    assert!(t63.iter().all(|&t| (0.19..=0.25).contains(&t)), "t63 {t63:?}");
}

/// The straight tests run facing both ways down the lane, so the fit can tell the robot needing
/// more volts forward from a sloping floor. The lane starts facing field +Y, so a +Y uphill
/// floor makes the far end higher.
#[test]
fn fit_separates_robot_asymmetry_from_floor_slope() {
    for (fwd_extra, slope_deg) in [(0.3, 0.0), (0.0, 0.8), (0.3, -0.8)] {
        let mut p = Params::load_default().unwrap();
        p.direction.linear_fwd_extra_v.value = fwd_extra;
        p.direction.floor_slope_deg.value = slope_deg;
        let s = sim::calib::run_print(p.clone(), &Options::default());
        let d = s.direction.expect("both directions ran");
        let at = format!("robot {fwd_extra} V, slope {slope_deg} deg");
        assert!((d.robot_fwd_v - fwd_extra).abs() < 0.05, "{at}: robot {:.3} V", d.robot_fwd_v);
        assert!((d.slope_deg.unwrap() - slope_deg).abs() < 0.15, "{at}: slope {:.2} deg", d.slope_deg.unwrap());
        // The shared fit stays on the average.
        close("linear kS", s.linear.unwrap().ks, p.linear.kS.value, 0.04);
    }
}

/// The raw dump is enough to redo the fit offline: refit a sim run's terminal text and get the
/// on-run fit back (every other sample, so not bit-identical).
#[test]
fn refit_of_the_raw_dump_matches_the_on_run_fit() {
    let (s, text) = sim::calib::run_print_text(known(), &Options::default());
    let r = sim::refit::refit(&text).expect("refit parses the sim's terminal text");
    let (a, b) = (s.linear.unwrap(), r.linear.unwrap());
    close("refit linear kS", b.ks, a.ks, 0.02);
    close("refit linear kV", b.kv, a.kv, 0.02);
    close("refit linear kA", b.ka, a.ka, 0.05);
    let (a, b) = (s.angular.unwrap(), r.angular.unwrap());
    close("refit angular kS", b.ks, a.ks, 0.02);
    close("refit angular kV", b.kv, a.kv, 0.02);
    close("refit angular kA", b.ka, a.ka, 0.05);
    close("refit track", r.spin.unwrap().track_in, s.spin.unwrap().track_in, 0.005);
    assert!(r.direction.is_some() && r.pod_over_motor.is_some());
    assert_eq!(r.validation.turn_deg.map(|t| (t * 10.0).round()), s.validation.turn_deg.map(|t| (t * 10.0).round()));
    assert!(r.validation.straight.is_some());
}

/// The Dec 4 capture lost most of the dump over the terminal link: chunks of lines dropped,
/// and lines spliced into each other where a chunk was lost mid-line. Every damaged row has to
/// be rejected (checksum), and the fit from the rows that arrived has to stay usable.
#[test]
fn refit_survives_a_lossy_terminal_link() {
    let (s, text) = sim::calib::run_print_text(known(), &Options::default());
    // Keep a 20-line chunk, drop the next 40, gluing the last kept line onto a half of the
    // first line after the gap (like `1.600,...,346.900,3.000,31.200,...` in the capture).
    let lines: Vec<&str> = text.lines().collect();
    let mut lossy = String::new();
    for (n, chunk) in lines.chunks(60).enumerate() {
        let kept = &chunk[..chunk.len().min(20)];
        for (j, l) in kept.iter().enumerate() {
            lossy.push_str(l);
            if j + 1 == kept.len() && n % 2 == 0 && chunk.len() > 30 {
                lossy.push_str(&chunk[30][chunk[30].len() / 2..]); // spliced: must fail its checksum
            }
            lossy.push('\n');
        }
    }
    let p = sim::refit::parse(&lossy).unwrap();
    assert!(p.bad_rows > 0, "the spliced lines are rejected");
    let all = sim::refit::parse(&text).unwrap();
    assert!(p.good_rows < all.good_rows / 2);
    // Every row that got through is a real row of its log, unchanged.
    for ((t, b, rows), (t0, b0, full)) in p.logs.iter().zip(&all.logs) {
        assert_eq!((t, b), (t0, b0));
        for r in rows {
            let key = |o: &v2_core::auton::fit::Sample| (o.t, o.volts_left, o.pos_left_deg, o.pos_right_deg, o.vertical_deg);
            assert!(full.iter().any(|o| key(o) == key(r)), "row at t={} is not in the full dump", r.t);
        }
    }
    let r = sim::refit::fit(&p);
    let (a, b) = (s.linear.unwrap(), r.linear.unwrap());
    close("lossy linear kS", b.ks, a.ks, 0.10);
    close("lossy linear kV", b.kv, a.kv, 0.10);
    close("lossy linear kA", b.ka, a.ka, 0.25);
}

/// The left side runs ahead in open loop on the robot (every straight test drifts ~8 deg per
/// 60 in, clockwise forward, counter-clockwise in reverse; the spin's left motors turn 13.6%
/// further). With the fitted friction imbalance and coupled scrub (`friction.*`), the sim does
/// the same, and the fit is unchanged.
#[test]
fn coupled_friction_reproduces_the_robot_drift() {
    let mut p = Params::load_default().unwrap();
    p.friction.scrub_fade_m.value = 0.8;
    let (s, text) = sim::calib::run_print_text(p.clone(), &Options::default());
    // Heading change from one straight test's end to the next one's (the robot only drives
    // straight in between): forward drifts clockwise, reverse counter-clockwise.
    let straight = |n: &str| n.starts_with("CALIB_STEP_") || n.starts_with("CALIB_RAMP_");
    let mut prev: Option<(String, f64)> = None;
    let mut checked = 0;
    for l in text.lines().filter(|l| l.starts_with("CALIB_") && l.contains(" end ") && l.contains("pose (")) {
        let h: f64 = l.split(") in, ").nth(1).unwrap().split_whitespace().next().unwrap().parse().unwrap();
        let name = l.split_whitespace().next().unwrap().to_string();
        if let Some((p, h0)) = prev.as_ref().filter(|(p, _)| straight(p) && straight(&name)) {
            let d = (h - h0 + 540.0).rem_euclid(360.0) - 180.0;
            let (lo, hi) = if name.contains("_FWD") { (5.0, 11.0) } else { (-11.0, -5.0) };
            assert!((lo..=hi).contains(&d), "{p} -> {name}: heading moved {d:.1} deg (robot +7..9 forward, -6..-8 reverse)");
            checked += 1;
        }
        prev = Some((name, h));
    }
    assert_eq!(checked, 6, "six straight tests follow another straight test");
    let motor = text.lines().find_map(|l| l.split("motor L").nth(1)).unwrap();
    let (l, r) = motor.split_once(" R").unwrap();
    let ratio = l.parse::<f64>().unwrap() / -r.trim().parse::<f64>().unwrap();
    assert!((ratio - 1.136).abs() < 0.03, "spin left/right motor travel {ratio:.3}, robot 1.136");
    let lin = s.linear.unwrap();
    close("linear kS", lin.ks, 1.279, 0.02);
    close("linear kV", lin.kv, 6.265, 0.02);
}
