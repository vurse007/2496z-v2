//! CALIB_PRINT's on-brain fitter (`v2_core::auton::fit`) against the sim physics, whose numbers
//! are known: the fit has to recover `sim_params.json`.

use sim::{Options, Params};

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
    assert!((s.tau_s.unwrap() - p.motor.tau_s.value).abs() <= 0.006, "tau {:?}", s.tau_s);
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
    check(&Params::load_default().unwrap(), &Options::default());
}

#[test]
fn fit_holds_up_under_sensor_noise() {
    check(&Params::load_default().unwrap(), &Options { noise: true, seed: 7, ..Options::default() });
}

#[test]
fn fit_does_not_call_an_untraction_limited_step_slipping() {
    let mut p = Params::load_default().unwrap();
    p.motor.max_accel_mps2.value = 0.0;
    let s = sim::calib::run_print(p.clone(), &Options::default());
    assert!(s.traction_limit.is_none());
    close("linear kA", s.linear.unwrap().ka, p.linear.kA.value, 0.05);
}
