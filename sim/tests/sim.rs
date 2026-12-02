//! End-to-end: the core autons on the sim physics.

use sim::{Mode, Options, Params, Sim, trace};

fn run(auton: &str, opts: &Options, edit: impl FnOnce(&mut Params)) -> Sim {
    let mut params = Params::load_default().expect("sim_params.json loads");
    edit(&mut params);
    let mut sim = Sim::new(params, Mode::Auton(auton.into()), opts).unwrap();
    assert!(sim.run_auton(30.0, 0.5), "{auton} finished");
    sim
}

fn csv(sim: &Sim) -> String {
    sim.trace.iter().map(trace::Row::csv_line).collect::<Vec<_>>().join("\n")
}

#[test]
fn straight_48_lands_near_target() {
    let sim = run("straight_48", &Options::default(), |_| {});
    let end = sim.trace.last().unwrap();
    assert!(end.true_x.abs() < 0.5 && (end.true_y - 48.0).abs() < 1.0, "ended at ({}, {})", end.true_x, end.true_y);
    // 10 ms rows from t = 0.
    assert_eq!(sim.trace[1].t, 0.01);
}

#[test]
fn noise_off_is_deterministic() {
    let a = run("phase_4", &Options::default(), |_| {});
    let b = run("phase_4", &Options { seed: 1234, ..Options::default() }, |_| {});
    assert_eq!(csv(&a), csv(&b), "seed must not matter with noise off");
}

#[test]
fn noise_is_reproducible_per_seed() {
    let opts = |seed| Options { seed, noise: true, ..Options::default() };
    let a = run("test_move", &opts(7), |_| {});
    let b = run("test_move", &opts(7), |_| {});
    let c = run("test_move", &opts(8), |_| {});
    assert_eq!(csv(&a), csv(&b));
    assert_ne!(csv(&a), csv(&c));
}

#[test]
fn odometry_sees_only_the_sensors() {
    // The physical pod wheel is 5% bigger than the code believes: the pod turns fewer degrees
    // per inch, so odometry must under-read the true distance. If odometry were fed the true
    // pose this would be zero.
    let sim = run("straight_48", &Options::default(), |p| p.pods.vertical_wheel_diameter_in.value *= 1.05);
    let end = sim.trace.last().unwrap();
    let expected = end.true_y / 1.05;
    assert!((end.odom_y - expected).abs() < 0.05, "odom {} vs {}", end.odom_y, expected);
    assert!(end.odom_err_in > 2.0);
}

#[test]
fn pod_offset_mismatch_shows_up_as_drift_when_turning() {
    // Physical vertical pod 3 in left of centre, code believes 0: turning makes it read travel
    // that never happened.
    let sim = run("test_move", &Options::default(), |p| p.pods.vertical_offset_in.value = 3.0);
    assert!(sim.trace.last().unwrap().odom_err_in > 0.5);
}

#[test]
fn trace_round_trips_through_csv() {
    let sim = run("straight_48", &Options::default(), |_| {});
    let mut buf = Vec::new();
    trace::write_csv(&mut buf, &sim.trace).unwrap();
    let back = trace::read_csv(std::str::from_utf8(&buf).unwrap()).unwrap();
    assert_eq!(back.len(), sim.trace.len());
    let (a, b) = (back.last().unwrap(), sim.trace.last().unwrap());
    assert!((a.true_y - b.true_y).abs() < 1e-5 && a.phase == b.phase);
}

#[test]
fn every_listed_auton_runs() {
    for (name, _) in sim::autons::AUTONS {
        run(name, &Options::default(), |_| {});
    }
}

#[test]
fn manual_mode_drives_forward() {
    let params = Params::load_default().unwrap();
    let mut sim = Sim::new(params, Mode::Manual, &Options::default()).unwrap();
    sim.input.set((127, 0));
    sim.run_until(1_000_000);
    let r = sim.snapshot();
    assert!(r.true_y > 10.0 && r.true_x.abs() < 1e-6, "({}, {})", r.true_x, r.true_y);
    assert!((r.odom_y - r.true_y).abs() < 1e-6);
}
