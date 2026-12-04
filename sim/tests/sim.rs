//! End-to-end: routines from core's auton registry on the sim physics.

use sim::{Options, Params, Sim, cli, trace};
use v2_core::auton::Routine;

fn run(routine: Routine, opts: &Options, edit: impl FnOnce(&mut Params)) -> Sim {
    let mut params = Params::load_default().expect("sim_params.json loads");
    edit(&mut params);
    let mut sim = Sim::new(params, routine, opts).unwrap();
    assert!(sim.run_auton(30.0, 0.5), "{} finished", routine.name());
    sim
}

fn csv(sim: &Sim) -> String {
    sim.trace.iter().map(trace::Row::csv_line).collect::<Vec<_>>().join("\n")
}

/// `config::AUTON`, or `TEST_MOVE` while `AUTON` is a robot-only CALIB routine.
fn default_routine() -> Routine {
    sim::sim::default_routine().unwrap_or(Routine::TEST_MOVE)
}

#[test]
fn no_flags_means_config_auton_seed_42_noise_off() {
    let args = cli::Args::default();
    assert_eq!(args.routine(), sim::sim::default_routine());
    if !v2_core::config::AUTON.robot_only() {
        assert_eq!(args.routine().unwrap(), v2_core::config::AUTON);
    }
    assert_eq!((args.seed, args.noise, args.speed, args.headless), (42, false, 1.0, false));
    assert!(args.trace.is_none());
    let o = args.options();
    assert_eq!((o.seed, o.noise), (Options::default().seed, Options::default().noise));
}

#[test]
fn only_registry_routines_and_never_calib() {
    let names: Vec<_> = sim::sim::runnable().map(Routine::name).collect();
    assert!(names.iter().all(|n| !n.starts_with("CALIB")), "{names:?}");
    assert!(sim::sim::routine_named("CALIB_ALL").is_err());
    assert!(sim::sim::routine_named("phase_2").is_err(), "phase tests are not in the registry");
    assert_eq!(sim::sim::routine_named("test_move").unwrap(), Routine::TEST_MOVE);
}

#[test]
fn starts_at_the_routines_start_pose() {
    let r = default_routine();
    let mut sim = Sim::new(Params::load_default().unwrap(), r, &Options::default()).unwrap();
    sim.run_until(0);
    let row = sim.snapshot();
    let p = r.start_pose();
    assert_eq!((row.true_x, row.true_y, row.odom_x, row.odom_y), (p.x, p.y, p.x, p.y));
    assert!(sim.trace.len() <= 1);
}

#[test]
fn default_auton_moves_and_finishes() {
    let sim = run(default_routine(), &Options::default(), |_| {});
    let end = sim.trace.last().unwrap();
    assert!(end.true_x.hypot(end.true_y) > 10.0, "the robot moved");
    assert_eq!(sim.trace[1].t, 0.01, "10 ms rows from t = 0");
}

#[test]
fn noise_off_is_deterministic() {
    let a = run(default_routine(), &Options::default(), |_| {});
    let b = run(default_routine(), &Options { seed: 1234, ..Options::default() }, |_| {});
    assert_eq!(csv(&a), csv(&b), "seed must not matter with noise off");
}

#[test]
fn noise_is_reproducible_per_seed() {
    let opts = |seed| Options { seed, noise: true, ..Options::default() };
    let a = run(default_routine(), &opts(7), |_| {});
    let b = run(default_routine(), &opts(7), |_| {});
    let c = run(default_routine(), &opts(8), |_| {});
    assert_eq!(csv(&a), csv(&b));
    assert_ne!(csv(&a), csv(&c));
}

#[test]
fn odometry_sees_only_the_sensors() {
    // The physical vertical pod wheel is 5% bigger than the code believes. With no pod offsets
    // and the heading from the IMU, odometry's whole path is the true path / 1.05. If odometry
    // were fed the true pose the two would match.
    let sim = run(default_routine(), &Options::default(), |p| p.pods.vertical_wheel_diameter_in.value *= 1.05);
    let end = sim.trace.last().unwrap();
    assert!((end.odom_x - end.true_x / 1.05).abs() < 0.1, "x odom {} true {}", end.odom_x, end.true_x);
    assert!((end.odom_y - end.true_y / 1.05).abs() < 0.1, "y odom {} true {}", end.odom_y, end.true_y);
    assert!(end.odom_err_in > 1.0);
}

#[test]
fn pod_offset_mismatch_shows_up_as_drift_when_turning() {
    let sim = run(default_routine(), &Options::default(), |p| p.pods.vertical_offset_in.value = 3.0);
    assert!(sim.trace.last().unwrap().odom_err_in > 0.5);
}

#[test]
fn trace_round_trips_through_csv() {
    let sim = run(default_routine(), &Options::default(), |_| {});
    let mut buf = Vec::new();
    trace::write_csv(&mut buf, &sim.trace).unwrap();
    let back = trace::read_csv(std::str::from_utf8(&buf).unwrap()).unwrap();
    assert_eq!(back.len(), sim.trace.len());
    let (a, b) = (back.last().unwrap(), sim.trace.last().unwrap());
    assert!((a.true_y - b.true_y).abs() < 1e-5 && a.phase == b.phase);
}

#[test]
fn every_runnable_routine_runs() {
    for r in sim::sim::runnable() {
        run(r, &Options::default(), |_| {});
    }
}
