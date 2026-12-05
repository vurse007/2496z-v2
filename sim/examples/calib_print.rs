//! `cargo run -p sim --example calib_print`: run CALIB_PRINT's tests on the sim physics and
//! print the summary block the robot prints, next to the `sim_params.json` values it should
//! recover. Checks the on-brain fitter; it does not replace running CALIB on the robot.

use sim::{Options, Params};

fn main() {
    // PARAMS=<path>: a different params file (e.g. a candidate being matched to a robot run).
    let mut p = match std::env::var("PARAMS") {
        Ok(path) => Params::load(std::path::Path::new(&path)).expect("PARAMS file"),
        Err(_) => Params::load_default().expect("sim_params.json"),
    };
    // NO_ACCEL_CAP=1: remove the traction limit, to check kA/tau on a drive that has none.
    if std::env::var("NO_ACCEL_CAP").is_ok() {
        p.motor.max_accel_mps2.value = 0.0;
    }
    if let Some(t) = std::env::var("TAU").ok().and_then(|s| s.parse().ok()) {
        p.motor.tau_s.value = t;
    }
    println!(
        "sim truth: linear kS {} kV {} kA {} | angular kS {} kV {} kA {} | tau {} | track {} in | max vel {} | max accel {}",
        p.linear.kS.value, p.linear.kV.value, p.linear.kA.value, p.angular.kS.value, p.angular.kV.value,
        p.angular.kA.value, p.motor.tau_s.value, p.drivetrain.track_width_in.value, p.motor.max_vel_mps.value,
        p.motor.max_accel_mps2.value
    );
    // NOISE=<seed>: sensor noise on (pod/IMU/motor-velocity noise from sim_params.json).
    let opts = match std::env::var("NOISE").ok().and_then(|s| s.parse().ok()) {
        Some(seed) => Options { noise: true, seed, ..Options::default() },
        None => Options::default(),
    };
    // Prints the robot's terminal lines, summary and raw dump.
    print!("{}", sim::calib::run_print_text(p, &opts).1);
    println!("CALIB DONE");
}
