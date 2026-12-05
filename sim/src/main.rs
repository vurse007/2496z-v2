//! `cargo run -p sim`: opens the visualizer and runs `AUTON` (core/src/autons.rs) (the routine the robot's
//! `autonomous()` runs) at 1x, seed 42, noise off. `--headless` does the same run without a
//! window and prints the trace to stdout. All flags are optional overrides (`--help`).

use std::process::ExitCode;

fn main() -> ExitCode {
    let args = sim::cli::parse_or_exit();
    if args.headless {
        sim::headless::run(&args)
    } else {
        sim::viz::run(args, true)
    }
}
