//! `cargo run -p sim --bin viz`: the visualizer, opened on `AUTON` (core/src/autons.rs) at its start pose,
//! waiting for Run Auto. Same optional flags as `sim` (`--help`).

use std::process::ExitCode;

fn main() -> ExitCode {
    sim::viz::run(sim::cli::parse_or_exit(), false)
}
