//! 2496Z simulator (host only). Runs the robot's own `v2-core` control code (autons, Ramsete,
//! corrector, odometry) against a differential-drive physics model. Odometry only ever sees
//! simulated tracking-wheel and IMU readings, never the true pose.
//!
//! - `params`   `sim_params.json` (every physical number; placeholders until CALIB)
//! - `physics`  the drive model (there is no physics engine; this is it)
//! - `world`    true body + sensor sampling and noise
//! - `hal`      `v2_core::hal` trait impls for the sim
//! - `exec`     deterministic single-threaded executor (stands in for vexide's)
//! - `sim`      wires it all together like `Robot::new`, runs it, records the trace
//! - `trace`    CSV trace format (written by the CLI, replayed by the visualizer)
//! - `cli`      flags shared by both binaries (all optional)
//! - `headless` the no-window run (`--headless`)
//! - `viz`      the 2D visualizer
//!
//! The only routines it runs are the ones in core's auton registry (`v2_core::auton::Routine`),
//! through `Bot::run_routine`, the same call the robot's `autonomous()` makes.

#[cfg(target_os = "vexos")]
compile_error!("the simulator is host-only; it must never be built for the V5 brain");

pub mod calib;
pub mod cli;
pub mod exec;
pub mod hal;
pub mod headless;
pub mod params;
pub mod physics;
pub mod refit;
pub mod rng;
pub mod sim;
pub mod trace;
pub mod viz;
pub mod world;

pub use params::Params;
pub use sim::{Options, Sim};
