//! Command-line flags shared by `sim` and `viz`. Every flag is optional; with none, both run
//! `AUTON` (core/src/autons.rs) (the routine the robot's `autonomous()` runs) at 1x, seed 42,
//! noise off.

use std::path::PathBuf;

use v2_core::auton::Routine;

use crate::sim;

pub const USAGE: &str = "\
usage: cargo run -p sim [-- options]          opens the visualizer and runs the auton
       cargo run -p sim -- --headless         same run, no window: trace table on stdout
       cargo run -p sim --bin viz             visualizer, waiting for Run Auto

All options are overrides; the defaults are what the no-argument run uses.
  --auton <name>      routine from the auton registry (default: the selected AUTON)
  --seed <n>          RNG seed for sensor noise (default 42)
  --noise             turn on the sensor noise from the params file (default off)
  --trace <file.csv>  also write the full 10 ms trace as CSV
  --headless          no window (sim binary only)
  --params <file>     physics parameters (default sim/sim_params.json)
  --speed <1|4>       visualizer playback speed (default 1)
  --replay <file.csv> visualizer: open a recorded trace instead
  --list              list the registry's routines and exit
headless only: --max-time <s> (30), --tail <s> (0.5), --print-every <s> (0.1, 0 = off), --quiet
visualizer checks: --debug, --start-at <s>, --screenshot <file.png> [--frames <n>]";

pub struct Args {
    /// `None` = `AUTON` (core/src/autons.rs).
    pub auton: Option<String>,
    pub seed: u64,
    pub noise: bool,
    pub trace: Option<PathBuf>,
    pub headless: bool,
    pub params: Option<PathBuf>,
    pub speed: f64,
    pub replay: Option<PathBuf>,
    pub list: bool,
    pub max_time: f64,
    pub tail: f64,
    pub print_every: f64,
    pub quiet: bool,
    pub debug: bool,
    pub start_at: f64,
    pub screenshot: Option<String>,
    pub frames: u32,
}

impl Default for Args {
    fn default() -> Self {
        let o = sim::Options::default();
        Self {
            auton: None,
            seed: o.seed,
            noise: o.noise,
            trace: None,
            headless: false,
            params: None,
            speed: 1.0,
            replay: None,
            list: false,
            max_time: 30.0,
            tail: 0.5,
            print_every: 0.1,
            quiet: false,
            debug: false,
            start_at: 0.0,
            screenshot: None,
            frames: 3,
        }
    }
}

impl Args {
    /// Parse the process arguments. `Err("")` means `--help`.
    pub fn parse() -> Result<Self, String> {
        let mut a = Self::default();
        let mut it = std::env::args().skip(1);
        while let Some(arg) = it.next() {
            let mut val = || it.next().ok_or_else(|| format!("{arg} needs a value"));
            let num = |s: String| s.parse::<f64>().map_err(|_| format!("`{s}` is not a number"));
            match arg.as_str() {
                "--auton" => a.auton = Some(val()?),
                "--seed" => {
                    let s = val()?;
                    a.seed = s.parse().map_err(|_| format!("--seed: `{s}` is not a whole number"))?;
                }
                "--noise" => a.noise = true,
                "--trace" => a.trace = Some(val()?.into()),
                "--headless" => a.headless = true,
                "--params" => a.params = Some(val()?.into()),
                "--speed" => a.speed = num(val()?)?,
                "--replay" => a.replay = Some(val()?.into()),
                "--list" => a.list = true,
                "--max-time" => a.max_time = num(val()?)?,
                "--tail" => a.tail = num(val()?)?,
                "--print-every" => a.print_every = num(val()?)?,
                "--quiet" => a.quiet = true,
                "--debug" => a.debug = true,
                "--start-at" => a.start_at = num(val()?)?,
                "--screenshot" => a.screenshot = Some(val()?),
                "--frames" => {
                    let s = val()?;
                    a.frames = s.parse().map_err(|_| format!("--frames: `{s}` is not a whole number"))?;
                }
                "-h" | "--help" => return Err(String::new()),
                other => return Err(format!("unknown argument `{other}`")),
            }
        }
        Ok(a)
    }

    /// The routine to run: `--auton`, else `AUTON` (core/src/autons.rs).
    pub fn routine(&self) -> Result<Routine, String> {
        match &self.auton {
            Some(name) => sim::routine_named(name),
            None => sim::default_routine(),
        }
    }

    pub fn options(&self) -> sim::Options {
        sim::Options { seed: self.seed, noise: self.noise, echo_log: !self.quiet }
    }

    pub fn load_params(&self) -> Result<crate::Params, String> {
        self.params.as_deref().map_or_else(crate::Params::load_default, crate::Params::load)
    }
}

/// `--list`: the registry, marking what the sim can run and the default.
pub fn print_list() {
    for &r in Routine::ALL {
        let default = if r == v2_core::autons::AUTON { "  <- selected (autons.rs)" } else { "" };
        let note = if r.robot_only() { "robot only (SD card)" } else { "runs in sim" };
        println!("{:<15} {note}{default}", r.name());
    }
}

/// Parse, or print usage and exit.
pub fn parse_or_exit() -> Args {
    match Args::parse() {
        Ok(a) => {
            if a.list {
                print_list();
                std::process::exit(0);
            }
            a
        }
        Err(e) => {
            if !e.is_empty() {
                eprintln!("error: {e}\n");
            }
            eprintln!("{USAGE}");
            std::process::exit(if e.is_empty() { 0 } else { 2 });
        }
    }
}
