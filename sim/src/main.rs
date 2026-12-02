//! Headless simulator.
//!
//! ```text
//! cargo run -p sim -- --auton straight_48 --seed 42 --trace out.csv
//! ```
//!
//! Runs the auton's `v2-core` code against the physics in `sim_params.json`, prints the code's
//! own log lines and a trace table, and writes the full 10 ms trace as CSV.

use std::path::PathBuf;
use std::process::ExitCode;

use sim::{Mode, Options, Params, Sim, autons, trace};

const USAGE: &str = "\
usage: sim --auton <name> [options]

  --auton <name>      auton to run (see --list)
  --seed <n>          RNG seed for sensor noise (default 42)
  --trace <file.csv>  write the full 10 ms trace
  --params <file>     physics parameters (default sim/sim_params.json)
  --noise             turn on the sensor noise in the params file (off = fully deterministic)
  --max-time <s>      stop the auton after this long (default 30)
  --tail <s>          keep simulating this long after the auton ends (default 0.5)
  --print-every <s>   trace table interval on stdout, 0 = off (default 0.1)
  --quiet             no log lines or table, just the summary
  --list              list the autons";

struct Args {
    auton: Option<String>,
    seed: u64,
    trace: Option<PathBuf>,
    params: Option<PathBuf>,
    noise: bool,
    max_time: f64,
    tail: f64,
    print_every: f64,
    quiet: bool,
    list: bool,
}

fn parse() -> Result<Args, String> {
    let mut a = Args {
        auton: None,
        seed: 42,
        trace: None,
        params: None,
        noise: false,
        max_time: 30.0,
        tail: 0.5,
        print_every: 0.1,
        quiet: false,
        list: false,
    };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        let mut val = |name: &str| it.next().ok_or_else(|| format!("{name} needs a value"));
        let num = |name: &str, s: String| s.parse::<f64>().map_err(|_| format!("{name}: `{s}` is not a number"));
        match arg.as_str() {
            "--auton" => a.auton = Some(val("--auton")?),
            "--seed" => {
                let s = val("--seed")?;
                a.seed = s.parse().map_err(|_| format!("--seed: `{s}` is not a whole number"))?;
            }
            "--trace" => a.trace = Some(val("--trace")?.into()),
            "--params" => a.params = Some(val("--params")?.into()),
            "--noise" => a.noise = true,
            "--max-time" => a.max_time = num("--max-time", val("--max-time")?)?,
            "--tail" => a.tail = num("--tail", val("--tail")?)?,
            "--print-every" => a.print_every = num("--print-every", val("--print-every")?)?,
            "--quiet" => a.quiet = true,
            "--list" => a.list = true,
            "-h" | "--help" => return Err(String::new()),
            other => return Err(format!("unknown argument `{other}`")),
        }
    }
    Ok(a)
}

fn main() -> ExitCode {
    let args = match parse() {
        Ok(a) => a,
        Err(e) => {
            if !e.is_empty() {
                eprintln!("error: {e}\n");
            }
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    if args.list {
        for (name, what) in autons::AUTONS {
            println!("{name:<12} {what}");
        }
        return ExitCode::SUCCESS;
    }
    let Some(auton) = args.auton.clone() else {
        eprintln!("error: --auton is required\n\n{USAGE}");
        return ExitCode::from(2);
    };
    let params = match args.params.as_deref().map_or_else(Params::load_default, Params::load) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("error: {e}");
            return ExitCode::FAILURE;
        }
    };

    let placeholders = params.placeholders();
    println!(
        "sim: auton `{auton}`, seed {}, noise {}, {} physics params still PLACEHOLDER (results are not a prediction of the real robot)",
        args.seed,
        if args.noise { "ON" } else { "off" },
        placeholders.len()
    );

    let opts = Options { seed: args.seed, noise: args.noise, echo_log: !args.quiet, ..Options::default() };
    let mut sim = match Sim::new(params, Mode::Auton(auton), &opts) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("error: {e}");
            return ExitCode::from(2);
        }
    };
    let finished = sim.run_auton(args.max_time, args.tail);

    if !args.quiet && args.print_every > 0.0 {
        print_table(&sim.trace, args.print_every);
    }

    let last = sim.trace.last().cloned().unwrap_or_default();
    println!(
        "\nend t = {:.2} s ({})\n  true pose: x {:8.3} in  y {:8.3} in  heading {:7.2} deg\n  odom pose: x {:8.3} in  y {:8.3} in  heading {:7.2} deg\n  odom drift: {:.3} in, {:.2} deg   max |tracking error|: {:.3} in",
        last.t,
        if finished { "auton finished" } else { "STOPPED at --max-time" },
        last.true_x,
        last.true_y,
        last.true_theta,
        last.odom_x,
        last.odom_y,
        last.odom_theta,
        last.odom_err_in,
        last.odom_err_deg,
        sim.trace.iter().map(|r| r.track_err_in).filter(|e| !e.is_nan()).fold(0.0, f64::max),
    );

    if let Some(path) = &args.trace {
        let file = match std::fs::File::create(path) {
            Ok(f) => f,
            Err(e) => {
                eprintln!("error: {}: {e}", path.display());
                return ExitCode::FAILURE;
            }
        };
        if let Err(e) = trace::write_csv(std::io::BufWriter::new(file), &sim.trace) {
            eprintln!("error: {}: {e}", path.display());
            return ExitCode::FAILURE;
        }
        println!("trace: {} rows -> {}", sim.trace.len(), path.display());
    }
    if finished { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}

fn print_table(rows: &[trace::Row], every_s: f64) {
    println!(
        "\n{:>6} | {:>7} {:>7} {:>7} | {:>7} {:>7} {:>7} | {:>6} {:>7} | {:>6} {:>6} | {:>6} | {}",
        "t s", "true x", "true y", "true h", "odom x", "odom y", "odom h", "v_cmd", "w_cmd", "V_l", "V_r", "trk in", "phase"
    );
    let step = ((every_s * 100.0).round() as usize).max(1);
    let fmt = |v: f64, w: usize, p: usize| if v.is_nan() { format!("{:>w$}", "-") } else { format!("{v:>w$.p$}") };
    for (i, r) in rows.iter().enumerate() {
        if i % step != 0 && i + 1 != rows.len() {
            continue;
        }
        println!(
            "{:>6.2} | {} {} {} | {} {} {} | {} {} | {} {} | {} | {}",
            r.t,
            fmt(r.true_x, 7, 2),
            fmt(r.true_y, 7, 2),
            fmt(r.true_theta, 7, 1),
            fmt(r.odom_x, 7, 2),
            fmt(r.odom_y, 7, 2),
            fmt(r.odom_theta, 7, 1),
            fmt(r.cmd_v, 6, 3),
            fmt(r.cmd_omega, 7, 3),
            fmt(r.volts_left, 6, 2),
            fmt(r.volts_right, 6, 2),
            fmt(r.track_err_in, 6, 3),
            r.phase
        );
    }
}
