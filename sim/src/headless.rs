//! `cargo run -p sim -- --headless`: run the routine with no window, print the code's log lines
//! and a trace table, optionally write the CSV.

use std::process::ExitCode;

use crate::cli::Args;
use crate::{Sim, trace};

pub fn run(args: &Args) -> ExitCode {
    let (routine, params) = match args.routine().and_then(|r| Ok((r, args.load_params()?))) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("error: {e}");
            return ExitCode::from(2);
        }
    };
    let placeholders = params.placeholders();
    let unmeasured =
        if placeholders.is_empty() { "all params measured".to_string() } else { format!("still PLACEHOLDER: {}", placeholders.join(", ")) };
    println!(
        "sim: {}, seed {}, noise {}, {unmeasured}",
        routine.name(),
        args.seed,
        if args.noise { "ON" } else { "off" },
    );

    let mut sim = match Sim::new(params, routine, &args.options()) {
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
        if let Err(e) = trace::save(path, &sim.trace) {
            eprintln!("error: {e}");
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
