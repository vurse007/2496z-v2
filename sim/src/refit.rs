//! Refit a saved `CALIB_PRINT` terminal capture (`cargo v5 terminal | tee calib.txt`) with the
//! current fitter: reads the `RAW` dump and the validation lines back into `fit::Log`s, so a
//! fitter change can be checked on a real run without running the robot again.
//!
//! Each raw row names its log (the index of the test in `PRINT_PLAN`'s run order) and carries
//! a checksum (`fit::raw_row`), so a capture over a lossy link still refits from the rows that
//! arrived intact: damaged lines are skipped, and the fit skips windows across the gaps.

use v2_core::auton::calib::{PRINT_PLAN, PrintStep, Test};
use v2_core::auton::fit::{self, Sample, Summary, Validation};

/// One parsed log: test, facing back up the lane, samples (in time order).
pub type RawLog = (Test, bool, Vec<Sample>);

/// The tests `PRINT_PLAN` runs, in order: log index -> (test, back).
pub fn plan_runs() -> Vec<(Test, bool)> {
    PRINT_PLAN.iter().filter_map(|s| if let PrintStep::Run { test, back } = *s { Some((test, back)) } else { None }).collect()
}

/// What a capture held.
pub struct Parsed {
    pub logs: Vec<RawLog>,
    pub validation: Validation,
    /// Rows that checked out, and lines that looked like rows but didn't.
    pub good_rows: usize,
    pub bad_rows: usize,
}

/// The `RAW` logs and validation results in a capture.
pub fn parse(text: &str) -> Result<Parsed, String> {
    let runs = plan_runs();
    let mut logs: Vec<RawLog> = runs.iter().map(|&(t, b)| (t, b, Vec::new())).collect();
    let mut validation = Validation::default();
    let (mut good_rows, mut bad_rows) = (0, 0);
    for line in text.lines() {
        let line = line.trim();
        if line.starts_with("VALIDATE_STRAIGHT end") {
            validation.straight = validation.straight.or(pose_in(line));
        } else if line.starts_with("VALIDATE_TURN end") {
            let turned = line.split("turned ").nth(1).and_then(|s| s.split_whitespace().next()?.parse().ok());
            validation.turn_deg = validation.turn_deg.or(turned);
        } else if line.contains('*') && line.contains(':') && line.contains(',') {
            match fit::parse_raw_row(line).filter(|(i, _)| *i < logs.len()) {
                Some((i, s)) => {
                    logs[i].2.push(s);
                    good_rows += 1;
                }
                None => bad_rows += 1,
            }
        }
    }
    for log in &mut logs {
        // Stable: two rows can share a time (the last drive row and the first stop row).
        log.2.sort_by(|a, b| a.t.total_cmp(&b.t));
    }
    logs.retain(|l| !l.2.is_empty());
    if logs.is_empty() {
        return Err("no intact RAW rows in the capture (CALIB_PRINT prints them after the summary)".into());
    }
    Ok(Parsed { logs, validation, good_rows, bad_rows })
}

/// `(x, y, heading)` from `... pose (x, y) in, h deg ...`.
fn pose_in(line: &str) -> Option<(f64, f64, f64)> {
    let rest = line.split("pose (").nth(1)?;
    let (xy, rest) = rest.split_once(") in, ")?;
    let (x, y) = xy.split_once(", ")?;
    let h = rest.split_whitespace().next()?;
    Some((x.trim().parse().ok()?, y.trim().parse().ok()?, h.parse().ok()?))
}

/// Fit parsed logs.
pub fn fit(p: &Parsed) -> Summary {
    let logs: Vec<fit::Log> = p.logs.iter().map(|(test, back, s)| fit::Log { test: *test, back: *back, samples: s }).collect();
    fit::summarize(&logs, p.validation, (None, None))
}

/// Parse a capture and fit it.
pub fn refit(text: &str) -> Result<Summary, String> {
    Ok(fit(&parse(text)?))
}
