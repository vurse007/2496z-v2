//! Controller-screen helpers for the auton motions: the PID error on line 1. The raw screen write
//! is the platform's `Console::write_line`.

use crate::hal::{Clock, Console};
use crate::time::Duration;

/// Best-effort write of `"<label> err: <error>"` to line 1 during auton motions.
/// Returns `false` only when the screen was busy.
pub fn show_error<K: Console>(console: &K, label: &str, error: f64) -> bool {
    if !console.is_connected() {
        return true; // nothing to wait for, same as v1
    }
    console.write_line(1, format_args!("{label} err: {error:.2}"))
}

/// Best-effort write of the Ramsete tracking error to line 1: `"R 1.23in 4.5d"`
/// (distance to the reference point in inches, heading error in degrees).
pub fn show_track_error<K: Console>(console: &K, pos_in: f64, heading_deg: f64) -> bool {
    console.write_line(1, format_args!("R {pos_in:.2}in {heading_deg:.1}d"))
}

/// Like `show_error`, but waits (non-blocking, 10 ms at a time) until the write goes through.
/// Used once per motion for the final settled error.
pub async fn show_final_error<K: Console, C: Clock>(console: &K, clock: &C, label: &str, error: f64) {
    while !show_error(console, label, error) {
        clock.sleep(Duration::from_millis(10)).await;
    }
}
