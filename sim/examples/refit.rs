//! `cargo run -p sim --example refit -- calib.txt`: refit a saved CALIB_PRINT terminal capture
//! (`cargo v5 terminal | tee calib.txt` on the robot) with the current fitter and print the
//! summary block. Needs the `RAW` dump CALIB_PRINT prints after its own summary; rows the
//! terminal link damaged are skipped (each row has a checksum).

fn main() {
    let Some(path) = std::env::args().nth(1) else {
        eprintln!("usage: cargo run -p sim --example refit -- <terminal capture>");
        std::process::exit(2);
    };
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let parsed = match sim::refit::parse(&text) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
    };
    println!("{} intact rows, {} damaged lines skipped", parsed.good_rows, parsed.bad_rows);
    for (test, back, s) in &parsed.logs {
        let gaps = s.windows(2).filter(|w| w[1].t - w[0].t > 0.015).count();
        println!("  {:22} {:5} rows, {gaps} gaps", v2_core::auton::fit::raw_label(*test, *back), s.len());
    }
    let mut out = String::new();
    sim::refit::fit(&parsed).write(&mut out).unwrap();
    print!("{out}");
}
