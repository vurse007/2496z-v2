//! One row per 10 ms control tick, written as CSV by the CLI and read back by the visualizer's
//! replay. Poses in inches/degrees (field frame: x East, y North, heading clockwise from +Y).
//! `nan` = not applicable this tick (e.g. no Ramsete reference while the corrector runs).

use std::fmt::Write as _;
use std::io::{self, Write};

#[derive(Clone, Debug, Default)]
pub struct Row {
    pub t: f64,
    pub true_x: f64,
    pub true_y: f64,
    pub true_theta: f64,
    pub odom_x: f64,
    pub odom_y: f64,
    pub odom_theta: f64,
    pub ref_x: f64,
    pub ref_y: f64,
    pub ref_theta: f64,
    pub cmd_v: f64,
    pub cmd_omega: f64,
    pub target_left: f64,
    pub target_right: f64,
    pub volts_left: f64,
    pub volts_right: f64,
    pub applied_left: f64,
    pub applied_right: f64,
    pub true_v: f64,
    pub true_omega: f64,
    pub track_err_in: f64,
    pub track_err_deg: f64,
    pub odom_err_in: f64,
    pub odom_err_deg: f64,
    pub phase: String,
}

pub const HEADER: &str = "t_s,true_x_in,true_y_in,true_theta_deg,odom_x_in,odom_y_in,odom_theta_deg,\
ref_x_in,ref_y_in,ref_theta_deg,cmd_v_mps,cmd_omega_radps,target_left_mps,target_right_mps,\
volts_left,volts_right,applied_left_v,applied_right_v,true_v_mps,true_omega_radps,\
track_err_in,track_err_deg,odom_err_in,odom_err_deg,phase";

impl Row {
    fn numbers(&self) -> [f64; 24] {
        [
            self.t,
            self.true_x,
            self.true_y,
            self.true_theta,
            self.odom_x,
            self.odom_y,
            self.odom_theta,
            self.ref_x,
            self.ref_y,
            self.ref_theta,
            self.cmd_v,
            self.cmd_omega,
            self.target_left,
            self.target_right,
            self.volts_left,
            self.volts_right,
            self.applied_left,
            self.applied_right,
            self.true_v,
            self.true_omega,
            self.track_err_in,
            self.track_err_deg,
            self.odom_err_in,
            self.odom_err_deg,
        ]
    }

    pub fn csv_line(&self) -> String {
        let mut s = String::with_capacity(256);
        for (i, v) in self.numbers().iter().enumerate() {
            if i == 0 {
                let _ = write!(s, "{v:.3}");
            } else if v.is_nan() {
                s.push_str(",nan");
            } else {
                let _ = write!(s, ",{v:.6}");
            }
        }
        s.push(',');
        s.push_str(&self.phase);
        s
    }
}

pub fn write_csv(mut out: impl Write, rows: &[Row]) -> io::Result<()> {
    writeln!(out, "{HEADER}")?;
    for r in rows {
        writeln!(out, "{}", r.csv_line())?;
    }
    out.flush()
}

/// Read a trace written by `write_csv` (columns are found by name, so extra columns are fine).
pub fn read_csv(text: &str) -> Result<Vec<Row>, String> {
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().ok_or("empty file")?.split(',').map(str::trim).collect();
    let col = |name: &str| header.iter().position(|h| *h == name);
    let need = |name: &str| col(name).ok_or_else(|| format!("missing column `{name}`"));
    let (t, tx, ty, tt) = (need("t_s")?, need("true_x_in")?, need("true_y_in")?, need("true_theta_deg")?);
    let (ox, oy, ot) = (need("odom_x_in")?, need("odom_y_in")?, need("odom_theta_deg")?);
    let opt = |name: &str| col(name);
    let optional = [
        opt("ref_x_in"),
        opt("ref_y_in"),
        opt("ref_theta_deg"),
        opt("cmd_v_mps"),
        opt("cmd_omega_radps"),
        opt("target_left_mps"),
        opt("target_right_mps"),
        opt("volts_left"),
        opt("volts_right"),
        opt("applied_left_v"),
        opt("applied_right_v"),
        opt("true_v_mps"),
        opt("true_omega_radps"),
        opt("track_err_in"),
        opt("track_err_deg"),
        opt("odom_err_in"),
        opt("odom_err_deg"),
    ];
    let phase = col("phase");

    let mut rows = Vec::new();
    for (n, line) in lines.enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        let f: Vec<&str> = line.split(',').collect();
        let num = |i: usize| -> Result<f64, String> {
            let s = f.get(i).ok_or_else(|| format!("line {}: too few columns", n + 2))?.trim();
            s.parse::<f64>().map_err(|_| format!("line {}: `{s}` is not a number", n + 2))
        };
        let o = |i: Option<usize>| i.and_then(|i| f.get(i)).and_then(|s| s.trim().parse().ok()).unwrap_or(f64::NAN);
        let [rx, ry, rt, cv, cw, tl, tr, vl, vr, al, ar, v, w, te, th, oe, oh] = optional.map(o);
        rows.push(Row {
            t: num(t)?,
            true_x: num(tx)?,
            true_y: num(ty)?,
            true_theta: num(tt)?,
            odom_x: num(ox)?,
            odom_y: num(oy)?,
            odom_theta: num(ot)?,
            ref_x: rx,
            ref_y: ry,
            ref_theta: rt,
            cmd_v: cv,
            cmd_omega: cw,
            target_left: tl,
            target_right: tr,
            volts_left: vl,
            volts_right: vr,
            applied_left: al,
            applied_right: ar,
            true_v: v,
            true_omega: w,
            track_err_in: te,
            track_err_deg: th,
            odom_err_in: oe,
            odom_err_deg: oh,
            phase: phase.and_then(|i| f.get(i)).map_or(String::new(), |s| s.trim().to_string()),
        });
    }
    if rows.is_empty() {
        return Err("no data rows".into());
    }
    Ok(rows)
}

/// Write a trace CSV to `path`.
pub fn save(path: &std::path::Path, rows: &[Row]) -> Result<(), String> {
    let file = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
    write_csv(io::BufWriter::new(file), rows).map_err(|e| format!("{}: {e}", path.display()))
}
