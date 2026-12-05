//! Layer-by-layer diagnosis of the Ramsete follower and the final corrector, on the sim physics.
//!
//!   cargo run -p sim --example diagnose            every layer
//!   cargo run -p sim --example diagnose -- 6       one layer (1..9)
//!
//! Every run here uses the real core code (`Follower::run_move`, `corrector::run`) through
//! `Sim::with_bot`; only `Follower::gains` and the sim's physics params are varied, one at a
//! time, so each layer's effect can be read off on its own. Truth (not odometry) is used for
//! the error numbers, so odometry error can't hide in them; odometry error is printed
//! separately.

use sim::physics::IN_TO_M;
use sim::trace::Row;
use sim::{Options, Params, Sim};
use v2_core::config;
use v2_core::localization::Pose;
use v2_core::ramsete::controller::Gains;
use v2_core::ramsete::{Move, corrector};

const STRAIGHT: Move = Move::to(0.0, 48.0, 0.0);
const CURVE: Move = Move::to(24.0, 48.0, 90.0);

struct Run {
    rows: Vec<Row>,
    log: Vec<String>,
    target: Pose,
    half_track_m: f64,
}

impl Run {
    fn follow(&self) -> impl Iterator<Item = &Row> {
        self.rows.iter().filter(|r| r.phase == "follow")
    }
    fn end(&self) -> &Row {
        self.rows.last().unwrap()
    }
    fn final_err_in(&self) -> f64 {
        let e = self.end();
        (e.true_x - self.target.x).hypot(e.true_y - self.target.y)
    }
    fn final_err_deg(&self) -> f64 {
        let e = self.end();
        wrap_deg(self.target.theta.to_degrees() - e.true_theta)
    }
    /// Max |truth - reference| during the move, split into along-track and cross-track.
    fn track(&self) -> (f64, f64, f64, f64) {
        let (mut pos, mut along, mut cross, mut head) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
        for r in self.follow() {
            let (dx, dy) = (r.true_x - r.ref_x, r.true_y - r.ref_y);
            let (s, c) = r.ref_theta.to_radians().sin_cos();
            pos = pos.max(dx.hypot(dy));
            along = along.max((dx * s + dy * c).abs());
            cross = cross.max((dx * c - dy * s).abs());
            head = head.max(wrap_deg(r.ref_theta - r.true_theta).abs());
        }
        (pos, along, cross, head)
    }
    /// Tracking error at the last reference sample (where the trajectory hands over).
    fn handover(&self) -> (f64, f64) {
        let r = self.follow().last().unwrap();
        ((r.true_x - r.ref_x).hypot(r.true_y - r.ref_y), (r.ref_x - self.target.x).hypot(r.ref_y - self.target.y))
    }
    /// Desired vs actual wheel speed (m/s): (rms error, max error, max |desired|).
    fn wheel_err(&self) -> (f64, f64) {
        let (mut sum, mut n, mut max) = (0.0, 0.0, 0.0f64);
        for r in self.follow() {
            let (l, rr) = (r.true_v + r.true_omega * self.half_track_m, r.true_v - r.true_omega * self.half_track_m);
            for e in [r.target_left - l, r.target_right - rr] {
                sum += e * e;
                n += 1.0;
                max = max.max(e.abs());
            }
        }
        ((sum / n).sqrt(), max)
    }
    fn saturated_frac(&self) -> f64 {
        let f: Vec<_> = self.follow().collect();
        f.iter().filter(|r| r.volts_left.abs() >= 11.999 || r.volts_right.abs() >= 11.999).count() as f64 / f.len() as f64
    }
    fn odom_err(&self) -> f64 {
        self.end().odom_err_in
    }
    fn line(&self, label: &str) {
        let (pos, along, cross, head) = self.track();
        let (hand, ref_end) = self.handover();
        let (rms, max) = self.wheel_err();
        println!(
            "  {label:<34} final {:5.2} in {:6.1} deg | mid-move max {:5.2} in (along {:5.2}, cross {:5.2}) {:5.1} deg | at handover {:5.2} in (ref end {:4.2} from target) | wheel err rms {:.3} max {:.3} m/s | sat {:3.0}% | odom {:.2} in",
            self.final_err_in(),
            self.final_err_deg(),
            pos,
            along,
            cross,
            head,
            hand,
            ref_end,
            rms,
            max,
            100.0 * self.saturated_frac(),
            self.odom_err(),
        );
    }
}

fn wrap_deg(d: f64) -> f64 {
    (d + 180.0).rem_euclid(360.0) - 180.0
}

fn params() -> Params {
    let mut p = Params::load_default().expect("sim_params.json");
    // KV_SCALE=1.3: make the drive slower per volt than the controller's model (pacing check).
    if let Some(k) = std::env::var("KV_SCALE").ok().and_then(|s| s.parse::<f64>().ok()) {
        p.linear.kV.value *= k;
    }
    p
}

fn finish(mut sim: Sim, target: Pose, half_track_m: f64) -> Run {
    sim.run_auton(30.0, 0.5);
    let log = sim.console.log.borrow().iter().map(|(t, l)| format!("[{t:6.2}] {l}")).collect();
    Run { rows: sim.trace, log, target, half_track_m }
}

fn half_track(p: &Params) -> f64 {
    0.5 * p.drivetrain.track_width_in.value * IN_TO_M
}

/// One Ramsete move from the origin with `gains`, on `p`.
fn mv(p: Params, m: Move, gains: Gains) -> Run {
    let ht = half_track(&p);
    let opts = Options::default();
    let sim = Sim::with_bot(p, Pose::ORIGIN, &opts, "diag", move |mut bot| async move {
        bot.motion.gains = gains;
        bot.go(m).await;
    });
    finish(sim, m.target(), ht)
}

/// The corrector alone, from `start` to `target`, no Ramsete.
fn corrector_only(p: Params, start: Pose, target: Pose) -> Run {
    let ht = half_track(&p);
    let sim = Sim::with_bot(p, start, &Options::default(), "diag", move |mut bot| async move {
        bot.loc.reset(start);
        corrector::run(&mut bot.drive, &bot.loc, &bot.console, target).await;
    });
    finish(sim, target, ht)
}

fn g() -> Gains {
    Gains::CONFIG
}

fn layer1() {
    println!("\n== 1. geometry / units / frames ==");
    let p = params();
    let d = &p.drivetrain;
    println!(
        "  config: track {} in, wheel {} in, gear {}, max rpm {} -> {:.4} m/s per rpm, free speed {:.3} m/s, half track {:.4} m",
        config::DRIVE_TRACK_WIDTH_IN,
        config::DRIVE_WHEEL_DIAMETER_IN,
        config::DRIVE_GEAR_RATIO,
        config::DRIVE_MOTOR_MAX_RPM,
        config::WHEEL_MPS_PER_MOTOR_RPM,
        config::DRIVE_FREE_SPEED_MPS,
        config::HALF_TRACK_M
    );
    println!(
        "  sim   : track {} in, wheel {} in, gear {} (truth the sim uses for motor encoders/rpm)",
        d.track_width_in.value, d.wheel_diameter_in.value, d.gear_ratio.value
    );
    // Open-loop straight and a pure spin: does odometry, the wheel-speed conversion and the
    // frame agree with truth?
    let r = mv(params(), STRAIGHT.open_loop(), g());
    let e = r.end();
    println!("  open-loop straight 48: true ({:.2}, {:.2}, {:.1} deg), odom ({:.2}, {:.2}, {:.1} deg)", e.true_x, e.true_y, e.true_theta, e.odom_x, e.odom_y, e.odom_theta);
    let r = mv(params(), CURVE, g());
    let e = r.end();
    println!(
        "  curve (24,48,90): true ({:.2}, {:.2}, {:.1} deg) odom ({:.2}, {:.2}, {:.1} deg): turned clockwise toward +x = {}",
        e.true_x, e.true_y, e.true_theta, e.odom_x, e.odom_y, e.odom_theta, e.true_x > 0.0 && e.true_theta > 0.0
    );
    // Units: the reference wheel targets vs the ref path speed.
    let f: Vec<_> = r.follow().collect();
    let peak = f.iter().map(|r| r.target_left.max(r.target_right)).fold(0.0, f64::max);
    println!("  peak wheel target {:.3} m/s (SI, path cap {:.3} m/s): metres, not inches", peak, config::PATH_V_MAX);
}

fn layer2() {
    println!("\n== 2. feedforward alone (Ramsete off = open_loop, wheel kP = 0) ==");
    let ff = Gains { kp: 0.0, ..g() };
    println!("  controller FF per wheel: kS {} kV {:.3} kA {}", ff.ks, ff.kv, ff.ka);
    let p = params();
    let ht = half_track(&p);
    println!(
        "  plant (sim_params): linear kS {} kV {} kA {}; angular kS {} kV {} kA {}",
        p.linear.kS.value, p.linear.kV.value, p.linear.kA.value, p.angular.kS.value, p.angular.kV.value, p.angular.kA.value
    );
    println!(
        "  controller's implied angular model (per-wheel FF x half track): kS {} kV {:.3} kA {:.3}   <- vs plant angular above",
        ff.ks,
        ff.kv * ht,
        ff.ka * ht
    );
    mv(params(), STRAIGHT.open_loop(), ff).line("straight, FF only");
    mv(params(), CURVE.open_loop(), ff).line("curve, FF only");
}

fn layer3() {
    println!("\n== 3. wheel P restored ==");
    mv(params(), STRAIGHT.open_loop(), g()).line("straight, FF+P, Ramsete off");
    mv(params(), STRAIGHT, g()).line("straight, FF+P, Ramsete on");
    mv(params(), CURVE.open_loop(), g()).line("curve, FF+P, Ramsete off");
    mv(params(), CURVE, g()).line("curve, FF+P, Ramsete on");
}

fn layer4() {
    println!("\n== 4. profile limits vs what the plant can do ==");
    let p = params();
    let (ks, kv) = (p.linear.kS.value, p.linear.kV.value);
    println!(
        "  PATH_V_MAX {:.3} m/s, PATH_A_MAX {} m/s^2; plant top speed at 12 V straight {:.3} m/s, wheel cap {} m/s, accel cap {} m/s^2",
        config::PATH_V_MAX,
        config::PATH_A_MAX,
        (12.0 - ks) / kv,
        p.motor.max_vel_mps.value,
        p.motor.max_accel_mps2.value
    );
    for speed in [1.0, 0.8, 0.6] {
        mv(params(), CURVE.speed(speed), g()).line(&format!("curve, speed({speed})"));
    }
}

fn layer5() {
    println!("\n== 5. motor model (each one removed alone) ==");
    mv(params(), CURVE, g()).line("as in sim_params");
    let mut p = params();
    p.motor.tau_s.value = 0.0;
    mv(p, CURVE, g()).line("tau = 0");
    let mut p = params();
    p.motor.max_vel_mps.value = 0.0;
    mv(p, CURVE, g()).line("no wheel speed cap");
    let mut p = params();
    p.motor.max_accel_mps2.value = 0.0;
    mv(p, CURVE, g()).line("no accel cap");
    let mut p = params();
    p.angular.kS.value = p.linear.kS.value;
    p.angular.kV.value = p.linear.kV.value * half_track(&p);
    p.angular.kA.value = p.linear.kA.value * half_track(&p);
    mv(p, CURVE, g()).line("angular = linear x half track (no scrub)");
}

fn layer6() {
    println!("\n== 6. Ramsete b / zeta on the curve (config: b {}, zeta {}) ==", config::RAMSETE_B, config::RAMSETE_ZETA);
    for b in [0.5, 2.0, 5.0] {
        for zeta in [0.3, 0.7, 0.9] {
            mv(params(), CURVE, Gains { b, zeta, ..g() }).line(&format!("b {b}, zeta {zeta}"));
        }
    }
}

fn layer7() {
    println!("\n== 7. final error vs tracking error ==");
    let r = mv(params(), CURVE, g());
    let (hand, ref_end) = r.handover();
    println!(
        "  reference ends {ref_end:.3} in from the target; truth is {hand:.2} in behind the reference at the last sample; final {:.2} in",
        r.final_err_in()
    );
    println!("  t      ref (x, y, h)           truth (x, y, h)        err in   ref v  ");
    for row in r.follow().step_by(10) {
        println!(
            "  {:4.2}  ({:6.2},{:6.2},{:6.1})  ({:6.2},{:6.2},{:6.1})  {:6.2}  {:5.3}",
            row.t, row.ref_x, row.ref_y, row.ref_theta, row.true_x, row.true_y, row.true_theta, row.track_err_in, row.cmd_v
        );
    }
}

fn layer8() {
    println!("\n== 8. scrub / slip / odometry on arcs ==");
    let mut p = params();
    let tw = p.drivetrain.track_width_in.value;
    println!("  config effective track {} in = sim kinematic track {} in", config::DRIVE_TRACK_WIDTH_IN, tw);
    p.drivetrain.track_width_in.value = 11.25;
    mv(p, CURVE, g()).line("sim track 11.25 in (tape)");
    mv(params(), CURVE, g()).line("sim track 12.37 in");
    let opts = Options { noise: true, ..Options::default() };
    for seed in [1, 2, 3] {
        let p = params();
        let ht = half_track(&p);
        let o = Options { seed, ..opts.clone() };
        let sim = Sim::with_bot(p, Pose::ORIGIN, &o, "diag", move |mut bot| async move {
            bot.go(CURVE).await;
        });
        finish(sim, CURVE.target(), ht).line(&format!("noise on, seed {seed}"));
    }
}

fn layer9() {
    println!("\n== 9. corrector alone (no Ramsete) ==");
    let target = CURVE.target();
    let starts = [
        ("6 in short, facing target heading", Pose { x: 18.0, y: 48.0, theta: 90f64.to_radians() }),
        ("from Ramsete's end (11.7, 53.7, 63.5)", Pose { x: 11.67, y: 53.67, theta: 63.5f64.to_radians() }),
        ("4 in to the side, 30 deg off", Pose { x: 24.0, y: 44.0, theta: 60f64.to_radians() }),
        ("2 in short", Pose { x: 22.0, y: 48.0, theta: 90f64.to_radians() }),
        ("at the point, 20 deg off", Pose { x: 24.0, y: 48.0, theta: 70f64.to_radians() }),
    ];
    for (label, start) in starts {
        let r = corrector_only(params(), start, target);
        let outcome = r.log.iter().rev().find(|l| l.contains("Settled") || l.contains("Stalled") || l.contains("TimedOut")).cloned().unwrap_or_default();
        println!(
            "  {label:<40} final {:5.2} in {:6.1} deg after {:5.2} s | {}",
            r.final_err_in(),
            r.final_err_deg(),
            r.end().t,
            outcome.trim()
        );
    }
    // Same starts on a stickier floor: static friction above the corrector's minimum volts.
    for (lin, ang) in [(1.4, 2.4), (1.6, 2.6)] {
        for (label, start) in &starts[..3] {
            let mut p = params();
            p.linear.kS.value = lin;
            p.angular.kS.value = ang;
            let r = corrector_only(p, *start, target);
            let outcome = r.log.iter().rev().find(|l| l.contains("Settled") || l.contains("Stalled") || l.contains("TimedOut")).cloned().unwrap_or_default();
            println!(
                "  kS lin {lin} ang {ang}: {label:<32} final {:5.2} in {:6.1} deg after {:5.2} s | {}",
                r.final_err_in(),
                r.final_err_deg(),
                r.end().t,
                outcome.trim()
            );
        }
    }
    // Ring of starts 6 in from the target, every 30 deg of bearing, heading = target +/- 0/45/90.
    let (mut fails, mut n, mut stalls) = (Vec::new(), 0, 0);
    for k in 0..12 {
        let bearing = (k as f64 * 30.0).to_radians();
        for dh in [-90.0, -45.0, 0.0, 45.0, 90.0] {
            let start = Pose {
                x: target.x + 6.0 * bearing.sin(),
                y: target.y + 6.0 * bearing.cos(),
                theta: target.theta + f64::to_radians(dh),
            };
            let r = corrector_only(params(), start, target);
            n += 1;
            let stalled = r.log.iter().any(|l| l.contains("Stalled"));
            stalls += usize::from(stalled);
            if r.final_err_in() > config::CORRECT_POS_TOL_IN || r.final_err_deg().abs() > config::CORRECT_HEADING_TOL_DEG {
                fails.push(format!("from ({:.1}, {:.1}, {:.0}): {:.2} in {:.1} deg{}", start.x, start.y, start.theta.to_degrees(), r.final_err_in(), r.final_err_deg(), if stalled { " STALLED" } else { "" }));
            }
        }
    }
    println!("  ring of {n} starts 6 in out: {} end outside tolerance, {stalls} report Stalled", fails.len());
    for f in fails {
        println!("    {f}");
    }
    // The whole .precise() move.
    let r = mv(params(), CURVE.precise(), g());
    println!("  full .precise() move: final {:.2} in {:.1} deg at {:.2} s", r.final_err_in(), r.final_err_deg(), r.end().t);
    for l in &r.log {
        println!("    {l}");
    }
    // Volts vs error over time for the Ramsete-end start.
    let r = corrector_only(params(), starts[1].1, target);
    println!("  volts vs error, from Ramsete's end:");
    for l in &r.log {
        println!("    {l}");
    }
    for row in r.rows.iter().step_by(10).take(80) {
        let d = (row.odom_x - target.x).hypot(row.odom_y - target.y);
        let h = wrap_deg(target.theta.to_degrees() - row.odom_theta);
        println!("    {:5.2} s {:>13} dist {:5.2} in head {:6.1} deg  V_l {:6.2} V_r {:6.2}", row.t, row.phase, d, h, row.volts_left, row.volts_right);
    }
}

/// The controller's feedforward set to the sim's plant numbers: what it would run once CALIB has
/// measured the robot (assuming the sim's numbers were the robot's). Diagnostic only: config.rs
/// keeps its own values.
fn plant_ff(p: &Params) -> Gains {
    Gains {
        ks: p.linear.kS.value,
        kv: p.linear.kV.value,
        ka: p.linear.kA.value,
        ks_ang: p.angular.kS.value,
        kv_ang: p.angular.kV.value,
        ka_ang: p.angular.kA.value,
        lag_s: p.motor.tau_s.value,
        ..g()
    }
}

fn layer10() {
    println!("\n== 10. after the fixes ==");
    for (name, m) in [("straight 48", STRAIGHT), ("curve (24, 48, 90)", CURVE)] {
        mv(params(), m, g()).line(&format!("{name}, config FF"));
        mv(params(), m, plant_ff(&params())).line(&format!("{name}, FF = plant (as CALIB)"));
        mv(params(), m.precise(), g()).line(&format!("{name} .precise(), config FF"));
    }
}

/// The Dec 4 runs' VALIDATE_STRAIGHT ended 0.77 in (first run) and 1.51 in (third run) past
/// 48 in by odometry, with the feedforward config.rs had then. Same move, same feedforward,
/// on the measured plant: does the sim overshoot too?
fn layer12() {
    println!("\n== 12. Dec 4 VALIDATE_STRAIGHT with that run's config feedforward ==");
    let dec4 = Gains { ks: 1.333, kv: 6.138, ka: 0.92, ks_ang: 2.125, kv_ang: 1.056, ka_ang: 0.20, lag_s: 0.01, ..g() };
    mv(params(), STRAIGHT, dec4).line("straight 48, Dec 4 config FF (robot: +0.77, +1.51 in)");
    mv(params(), STRAIGHT, g()).line("straight 48, current config FF");
}

/// The two friction models (sim_params.json `friction.*`): axis-wise (default) and coupled
/// side scrub, fitted to the robot's open-loop drift. They agree on straights and in-place
/// turns and disagree on curves; a curve on the robot decides which one the sim should use.
fn layer13() {
    println!("\n== 13. friction model: axis-wise vs coupled scrub (fitted to the drift), config FF ==");
    let coupled = || {
        let mut p = params();
        p.friction.scrub_fade_m.value = 0.8;
        p
    };
    let test_move = Move::to(50.0, 50.0, 45.0);
    for (name, m) in [("straight 48", STRAIGHT), ("curve (24, 48, 90)", CURVE), ("TEST_MOVE (50, 50, 45)", test_move)] {
        mv(params(), m, g()).line(&format!("{name}, axis-wise"));
        mv(coupled(), m, g()).line(&format!("{name}, coupled scrub 0.8 m"));
    }
}

fn layer11() {
    println!("\n== 11. how exact CALIB has to be: FF = plant x scale, curve (24, 48, 90) ==");
    for scale in [0.5, 0.75, 0.9, 1.1, 1.25] {
        let f = plant_ff(&params());
        mv(params(), CURVE, Gains { ks_ang: f.ks_ang * scale, kv_ang: f.kv_ang * scale, ka_ang: f.ka_ang * scale, ..f })
            .line(&format!("angular FF x {scale}"));
    }
    for scale in [0.75, 1.25] {
        let f = plant_ff(&params());
        mv(params(), CURVE, Gains { ks: f.ks * scale, kv: f.kv * scale, ka: f.ka * scale, ..f }).line(&format!("linear FF x {scale}"));
    }
    for lag in [0.0, 0.03, 0.09] {
        mv(params(), CURVE, Gains { lag_s: lag, ..plant_ff(&params()) }).line(&format!("lag lead {lag} s (plant 0.06)"));
    }
    println!("  b / zeta with FF = plant:");
    for (b, zeta) in [(0.5, 0.7), (2.0, 0.3), (2.0, 0.7), (2.0, 0.9), (5.0, 0.7)] {
        mv(params(), CURVE, Gains { b, zeta, ..plant_ff(&params()) }).line(&format!("b {b}, zeta {zeta}"));
    }
}

fn main() {
    if std::env::args().nth(1).as_deref() == Some("t") {
        let a: Vec<f64> = std::env::args().skip(2).map(|s| s.parse().unwrap()).collect();
        return trace_corrector(Pose { x: a[0], y: a[1], theta: a[2].to_radians() });
    }
    if let Some(w) = std::env::args().nth(1).filter(|a| a.starts_with('m')) {
        let m = if w.contains('s') { STRAIGHT } else { CURVE };
        return trace_move(m, w.contains('p'));
    }
    let which: Option<u32> = std::env::args().nth(1).and_then(|a| a.parse().ok());
    let layers: [fn(); 13] =
        [layer1, layer2, layer3, layer4, layer5, layer6, layer7, layer8, layer9, layer10, layer11, layer12, layer13];
    for (i, f) in layers.iter().enumerate() {
        if which.is_none_or(|w| w as usize == i + 1) {
            f();
        }
    }
}

#[allow(dead_code)]
pub fn trace_corrector(start: Pose) {
    let target = CURVE.target();
    let r = corrector_only(params(), start, target);
    for l in &r.log {
        println!("    {l}");
    }
    for row in r.rows.iter().step_by(5).take(80) {
        let d = (row.odom_x - target.x).hypot(row.odom_y - target.y);
        let h = wrap_deg(target.theta.to_degrees() - row.odom_theta);
        println!("    {:5.2} s {:>13} ({:6.2},{:6.2},{:6.1}) dist {:5.2} head {:6.1}  V_l {:6.2} V_r {:6.2}", row.t, row.phase, row.odom_x, row.odom_y, row.odom_theta, d, h, row.volts_left, row.volts_right);
    }
}

#[allow(dead_code)]
pub fn trace_move(m: Move, plant: bool) {
    let gains = if plant { plant_ff(&Params::load_default().unwrap()) } else { g() };
    let r = mv(params(), m, gains);
    for l in &r.log {
        println!("    {l}");
    }
    for row in r.rows.iter().step_by(10) {
        println!(
            "    {:5.2} {:>7} ref ({:6.2},{:6.2},{:6.1}) true ({:6.2},{:6.2},{:6.1}) v_cmd {:6.3} w_cmd {:6.3} true v {:6.3} w {:6.3} V {:6.2} {:6.2}",
            row.t, row.phase, row.ref_x, row.ref_y, row.ref_theta, row.true_x, row.true_y, row.true_theta, row.cmd_v, row.cmd_omega, row.true_v, row.true_omega, row.volts_left, row.volts_right
        );
    }
}
