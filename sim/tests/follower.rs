//! The Ramsete follower and final corrector against the sim physics (see the diagnosis in
//! SIM_AUDIT.md and `cargo run -p sim --example diagnose`). Each test pins one fix, on the fixed
//! `Params::test_plant()` it was written against (not the measured `sim_params.json`; how the
//! controller does on the measured plant is in SIM_AUDIT.md section 18).

use sim::trace::Row;
use sim::{Options, Params, Sim};
use v2_core::config::{CORRECT_HEADING_TOL_DEG, CORRECT_POS_TOL_IN};
use v2_core::localization::Pose;
use v2_core::ramsete::controller::Gains;
use v2_core::ramsete::{Move, corrector};

const CURVE: Move = Move::to(24.0, 48.0, 90.0);
const STRAIGHT: Move = Move::to(0.0, 48.0, 0.0);

/// The controller's feedforward set to the sim's plant numbers, i.e. what config.rs would hold
/// once CALIB has measured a robot that behaves like sim_params.json.
fn measured(p: &Params) -> Gains {
    Gains {
        ks: p.linear.kS.value,
        kv: p.linear.kV.value,
        ka: p.linear.kA.value,
        ks_ang: p.angular.kS.value,
        kv_ang: p.angular.kV.value,
        ka_ang: p.angular.kA.value,
        lag_s: p.motor.tau_s.value,
        ..Gains::CONFIG
    }
}

struct Result {
    rows: Vec<Row>,
    log: Vec<String>,
    target: Pose,
}

impl Result {
    fn end(&self) -> &Row {
        self.rows.last().unwrap()
    }
    fn err_in(&self) -> f64 {
        (self.end().true_x - self.target.x).hypot(self.end().true_y - self.target.y)
    }
    fn err_deg(&self) -> f64 {
        (self.target.theta.to_degrees() - self.end().true_theta + 180.0).rem_euclid(360.0) - 180.0
    }
    fn max_track_in(&self) -> f64 {
        self.rows.iter().map(|r| r.track_err_in).filter(|e| !e.is_nan()).fold(0.0, f64::max)
    }
    /// Signed overshoot past the target along +Y (straight moves).
    fn overshoot_y(&self) -> f64 {
        self.end().true_y - self.target.y
    }
}

fn run(p: Params, start: Pose, target: Pose, task: impl AsyncFnOnce(&mut v2_core::auton::Bot<sim::hal::SimHal>) + 'static) -> Result {
    let mut sim = Sim::with_bot(p, start, &Options::default(), "test", move |mut bot| async move {
        bot.loc.reset(start);
        task(&mut bot).await;
    });
    assert!(sim.run_auton(30.0, 0.5), "finished");
    let log = sim.console.log.borrow().iter().map(|(_, l)| l.clone()).collect();
    Result { rows: sim.trace, log, target }
}

fn go(p: Params, mv: Move, gains: Gains) -> Result {
    run(p, Pose::ORIGIN, mv.target(), async move |bot| {
        bot.motion.gains = gains;
        bot.go(mv).await;
    })
}

#[test]
fn curve_lands_on_target_once_feedforward_matches_the_drive() {
    let p = Params::test_plant().unwrap();
    let r = go(p.clone(), CURVE, measured(&p));
    assert!(r.err_in() < 0.5 && r.err_deg().abs() < 2.0, "ended {:.2} in, {:.1} deg off", r.err_in(), r.err_deg());
    assert!(r.max_track_in() < 1.0, "max tracking error {:.2} in", r.max_track_in());
}

#[test]
fn reference_waits_for_a_robot_slower_than_its_model() {
    // The drive is 30% slower per volt than the controller thinks. On a plain clock the
    // reference would finish while the robot is still inches behind.
    let mut p = Params::test_plant().unwrap();
    let gains = measured(&p);
    p.linear.kV.value *= 1.3;
    let r = go(p, STRAIGHT, gains);
    assert!(r.err_in() < 0.75, "ended {:.2} in off", r.err_in());
}

#[test]
fn feedforward_lead_cancels_motor_lag_overshoot() {
    let p = Params::test_plant().unwrap();
    assert!(p.motor.tau_s.value > 0.0, "the params have a motor lag to cancel");
    let with = go(p.clone(), STRAIGHT, measured(&p));
    let without = go(p.clone(), STRAIGHT, Gains { lag_s: 0.0, ..measured(&p) });
    assert!(with.overshoot_y().abs() < 0.3, "with lead: {:.2} in", with.overshoot_y());
    assert!(without.overshoot_y() > 1.0, "without lead it overshoots: {:.2} in", without.overshoot_y());
}

#[test]
fn corrector_converges_from_every_side_without_false_stalls() {
    let target = CURVE.target();
    for k in 0..8 {
        let bearing = (k as f64 * 45.0).to_radians();
        for dh in [-90.0, 0.0, 90.0] {
            let start = Pose {
                x: target.x + 6.0 * bearing.sin(),
                y: target.y + 6.0 * bearing.cos(),
                theta: target.theta + f64::to_radians(dh),
            };
            // The fixed test plant, and the measured one (which coasts after `stop()`).
            for (plant, p) in [("test plant", Params::test_plant().unwrap()), ("measured", Params::load_default().unwrap())] {
                let r = run(p, start, target, async move |bot| {
                    corrector::run(&mut bot.drive, &bot.loc, &bot.console, target).await;
                });
                let at = format!("{plant} from ({:.1}, {:.1}, {:.0} deg)", start.x, start.y, start.theta.to_degrees());
                assert!(
                    r.err_in() < CORRECT_POS_TOL_IN && r.err_deg().abs() < CORRECT_HEADING_TOL_DEG,
                    "{at}: ended {:.2} in, {:.1} deg off",
                    r.err_in(),
                    r.err_deg()
                );
                assert!(r.log.iter().any(|l| l.contains("Settled")), "{at}: {:?}", r.log.last());
            }
        }
    }
}
