//! One simulation: the world, the core control code wired to it exactly like `Robot::new` wires
//! it to hardware, and the loop that alternates "poll the tasks" with "run the physics to the
//! next deadline". Both the headless CLI and the visualizer drive this; neither has physics of
//! its own.
//!
//! The only thing a `Sim` can run is a routine from core's auton registry
//! (`v2_core::auton::Routine`, the list `autonomous()` dispatches), via `Bot::run_routine`.

use std::cell::RefCell;
use std::future::Future;
use std::rc::Rc;

use v2_core::angle::wrap_to_pi;
use v2_core::auton::{Bot, Routine};
use v2_core::config;
use v2_core::drive::Drivetrain;
use v2_core::hal::Encoder;
use v2_core::localization::{Localizer, Pose, TrackingWheel};
use v2_core::probe::Probe;

use crate::exec::Executor;
use crate::hal::{ConsoleState, SimClock, SimConsole, SimHal, SimImu, SimMotor, SimPod, SimTime};
use crate::params::Params;
use crate::physics::{Body, IN_TO_M};
use crate::trace::Row;
use crate::world::{Pod, Side, World};

const TICK_US: u64 = 10_000;
const AUTON_TASK: &str = "auton";

#[derive(Clone, Debug)]
pub struct Options {
    pub seed: u64,
    pub noise: bool,
    /// Print the code's log lines to stdout as they happen.
    pub echo_log: bool,
}

/// The defaults every entry point uses when no flag overrides them: seed 42, noise off.
impl Default for Options {
    fn default() -> Self {
        Self { seed: 42, noise: false, echo_log: false }
    }
}

/// Routines the sim can run: everything in the registry except the robot-only CALIB ones.
pub fn runnable() -> impl Iterator<Item = Routine> {
    Routine::ALL.iter().copied().filter(|r| !r.robot_only())
}

/// The routine `autonomous()` runs (`AUTON` (core/src/autons.rs)), if the sim can run it.
pub fn default_routine() -> Result<Routine, String> {
    check(v2_core::autons::AUTON)
}

/// `name` from the registry, if the sim can run it.
pub fn routine_named(name: &str) -> Result<Routine, String> {
    let r = Routine::from_name(name).ok_or_else(|| format!("no routine `{name}` in the auton registry (sim can run: {})", runnable_names()))?;
    check(r)
}

fn check(r: Routine) -> Result<Routine, String> {
    if r.robot_only() {
        Err(format!(
            "{} is robot-only (CALIB runs on the real drivetrain; try `cargo run -p sim --example calib_print`); the sim can run: {}",
            r.name(),
            runnable_names()
        ))
    } else {
        Ok(r)
    }
}

pub fn runnable_names() -> String {
    runnable().map(Routine::name).collect::<Vec<_>>().join(", ")
}

pub struct Sim {
    pub world: Rc<RefCell<World>>,
    time: Rc<SimTime>,
    pub console: Rc<ConsoleState>,
    /// Handle to the same odometry the code uses.
    pub loc: Localizer<SimHal>,
    exec: Executor,
    /// What is running: the routine's name, or the label given to `with_bot`.
    pub label: &'static str,
    pub trace: Vec<Row>,
    last_row_us: Option<u64>,
    /// Phase of the last probe (`follow`, corrector phase), for the trace.
    last_phase: &'static str,
}

impl Sim {
    /// A fresh run of `routine`: robot placed at the routine's start pose, at rest, time 0,
    /// empty trace. Nothing runs until `run_until`.
    pub fn new(params: Params, routine: Routine, opts: &Options) -> Result<Self, String> {
        let routine = check(routine)?;
        // The robot's `autonomous()` path: `Bot::run_routine` from the core registry.
        Ok(Self::with_bot(params, routine.start_pose(), opts, routine.name(), move |mut bot| async move {
            bot.run_routine(routine).await;
        }))
    }

    /// Run arbitrary code on a `Bot` wired exactly like `new`'s, starting at `start`. For tests
    /// and the diagnostics example only: the CLI and the visualizer run registry routines via
    /// `new`. `f` gets the bot with odometry already reset to `start`.
    pub fn with_bot<F, Fut>(params: Params, start: Pose, opts: &Options, label: &'static str, f: F) -> Self
    where
        F: FnOnce(Bot<SimHal>) -> Fut,
        Fut: Future<Output = ()> + 'static,
    {
        let time = Rc::new(SimTime::default());
        let clock = SimClock(Rc::clone(&time));
        let world = Rc::new(RefCell::new(World::new(
            params,
            Body::at(start.x, start.y, start.theta),
            opts.seed,
            opts.noise,
        )));

        // Same order as Robot::new: drivetrain, odometry (IMU + pods), then the screen.
        let motor = |side| SimMotor { world: Rc::clone(&world), side };
        let drive = Drivetrain::<SimHal>::new(motor(Side::Left), motor(Side::Right), clock.clone());
        let pod = |pod, cfg| TrackingWheel::new(SimPod { world: Rc::clone(&world), pod }, cfg);
        let vertical = config::VERTICAL_POD.map(|cfg| pod(Pod::Vertical, cfg));
        let horizontal = config::HORIZONTAL_POD.map(|cfg| pod(Pod::Horizontal, cfg));
        let drive_enc: Rc<dyn Encoder> = drive.encoders();
        let loc = Localizer::<SimHal>::new(SimImu(Rc::clone(&world)), vertical, horizontal, drive_enc);
        loc.reset(start);

        let console_state = Rc::new(ConsoleState::default());
        console_state.echo.set(opts.echo_log);
        let console = SimConsole { state: Rc::clone(&console_state), time: Rc::clone(&time) };

        let mut exec = Executor::default();
        exec.spawn("odometry", loc.task(clock.clone()));

        let bot = Bot::new(drive, loc.clone(), console);
        exec.spawn(AUTON_TASK, f(bot));

        Self {
            world,
            time,
            console: console_state,
            loc,
            exec,
            label,
            trace: Vec::new(),
            last_row_us: None,
            last_phase: "idle",
        }
    }

    pub fn now_us(&self) -> u64 {
        self.time.now_us()
    }

    pub fn t_s(&self) -> f64 {
        self.now_us() as f64 * 1e-6
    }

    pub fn auton_done(&self) -> bool {
        self.exec.is_done(AUTON_TASK)
    }

    /// Run tasks and physics until simulated time reaches `until_us`.
    pub fn run_until(&mut self, until_us: u64) {
        loop {
            self.exec.poll_all();
            self.record_row();
            let now = self.now_us();
            if now >= until_us {
                return;
            }
            let target = self.time.take_next_wake().map_or(until_us, |w| w.min(until_us));
            let mut world = self.world.borrow_mut();
            world.advance_to(target);
            self.time.set_now_us(world.now_us);
        }
    }

    /// Headless: run the auton to the end, then `tail_s` more (coast-down), at most `max_s`.
    /// Returns whether the auton finished on its own.
    pub fn run_auton(&mut self, max_s: f64, tail_s: f64) -> bool {
        let max_us = (max_s * 1e6) as u64;
        while !self.auton_done() && self.now_us() < max_us {
            let next = self.now_us() + TICK_US;
            self.run_until(next);
        }
        let finished = self.auton_done();
        let end = self.now_us() + (tail_s * 1e6) as u64;
        self.run_until(end);
        finished
    }

    /// One trace row per 10 ms tick, taken right after the tasks ran at that instant.
    fn record_row(&mut self) {
        let now = self.now_us();
        if now % TICK_US != 0 || self.last_row_us == Some(now) {
            return;
        }
        self.last_row_us = Some(now);
        let row = self.snapshot();
        self.trace.push(row);
    }

    /// The current state as a trace row (the visualizer's HUD reads this too).
    pub fn snapshot(&mut self) -> Row {
        let now = self.now_us();
        let w = self.world.borrow();
        let b = w.body;
        let odom = self.loc.pose();
        let true_theta = wrap_to_pi(b.theta);
        let mut row = Row {
            t: now as f64 * 1e-6,
            true_x: b.x_in,
            true_y: b.y_in,
            true_theta: true_theta.to_degrees(),
            odom_x: odom.x,
            odom_y: odom.y,
            odom_theta: odom.theta.to_degrees(),
            ref_x: f64::NAN,
            ref_y: f64::NAN,
            ref_theta: f64::NAN,
            cmd_v: f64::NAN,
            cmd_omega: f64::NAN,
            target_left: f64::NAN,
            target_right: f64::NAN,
            volts_left: w.cmd[0],
            volts_right: w.cmd[1],
            applied_left: b.volts_left,
            applied_right: b.volts_right,
            true_v: b.v,
            true_omega: b.w,
            track_err_in: f64::NAN,
            track_err_deg: f64::NAN,
            odom_err_in: (odom.x - b.x_in).hypot(odom.y - b.y_in),
            odom_err_deg: wrap_to_pi(odom.theta - true_theta).to_degrees(),
            phase: String::new(),
        };
        // Probe from this same instant only (an old one means that loop isn't running now).
        let fresh = self.console.probe.get().filter(|(t, _)| *t == now).map(|(_, p)| p);
        match fresh {
            Some(Probe::Follow(f)) => {
                self.last_phase = "follow";
                row.ref_x = f.ref_x_m / IN_TO_M;
                row.ref_y = f.ref_y_m / IN_TO_M;
                row.ref_theta = f.ref_theta.to_degrees();
                row.cmd_v = f.v_cmd;
                row.cmd_omega = f.omega_cmd;
                row.target_left = f.left_target;
                row.target_right = f.right_target;
                row.track_err_in = f.track_err_in;
                row.track_err_deg = f.track_err_deg;
            }
            Some(Probe::Correct { phase, .. }) => self.last_phase = phase,
            None => self.last_phase = if self.exec.is_done(AUTON_TASK) { "done" } else { "idle" },
        }
        row.phase = self.last_phase.to_string();
        row
    }
}
