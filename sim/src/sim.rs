//! One simulation: the world, the core control code wired to it exactly like `Robot::new` wires
//! it to hardware, and the loop that alternates "poll the tasks" with "run the physics to the
//! next deadline". Both the headless CLI and the visualizer drive this; neither has physics of
//! its own.

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use v2_core::angle::wrap_to_pi;
use v2_core::auton::Bot;
use v2_core::config::{self, LOOP_PERIOD};
use v2_core::drive::Drivetrain;
use v2_core::hal::Encoder;
use v2_core::localization::{Localizer, Pose, TrackingWheel};
use v2_core::probe::Probe;
use v2_core::ticker::Ticker;

use crate::autons;
use crate::exec::Executor;
use crate::hal::{ConsoleState, SimClock, SimConsole, SimHal, SimImu, SimMotor, SimPod, SimTime};
use crate::params::Params;
use crate::physics::{Body, IN_TO_M};
use crate::trace::Row;
use crate::world::{Pod, Side, World};

const TICK_US: u64 = 10_000;
const AUTON_TASK: &str = "auton";

#[derive(Clone, Debug)]
pub enum Mode {
    /// Run a named auton (see `autons::AUTONS`).
    Auton(String),
    /// Driver control: `Drivetrain::split_arcade` fed from `Sim::input` every 10 ms.
    Manual,
}

#[derive(Clone, Debug)]
pub struct Options {
    pub seed: u64,
    pub noise: bool,
    /// Print the code's log lines to stdout as they happen.
    pub echo_log: bool,
    /// Where the robot starts (odometry is reset to the same pose).
    pub start: Pose,
}

impl Default for Options {
    fn default() -> Self {
        Self { seed: 42, noise: false, echo_log: false, start: Pose::ORIGIN }
    }
}

pub struct Sim {
    pub world: Rc<RefCell<World>>,
    time: Rc<SimTime>,
    pub console: Rc<ConsoleState>,
    /// Handle to the same odometry the code uses.
    pub loc: Localizer<SimHal>,
    exec: Executor,
    /// Manual mode stick values (forward, turn), -127..=127.
    pub input: Rc<Cell<(i8, i8)>>,
    pub mode: Mode,
    pub trace: Vec<Row>,
    last_row_us: Option<u64>,
    /// Phase of the last probe (`follow`, corrector phase), for the trace.
    last_phase: &'static str,
}

impl Sim {
    pub fn new(params: Params, mode: Mode, opts: &Options) -> Result<Self, String> {
        let time = Rc::new(SimTime::default());
        let clock = SimClock(Rc::clone(&time));
        let start = opts.start;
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

        let input = Rc::new(Cell::new((0i8, 0i8)));
        match &mode {
            Mode::Auton(name) => {
                let bot = Bot::new(drive, loc.clone(), console);
                let fut = autons::start(name, bot)
                    .ok_or_else(|| format!("unknown auton `{name}` (known: {})", autons::names()))?;
                exec.spawn(AUTON_TASK, fut);
            }
            Mode::Manual => {
                exec.spawn("driver", driver(drive, Rc::clone(&input), clock));
            }
        }

        Ok(Self {
            world,
            time,
            console: console_state,
            loc,
            exec,
            input,
            mode,
            trace: Vec::new(),
            last_row_us: None,
            last_phase: "idle",
        })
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
            None => {
                self.last_phase = match self.mode {
                    Mode::Manual => "manual",
                    Mode::Auton(_) if self.exec.is_done(AUTON_TASK) => "done",
                    Mode::Auton(_) => "idle",
                }
            }
        }
        row.phase = self.last_phase.to_string();
        row
    }
}

/// Driver control in manual mode: the drive half of `Robot::driver`, with the stick values
/// coming from the keyboard instead of the controller. The mapping is core's `split_arcade`.
async fn driver(mut drive: Drivetrain<SimHal>, input: Rc<Cell<(i8, i8)>>, clock: SimClock) {
    let mut ticker = Ticker::new(&clock, LOOP_PERIOD);
    loop {
        let (forward, turn) = input.get();
        drive.split_arcade(forward, turn);
        ticker.tick().await;
    }
}
