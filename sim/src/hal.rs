//! The sim's implementations of the `v2_core::hal` traits. Motors write commanded volts into the
//! world; sensors read the world's sampled readings; the clock is simulated time and sleeping
//! is what lets the executor advance the physics.

use std::cell::{Cell, RefCell};
use std::fmt;
use std::future::Future;
use std::pin::Pin;
use std::rc::Rc;
use std::task::{Context, Poll};

use v2_core::hal::{Clock, Console, Encoder, Gyro, Hal, Motor};
use v2_core::probe::Probe;
use v2_core::time::{Duration, Instant};

use crate::world::{Pod, Side, World};

pub type SharedWorld = Rc<RefCell<World>>;

/// The simulator platform.
pub struct SimHal;

impl Hal for SimHal {
    type Clock = SimClock;
    type Motor = SimMotor;
    type Gyro = SimImu;
    type Encoder = SimPod;
    type Console = SimConsole;
}

// ---------------------------------------------------------------- time

/// Simulated time plus the earliest deadline any task is waiting for.
#[derive(Default)]
pub struct SimTime {
    now_us: Cell<u64>,
    next_wake_us: Cell<Option<u64>>,
}

impl SimTime {
    pub fn now_us(&self) -> u64 {
        self.now_us.get()
    }
    pub fn set_now_us(&self, t: u64) {
        self.now_us.set(t);
    }
    pub fn take_next_wake(&self) -> Option<u64> {
        self.next_wake_us.take()
    }
    fn wake_at(&self, t: u64) {
        let next = self.next_wake_us.get().map_or(t, |n| n.min(t));
        self.next_wake_us.set(Some(next));
    }
}

fn to_us(t: Instant) -> u64 {
    t.since_epoch().as_micros() as u64
}

#[derive(Clone)]
pub struct SimClock(pub Rc<SimTime>);

impl Clock for SimClock {
    fn now(&self) -> Instant {
        Instant::from_epoch(Duration::from_micros(self.0.now_us()))
    }

    fn sleep_until(&self, deadline: Instant) -> impl Future<Output = ()> {
        Sleep { time: Rc::clone(&self.0), deadline_us: to_us(deadline) }
    }
}

/// Ready once simulated time reaches the deadline. Until then it records the deadline so the
/// executor knows how far it may run the physics.
pub struct Sleep {
    time: Rc<SimTime>,
    deadline_us: u64,
}

impl Future for Sleep {
    type Output = ();
    fn poll(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<()> {
        if self.time.now_us() >= self.deadline_us {
            Poll::Ready(())
        } else {
            self.time.wake_at(self.deadline_us);
            Poll::Pending
        }
    }
}

// ---------------------------------------------------------------- devices

/// One drivetrain side.
pub struct SimMotor {
    pub world: SharedWorld,
    pub side: Side,
}

impl Encoder for SimMotor {
    fn position_deg(&self) -> Option<f64> {
        let w = self.world.borrow();
        Some(w.readings.motor_deg[w.side(self.side)])
    }
}

impl Motor for SimMotor {
    fn set_voltage(&mut self, volts: f64) {
        let mut w = self.world.borrow_mut();
        let i = w.side(self.side);
        w.cmd[i] = volts;
        w.coasting[i] = false;
    }

    /// `DRIVE_BRAKE` is `Coast`: open circuit, the robot rolls on until friction stops it
    /// (`coast.*` in sim_params.json). With only one side braked, that side is modelled as 0 V.
    fn brake(&mut self) {
        let mut w = self.world.borrow_mut();
        let i = w.side(self.side);
        w.cmd[i] = 0.0;
        w.coasting[i] = true;
    }

    fn velocity_rpm(&self) -> Option<f64> {
        let w = self.world.borrow();
        Some(w.readings.motor_rpm[w.side(self.side)])
    }

    fn resync(&mut self) {}
}

pub struct SimImu(pub SharedWorld);

impl Gyro for SimImu {
    fn heading_deg(&self) -> Option<f64> {
        Some(self.0.borrow().readings.imu_rotation_deg.rem_euclid(360.0))
    }
    fn rotation_deg(&self) -> Option<f64> {
        Some(self.0.borrow().readings.imu_rotation_deg)
    }
    /// Clockwise positive here. The real IMU's sign is unverified (see calib.rs).
    fn rate_z_dps(&self) -> Option<f64> {
        Some(self.0.borrow().readings.imu_rate_dps)
    }
}

pub struct SimPod {
    pub world: SharedWorld,
    pub pod: Pod,
}

impl Encoder for SimPod {
    fn position_deg(&self) -> Option<f64> {
        let w = self.world.borrow();
        Some(w.readings.pod_deg[w.pod(self.pod)])
    }
}

// ---------------------------------------------------------------- console

#[derive(Default)]
pub struct ConsoleState {
    /// Controller screen lines 1-3.
    pub lines: RefCell<[String; 3]>,
    /// Log lines with their sim time (seconds).
    pub log: RefCell<Vec<(f64, String)>>,
    /// Print log lines to stdout as they happen.
    pub echo: Cell<bool>,
    /// The last probe and the sim time it was sent at.
    pub probe: Cell<Option<(u64, Probe)>>,
    pub readout_paused: Cell<bool>,
}

#[derive(Clone)]
pub struct SimConsole {
    pub state: Rc<ConsoleState>,
    pub time: Rc<SimTime>,
}

impl Console for SimConsole {
    fn write_line(&self, line: u8, text: fmt::Arguments) -> bool {
        if let Some(slot) = self.state.lines.borrow_mut().get_mut(usize::from(line).wrapping_sub(1)) {
            *slot = text.to_string();
        }
        true
    }

    fn is_connected(&self) -> bool {
        true
    }

    fn log(&self, text: fmt::Arguments) {
        let t = self.time.now_us() as f64 * 1e-6;
        let line = text.to_string();
        if self.state.echo.get() {
            println!("[{t:7.3} s] {line}");
        }
        self.state.log.borrow_mut().push((t, line));
    }

    fn pause_readout(&self) {
        self.state.readout_paused.set(true);
    }

    fn probe(&self, probe: &Probe) {
        self.state.probe.set(Some((self.time.now_us(), *probe)));
    }
}
