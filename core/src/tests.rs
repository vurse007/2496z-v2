//! Host tests for the timing and motion-generation pieces.

use core::cell::Cell;
use core::future::Future;
use core::pin::pin;
use core::task::{Context, Poll, Waker};

use alloc::rc::Rc;

use crate::hal::Clock;
use crate::localization::Pose;
use crate::ramsete::profile::{Limits, Profile};
use crate::ramsete::trajectory::Trajectory;
use crate::ramsete::Move;
use crate::ticker::Ticker;
use crate::time::{Duration, Instant};

/// A clock whose sleeps finish immediately by jumping time to the deadline.
#[derive(Clone, Default)]
struct JumpClock(Rc<Cell<Duration>>);

impl Clock for JumpClock {
    fn now(&self) -> Instant {
        Instant::from_epoch(self.0.get())
    }
    fn sleep_until(&self, deadline: Instant) -> impl Future<Output = ()> {
        if deadline.since_epoch() > self.0.get() {
            self.0.set(deadline.since_epoch());
        }
        core::future::ready(())
    }
}

fn block_on<F: Future>(f: F) -> F::Output {
    let mut f = pin!(f);
    let mut cx = Context::from_waker(Waker::noop());
    loop {
        if let Poll::Ready(v) = f.as_mut().poll(&mut cx) {
            return v;
        }
    }
}

#[test]
fn ticker_runs_on_a_fixed_grid_and_reanchors_after_overrun() {
    let clock = JumpClock::default();
    let mut t = Ticker::new(&clock, Duration::from_millis(10));
    block_on(t.tick());
    assert_eq!(clock.now().since_epoch(), Duration::from_millis(10));
    block_on(t.tick());
    assert_eq!(clock.now().since_epoch(), Duration::from_millis(20));
    // Work overran by 25 ms: the next tick is a full period after "now", not a burst.
    clock.0.set(Duration::from_millis(55));
    block_on(t.tick()); // deadline 30 ms already passed -> returns, re-anchors to 65
    block_on(t.tick());
    assert_eq!(clock.now().since_epoch(), Duration::from_millis(65));
}

#[test]
fn profile_starts_and_ends_at_rest_within_limits() {
    let lim = Limits { v_max: 1.3, a_max: 2.5, jerk_time: 0.1 };
    let p = Profile::new(1.2192, 0.0, 0.0, &lim);
    let v: alloc::vec::Vec<f64> = p.speeds().collect();
    assert_eq!(v[0], 0.0);
    assert!(v.last().unwrap().abs() < 1e-12);
    assert!(v.iter().all(|&s| s <= lim.v_max + 1e-9));
}

#[test]
fn straight_48_trajectory_ends_on_target() {
    let mut traj = Trajectory::new();
    let mv = Move::to(0.0, 48.0, 0.0);
    assert!(traj.path(Pose::ORIGIN, mv.target(), false, 0.0, 0.0, &mv.limits()).is_ok());
    let last = traj.samples().last().copied().unwrap();
    assert!((last.y - 48.0 * 0.0254).abs() < 1e-3, "ends at y = {} m", last.y);
    assert!(last.x.abs() < 1e-9 && last.v.abs() < 1e-9);
    assert!(traj.samples().iter().all(|s| s.omega.abs() < 1e-9));
}
