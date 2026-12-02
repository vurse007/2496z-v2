//! Time without an OS. `Instant` is a point on whatever timeline the platform's `Clock` runs
//! (time since boot on the brain, simulated time in the sim). Only differences between two
//! `Instant`s from the same clock mean anything, exactly like `std::time::Instant`.

use core::ops::{Add, AddAssign, Sub};

pub use core::time::Duration;

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug, Default)]
pub struct Instant(Duration);

impl Instant {
    /// The clock's zero (boot on the robot, the start of a run in the sim).
    pub const EPOCH: Self = Self(Duration::ZERO);

    pub const fn from_epoch(since_epoch: Duration) -> Self {
        Self(since_epoch)
    }

    pub const fn since_epoch(self) -> Duration {
        self.0
    }

    /// `self - earlier`, or zero if `earlier` is later (same as `std::time::Instant`).
    pub fn duration_since(self, earlier: Self) -> Duration {
        self.0.saturating_sub(earlier.0)
    }
}

impl Add<Duration> for Instant {
    type Output = Self;
    fn add(self, d: Duration) -> Self {
        Self(self.0 + d)
    }
}

impl AddAssign<Duration> for Instant {
    fn add_assign(&mut self, d: Duration) {
        self.0 += d;
    }
}

impl Sub for Instant {
    type Output = Duration;
    fn sub(self, earlier: Self) -> Duration {
        self.duration_since(earlier)
    }
}
