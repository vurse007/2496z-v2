//! The autons the sim can run, by name. Every one is the `v2_core` code the robot runs; this file
//! only maps names to it.

use std::future::Future;
use std::pin::Pin;

use v2_core::auton::{Bot, run_steps, tests};
use v2_core::localization::Pose;

use crate::hal::SimHal;

pub const AUTONS: &[(&str, &str)] = &[
    ("straight_48", "tests::straight_48: 48 in straight ahead, Ramsete, no corrector"),
    ("test_move", "TEST_MOVE (the robot's configured auton): to (24, 48, 90 deg) with the corrector"),
    ("phase_1", "tests::phase_1: 36 in at half speed, open loop (feedforward + wheel loop only)"),
    ("phase_2", "tests::phase_2: curve to (24, 36, 90 deg), wait, reverse home"),
    ("phase_3", "tests::phase_3: phase 2 with the corrector on both moves"),
    ("phase_4", "tests::phase_4: chained moves with a mid-chain action, then stop-and-go"),
];

pub type AutonFuture = Pin<Box<dyn Future<Output = ()>>>;

/// The auton as a future that owns the bot, or `None` for an unknown name.
pub fn start(name: &str, mut bot: Bot<SimHal>) -> Option<AutonFuture> {
    let steps = match name {
        "test_move" => return Some(Box::pin(async move { bot.test_move().await })),
        "straight_48" => tests::straight_48(),
        "phase_1" => tests::phase_1(),
        "phase_2" => tests::phase_2(),
        "phase_3" => tests::phase_3(),
        "phase_4" => tests::phase_4(),
        _ => return None,
    };
    Some(Box::pin(async move { run_steps(&mut bot, Pose::ORIGIN, steps).await }))
}

pub fn names() -> String {
    AUTONS.iter().map(|(n, _)| *n).collect::<Vec<_>>().join(", ")
}
