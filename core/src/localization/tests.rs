//! Odometry math on hand-made readings (no hardware, no sim).

use super::odom::{Odometry, Reading};
use super::Pose;

fn reading(v: f64, h: f64, imu: f64) -> Reading {
    Reading { vertical_in: Some(v), horizontal_in: Some(h), imu_heading_deg: Some(imu) }
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() < tol
}

#[test]
fn straight_forward_moves_plus_y() {
    let mut odom = Odometry::new(0.0, 0.0);
    odom.reset(Pose::ORIGIN, &reading(0.0, 0.0, 0.0));
    for i in 1..=100 {
        odom.update(&reading(i as f64 * 0.48, 0.0, 0.0));
    }
    let p = odom.pose();
    assert!(close(p.x, 0.0, 1e-9) && close(p.y, 48.0, 1e-9), "{p:?}");
}

#[test]
fn facing_east_forward_moves_plus_x() {
    // IMU reads 90 deg clockwise from where it was zeroed: facing +X ("east").
    let mut odom = Odometry::new(0.0, 0.0);
    odom.reset(Pose { x: 0.0, y: 0.0, theta: core::f64::consts::FRAC_PI_2 }, &reading(0.0, 0.0, 90.0));
    for i in 1..=10 {
        odom.update(&reading(i as f64, 0.0, 90.0));
    }
    let p = odom.pose();
    assert!(close(p.x, 10.0, 1e-9) && close(p.y, 0.0, 1e-9), "{p:?}");
}

#[test]
fn spin_in_place_with_offset_pods_stays_put() {
    // Vertical pod 3 in left of center, horizontal pod 2 in forward. Spinning clockwise by dθ
    // makes them read offset * dθ (that's what the offsets cancel).
    let (ov, oh) = (3.0, 2.0);
    let mut odom = Odometry::new(ov, oh);
    odom.reset(Pose::ORIGIN, &reading(0.0, 0.0, 0.0));
    let mut turned: f64 = 0.0;
    for _ in 0..360 {
        turned += 1.0;
        let th = turned.to_radians();
        odom.update(&reading(ov * th, oh * th, turned % 360.0));
    }
    let p = odom.pose();
    assert!(close(p.x, 0.0, 1e-6) && close(p.y, 0.0, 1e-6), "{p:?}");
}

#[test]
fn reset_latches_heading_offset_and_baseline() {
    let mut odom = Odometry::new(0.0, 0.0);
    // IMU already at 37 deg and the pod at 100 in when the auton says "you're at the origin".
    odom.reset(Pose::ORIGIN, &reading(100.0, 5.0, 37.0));
    odom.update(&reading(100.0, 5.0, 37.0));
    let p = odom.pose();
    assert!(close(p.x, 0.0, 1e-12) && close(p.y, 0.0, 1e-12) && close(p.theta, 0.0, 1e-12), "{p:?}");
}

#[test]
fn missing_reading_is_picked_up_next_tick() {
    let mut odom = Odometry::new(0.0, 0.0);
    odom.reset(Pose::ORIGIN, &reading(0.0, 0.0, 0.0));
    odom.update(&Reading { vertical_in: None, horizontal_in: Some(0.0), imu_heading_deg: Some(0.0) });
    odom.update(&reading(12.0, 0.0, 0.0));
    assert!(close(odom.pose().y, 12.0, 1e-12));
}
