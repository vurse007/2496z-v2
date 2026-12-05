//! The simulated robot: true body (physics), commanded motor volts, and the sensor readings the
//! control code is allowed to see. Odometry is fed only from `pod_deg` / `imu_*` here, never
//! from the true pose.

use std::f64::consts::PI;

use crate::params::Params;
use crate::physics::{Body, IN_TO_M, Model};
use crate::rng::Rng;

/// Physics substep.
pub const PHYSICS_DT_US: u64 = 1_000;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Side {
    Left,
    Right,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Pod {
    Vertical,
    Horizontal,
}

/// Sensor values as the devices report them, refreshed every sensor period (sample-and-hold).
#[derive(Clone, Copy, Debug, Default)]
pub struct Readings {
    pub motor_deg: [f64; 2],
    pub motor_rpm: [f64; 2],
    pub pod_deg: [f64; 2],
    pub imu_rotation_deg: f64,
    pub imu_rate_dps: f64,
}

pub struct World {
    pub params: Params,
    pub model: Model,
    pub body: Body,
    /// Volts the code last commanded per side (0 after `brake()`).
    pub cmd: [f64; 2],
    /// Side braked in `Coast` mode (`brake()`), until the next `set_voltage`.
    pub coasting: [bool; 2],
    pub now_us: u64,
    /// True accumulated sensor quantities (before sampling noise).
    motor_deg: [f64; 2],
    pod_deg: [f64; 2],
    /// Heading when the IMU was "calibrated" (sim start); the IMU reads rotation from here.
    imu_zero: f64,
    pub readings: Readings,
    next_sensor_us: u64,
    next_motor_us: u64,
    sensor_period_us: u64,
    motor_period_us: u64,
    rng: Rng,
    noise: bool,
    // geometry the *physics* uses (truth), from params
    motor_deg_per_m: f64,
    motor_rpm_per_mps: f64,
    pod_deg_per_m: [f64; 2],
    pod_offset_m: [f64; 2],
}

impl World {
    pub fn new(params: Params, start: Body, seed: u64, noise: bool) -> Self {
        let model = Model::from_params(&params);
        let wheel_circ_m = PI * params.drivetrain.wheel_diameter_in.value * IN_TO_M;
        let gear = params.drivetrain.gear_ratio.value;
        let pods = &params.pods;
        let mut w = Self {
            model,
            body: start,
            cmd: [0.0; 2],
            coasting: [true; 2],
            now_us: 0,
            motor_deg: [0.0; 2],
            pod_deg: [0.0; 2],
            imu_zero: 0.0,
            readings: Readings::default(),
            next_sensor_us: 0,
            next_motor_us: 0,
            sensor_period_us: (params.sensors.sensor_period_ms.value * 1000.0).round() as u64,
            motor_period_us: (params.sensors.motor_period_ms.value * 1000.0).round() as u64,
            rng: Rng::new(seed),
            noise,
            motor_deg_per_m: 360.0 / (wheel_circ_m * gear),
            motor_rpm_per_mps: 60.0 / (wheel_circ_m * gear),
            pod_deg_per_m: [
                360.0 / (PI * pods.vertical_wheel_diameter_in.value * IN_TO_M),
                360.0 / (PI * pods.horizontal_wheel_diameter_in.value * IN_TO_M),
            ],
            pod_offset_m: [pods.vertical_offset_in.value * IN_TO_M, pods.horizontal_offset_in.value * IN_TO_M],
            params,
        };
        w.sample(true, true);
        w
    }

    pub fn t_s(&self) -> f64 {
        self.now_us as f64 * 1e-6
    }

    /// Run the physics forward to `target_us` in 1 ms substeps, refreshing sensor readings on
    /// their own periods.
    pub fn advance_to(&mut self, target_us: u64) {
        while self.now_us < target_us {
            let dt_us = PHYSICS_DT_US.min(target_us - self.now_us);
            let dt = dt_us as f64 * 1e-6;
            let step = if self.coasting == [true; 2] {
                self.body.coast(&self.model, dt)
            } else {
                self.body.step(&self.model, self.cmd[0], self.cmd[1], dt)
            };

            // Drive motor encoders: wheel surface travel -> motor degrees (true geometry).
            self.motor_deg[0] += step.left_m * self.motor_deg_per_m;
            self.motor_deg[1] += step.right_m * self.motor_deg_per_m;

            // Tracking pods. Vertical pod `o` left of centre reads forward + o*dθ (clockwise turn
            // moves a left-side point forward); horizontal pod `o` forward reads 0 sideways + o*dθ.
            // A pure differential drive never slides sideways; slip noise is the only lateral term.
            let mut d_vert = step.forward_m + self.pod_offset_m[0] * step.turn_rad;
            let mut d_horiz = self.pod_offset_m[1] * step.turn_rad;
            if self.noise {
                let slip = self.params.noise.pod_slip_frac_std.value;
                d_vert *= 1.0 + self.rng.gauss(slip);
                d_horiz += step.forward_m.abs() * self.rng.gauss(slip);
            }
            self.pod_deg[0] += d_vert * self.pod_deg_per_m[0];
            self.pod_deg[1] += d_horiz * self.pod_deg_per_m[1];

            self.now_us += dt_us;
            let sensors = self.now_us >= self.next_sensor_us;
            let motors = self.now_us >= self.next_motor_us;
            if sensors || motors {
                self.sample(sensors, motors);
            }
        }
    }

    fn sample(&mut self, sensors: bool, motors: bool) {
        let n = &self.params.noise;
        let noise = self.noise;
        if sensors {
            for i in 0..2 {
                let e = if noise { self.rng.gauss(n.pod_deg_std.value) } else { 0.0 };
                self.readings.pod_deg[i] = self.pod_deg[i] + e;
            }
            let drift = if noise { n.imu_drift_dps.value * self.t_s() } else { 0.0 };
            let e = if noise { self.rng.gauss(n.imu_heading_deg_std.value) } else { 0.0 };
            self.readings.imu_rotation_deg = (self.body.theta - self.imu_zero).to_degrees() + drift + e;
            self.readings.imu_rate_dps = self.body.w.to_degrees();
            self.next_sensor_us = self.now_us + self.sensor_period_us;
        }
        if motors {
            let (l, r) = self.body.wheel_speeds(&self.model);
            for (i, speed) in [l, r].into_iter().enumerate() {
                let e = if noise { self.rng.gauss(n.motor_rpm_std.value) } else { 0.0 };
                self.readings.motor_rpm[i] = speed * self.motor_rpm_per_mps + e;
                self.readings.motor_deg[i] = self.motor_deg[i];
            }
            self.next_motor_us = self.now_us + self.motor_period_us;
        }
    }

    pub fn side(&self, s: Side) -> usize {
        match s {
            Side::Left => 0,
            Side::Right => 1,
        }
    }

    pub fn pod(&self, p: Pod) -> usize {
        match p {
            Pod::Vertical => 0,
            Pod::Horizontal => 1,
        }
    }
}
