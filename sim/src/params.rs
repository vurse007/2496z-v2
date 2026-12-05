//! `sim_params.json`: every physical number the simulator uses. Nothing physical is hardcoded
//! in the sim; it all comes from this file.

use std::path::Path;

use serde::Deserialize;

/// One parameter: its value plus where it came from. `status` is `PLACEHOLDER` until it has
/// been measured (CALIB + fitter).
#[derive(Clone, Debug, Deserialize)]
pub struct P {
    pub value: f64,
    pub status: String,
    #[serde(default)]
    pub source: String,
}

impl P {
    pub fn is_placeholder(&self) -> bool {
        self.status.eq_ignore_ascii_case("PLACEHOLDER")
    }
}

#[derive(Clone, Debug, Deserialize)]
pub struct Drivetrain {
    pub track_width_in: P,
    pub wheel_diameter_in: P,
    pub gear_ratio: P,
}

/// `V = kS*sgn(v) + kV*v + kA*a`.
#[derive(Clone, Debug, Deserialize)]
#[allow(non_snake_case, reason = "kS/kV/kA are the standard names")]
pub struct Ff {
    pub kS: P,
    pub kV: P,
    pub kA: P,
}

#[derive(Clone, Debug, Deserialize)]
pub struct MotorP {
    pub tau_s: P,
    pub max_vel_mps: P,
    pub max_accel_mps2: P,
}

/// Drive motors in `Coast` brake mode (`DRIVE_BRAKE`): after `brake()` the motors are open
/// circuit, so the robot slows only by friction (constant deceleration), not by back-EMF.
#[derive(Clone, Debug, Deserialize)]
pub struct Coast {
    pub linear_decel_mps2: P,
    pub angular_decel_radps2: P,
}

/// Forward vs reverse (CALIB_PRINT runs the straight tests facing both ways to separate them).
#[derive(Clone, Debug, Deserialize)]
pub struct Direction {
    /// Extra linear volts the robot needs driving forward rather than in reverse.
    pub linear_fwd_extra_v: P,
    /// Floor slope, degrees, uphill toward field +Y.
    pub floor_slope_deg: P,
}

/// How friction splits between the sides and the axes (see `physics.rs`).
#[derive(Clone, Debug, Deserialize)]
pub struct Friction {
    /// Volts less friction on the left side than the right (half each way): the left side
    /// runs ahead in open loop, forward and in reverse.
    pub left_easier_v: P,
    /// Length (m) over which side scrub fades while the robot rolls forward: the scrub torque is
    /// `(kS_ang - kS_lin) * w*L / |(v, w*L)|`. 0 = no coupling: a separate static-friction kS on
    /// the linear and angular axes.
    pub scrub_fade_m: P,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Pods {
    pub vertical_wheel_diameter_in: P,
    pub vertical_offset_in: P,
    pub horizontal_wheel_diameter_in: P,
    pub horizontal_offset_in: P,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Sensors {
    pub sensor_period_ms: P,
    pub motor_period_ms: P,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Noise {
    pub pod_deg_std: P,
    pub pod_slip_frac_std: P,
    pub imu_heading_deg_std: P,
    pub imu_drift_dps: P,
    pub motor_rpm_std: P,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Visual {
    pub robot_size_in: P,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Params {
    pub drivetrain: Drivetrain,
    pub linear: Ff,
    pub angular: Ff,
    pub motor: MotorP,
    pub coast: Coast,
    pub direction: Direction,
    pub friction: Friction,
    pub pods: Pods,
    pub sensors: Sensors,
    pub noise: Noise,
    pub visual: Visual,
}

/// The default file, next to this crate's `Cargo.toml`.
pub const DEFAULT_PATH: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/sim_params.json");

impl Params {
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let p: Self = serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        p.check()?;
        Ok(p)
    }

    pub fn load_default() -> Result<Self, String> {
        Self::load(Path::new(DEFAULT_PATH))
    }

    fn check(&self) -> Result<(), String> {
        let positive = [
            ("drivetrain.track_width_in", &self.drivetrain.track_width_in),
            ("drivetrain.wheel_diameter_in", &self.drivetrain.wheel_diameter_in),
            ("drivetrain.gear_ratio", &self.drivetrain.gear_ratio),
            ("linear.kA", &self.linear.kA),
            ("angular.kA", &self.angular.kA),
            ("pods.vertical_wheel_diameter_in", &self.pods.vertical_wheel_diameter_in),
            ("pods.horizontal_wheel_diameter_in", &self.pods.horizontal_wheel_diameter_in),
            ("sensors.sensor_period_ms", &self.sensors.sensor_period_ms),
            ("sensors.motor_period_ms", &self.sensors.motor_period_ms),
        ];
        for (name, p) in positive {
            if !(p.value > 0.0 && p.value.is_finite()) {
                return Err(format!("sim_params.json: {name} must be > 0 (got {})", p.value));
            }
        }
        for (name, p) in self.all() {
            let signed = name.ends_with("_offset_in") || name.starts_with("direction.") || name == "friction.left_easier_v";
            if !p.value.is_finite() || (p.value < 0.0 && !signed) {
                return Err(format!("sim_params.json: {name} = {} is not allowed", p.value));
            }
        }
        Ok(())
    }

    /// Every parameter with its dotted name, in file order.
    pub fn all(&self) -> Vec<(&'static str, &P)> {
        vec![
            ("drivetrain.track_width_in", &self.drivetrain.track_width_in),
            ("drivetrain.wheel_diameter_in", &self.drivetrain.wheel_diameter_in),
            ("drivetrain.gear_ratio", &self.drivetrain.gear_ratio),
            ("linear.kS", &self.linear.kS),
            ("linear.kV", &self.linear.kV),
            ("linear.kA", &self.linear.kA),
            ("angular.kS", &self.angular.kS),
            ("angular.kV", &self.angular.kV),
            ("angular.kA", &self.angular.kA),
            ("motor.tau_s", &self.motor.tau_s),
            ("motor.max_vel_mps", &self.motor.max_vel_mps),
            ("motor.max_accel_mps2", &self.motor.max_accel_mps2),
            ("coast.linear_decel_mps2", &self.coast.linear_decel_mps2),
            ("coast.angular_decel_radps2", &self.coast.angular_decel_radps2),
            ("direction.linear_fwd_extra_v", &self.direction.linear_fwd_extra_v),
            ("direction.floor_slope_deg", &self.direction.floor_slope_deg),
            ("friction.left_easier_v", &self.friction.left_easier_v),
            ("friction.scrub_fade_m", &self.friction.scrub_fade_m),
            ("pods.vertical_wheel_diameter_in", &self.pods.vertical_wheel_diameter_in),
            ("pods.vertical_offset_in", &self.pods.vertical_offset_in),
            ("pods.horizontal_wheel_diameter_in", &self.pods.horizontal_wheel_diameter_in),
            ("pods.horizontal_offset_in", &self.pods.horizontal_offset_in),
            ("sensors.sensor_period_ms", &self.sensors.sensor_period_ms),
            ("sensors.motor_period_ms", &self.sensors.motor_period_ms),
            ("noise.pod_deg_std", &self.noise.pod_deg_std),
            ("noise.pod_slip_frac_std", &self.noise.pod_slip_frac_std),
            ("noise.imu_heading_deg_std", &self.noise.imu_heading_deg_std),
            ("noise.imu_drift_dps", &self.noise.imu_drift_dps),
            ("noise.motor_rpm_std", &self.noise.motor_rpm_std),
            ("visual.robot_size_in", &self.visual.robot_size_in),
        ]
    }

    /// `sim_params.json` with the drivetrain set to the approximate Dec 1, 2026 plant that the
    /// controller and fitter tests were written against (a 60 ms motor lag, a 3 m/s^2 traction
    /// limit the 7 V step hits). Pod offsets stay as measured (they match `config.rs`, as the
    /// pods always have in the tests). Tests pin their plant with this so a new robot measurement in
    /// `sim_params.json` doesn't silently change what they test; the measured plant has its own
    /// test (`sim_reproduces_the_dec_4_robot_run`).
    pub fn test_plant() -> Result<Self, String> {
        let mut p = Self::load_default()?;
        for (param, v) in [
            (&mut p.linear.kS, 0.9),
            (&mut p.linear.kV, 8.2),
            (&mut p.linear.kA, 0.8),
            (&mut p.angular.kS, 1.2),
            (&mut p.angular.kV, 1.8),
            (&mut p.angular.kA, 0.3),
            (&mut p.motor.tau_s, 0.06),
            (&mut p.motor.max_vel_mps, 1.45),
            (&mut p.motor.max_accel_mps2, 3.0),
            (&mut p.drivetrain.track_width_in, 12.37),
            (&mut p.coast.linear_decel_mps2, 0.0), // 0 = coast like 0 V, as the Dec 1 sim did
            (&mut p.coast.angular_decel_radps2, 0.0),
            (&mut p.direction.linear_fwd_extra_v, 0.0),
            (&mut p.direction.floor_slope_deg, 0.0),
            (&mut p.friction.left_easier_v, 0.0),
            (&mut p.friction.scrub_fade_m, 0.0),
        ] {
            param.value = v;
        }
        Ok(p)
    }

    pub fn placeholders(&self) -> Vec<&'static str> {
        self.all().into_iter().filter(|(_, p)| p.is_placeholder()).map(|(n, _)| n).collect()
    }
}
