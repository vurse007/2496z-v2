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
            if !p.value.is_finite() || (p.value < 0.0 && !name.ends_with("_offset_in")) {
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

    pub fn placeholders(&self) -> Vec<&'static str> {
        self.all().into_iter().filter(|(_, p)| p.is_placeholder()).map(|(n, _)| n).collect()
    }
}
