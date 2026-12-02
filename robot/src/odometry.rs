//! Brings up the odometry sensors and starts `v2_core`'s background odometry task.

use std::rc::Rc;

use vexide::peripherals::DynamicPeripherals;
use vexide::prelude::{Direction, InertialSensor, RotationSensor};
use vexide::task;

use v2_core::config::PodConfig;
use v2_core::hal::Encoder;
use v2_core::localization::{Localizer, TrackingWheel};

use crate::config;
use crate::hal::{Imu, Rotation, Vex, VexClock};

/// Calibrates the IMU (~2-3 s, robot must be still), sets the pose to the origin, and
/// starts the background odometry task. Call once at boot. `drive` is the drive-motor
/// encoder, used only as the fallback when there's no vertical tracking wheel.
pub async fn start(p: &mut DynamicPeripherals, drive: Rc<dyn Encoder>) -> Localizer<Vex> {
    let port = p.take_smart_port(config::IMU_PORT).expect("smart port is already in use");
    let mut imu = InertialSensor::new(port);
    if let Err(err) = imu.calibrate().await {
        println!("IMU failed to calibrate: {err:?}");
    }
    // 5 ms updates, fresher than the 10 ms loop, for a smoother turn derivative.
    let _ = imu.set_data_interval(InertialSensor::MIN_DATA_INTERVAL);

    let vertical = tracking_wheel(p, config::VERTICAL_POD_PORT, config::VERTICAL_POD);
    let horizontal = tracking_wheel(p, config::HORIZONTAL_POD_PORT, config::HORIZONTAL_POD);

    let loc = Localizer::new(Imu(imu), vertical, horizontal, drive);
    task::spawn(loc.task(VexClock)).detach();
    loc
}

/// One tracking wheel, if the config has one. The const check in `config.rs` guarantees the
/// port and the geometry are either both set or both `None`.
fn tracking_wheel(
    p: &mut DynamicPeripherals,
    port: Option<(u8, Direction)>,
    geometry: Option<PodConfig>,
) -> Option<TrackingWheel<Rotation>> {
    let ((port, direction), geometry) = port.zip(geometry)?;
    let port = p.take_smart_port(port).expect("smart port is already in use");
    let mut sensor = RotationSensor::new(port, direction);
    // 5 ms updates, so every 10 ms tick sees a fresh reading.
    let _ = sensor.set_data_interval(RotationSensor::MIN_DATA_INTERVAL);
    Some(TrackingWheel::new(Rotation(sensor), geometry))
}
