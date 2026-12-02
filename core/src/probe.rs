//! Data the control loops hand to `Console::probe` once per tick so the simulator can write it
//! to its trace. The robot's `Console` ignores it, so none of this costs anything there.

/// One Ramsete follow tick. Reference pose in metres/radians (the trajectory's units).
#[derive(Clone, Copy, Debug, Default)]
pub struct FollowTick {
    pub ref_x_m: f64,
    pub ref_y_m: f64,
    pub ref_theta: f64,
    /// Commanded robot speed (m/s) and turn rate (rad/s, clockwise +), after Ramsete.
    pub v_cmd: f64,
    pub omega_cmd: f64,
    /// Wheel speed targets (m/s).
    pub left_target: f64,
    pub right_target: f64,
    /// Volts sent to each side.
    pub left_volts: f64,
    pub right_volts: f64,
    /// Distance from the pose estimate to the reference point (in) and heading error (deg).
    pub track_err_in: f64,
    pub track_err_deg: f64,
}

#[derive(Clone, Copy, Debug)]
pub enum Probe {
    /// A Ramsete follow tick.
    Follow(FollowTick),
    /// A corrector tick, with its current phase name.
    Correct { phase: &'static str, left_volts: f64, right_volts: f64 },
}
