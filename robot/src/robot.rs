//! The robot: owns every subsystem, runs driver control, and dispatches auton.

use vexide::peripherals::DynamicPeripherals;
use vexide::prelude::*;

use v2_core::auton::{Auton, Bot};
use v2_core::drive::Drivetrain;
// use v2_core::ticker::Ticker; // driver control (commented out while calibrating)

use crate::config;
// use crate::config::LOOP_PERIOD; // driver control (commented out while calibrating)
use crate::hal::{ControllerConsole, Vex, VexClock};
use crate::lift::Lift;
use crate::motor_group::MotorGroup;
use crate::odometry;
use crate::telemetry;

#[expect(dead_code, reason = "flipper/park/controller are only read by driver control, commented out while calibrating")]
pub struct Robot {
    /// Drivetrain, odometry handle, Ramsete follower and controller screen (all `v2_core`).
    pub bot: Bot<Vex>,
    pub lift: Lift,
    pub claw: MotorGroup<1>,
    pub toggles: MotorGroup<2>,
    pub flipper: AdiDigitalOut,
    pub park: AdiDigitalOut,
    pub controller: Controller,
}

impl Robot {
    /// Builds the drivetrain, then calibrates the IMU (~2-3 s, robot must be still) and starts
    /// background odometry and the controller pose readout, then builds everything else.
    /// Panics at startup if two devices share a port.
    pub async fn new(p: &mut DynamicPeripherals) -> Self {
        let drive = Drivetrain::<Vex>::new(
            MotorGroup::new(p, config::DRIVE_LEFT, config::DRIVE_GEARSET, config::DRIVE_BRAKE),
            MotorGroup::new(p, config::DRIVE_RIGHT, config::DRIVE_GEARSET, config::DRIVE_BRAKE),
            VexClock,
        );
        let loc = odometry::start(p, drive.encoders()).await;
        let controller = p.take_primary_controller().expect("primary controller already taken");
        telemetry::start(loc.clone(), controller.id()); // pose on controller lines 2-3
        Self {
            bot: Bot::new(drive, loc, ControllerConsole(controller.id())),
            lift: Lift::new(p),
            claw: MotorGroup::new(p, config::CLAW, config::CLAW_GEARSET, config::CLAW_BRAKE),
            toggles: MotorGroup::new(
                p,
                config::TOGGLE_MOTORS,
                config::TOGGLE_GEARSET,
                config::TOGGLE_BRAKE,
            ),
            flipper: AdiDigitalOut::new(adi_port(p, config::FLIPPER_ADI_PORT)),
            park: AdiDigitalOut::new(adi_port(p, config::PARK_ADI_PORT)),
            controller,
        }
    }

    /// Re-send every motor command on the next write. Called on entering each competition mode.
    fn resync_outputs(&mut self) {
        self.bot.drive.resync();
        self.lift.motors.resync();
        self.claw.resync();
        self.toggles.resync();
    }
}

impl Compete for Robot {
    async fn autonomous(&mut self) {
        println!("Autonomous!");
        telemetry::resume();
        self.resync_outputs();
        match config::AUTON.calib() {
            // CALIB needs longer than the auton period, so it runs at the start of driver control.
            Some(_) => println!("{} runs at the start of driver control, not in auton", config::AUTON.name()),
            None => {
                self.bot.run_routine(config::AUTON).await; // v2_core::auton registry
            }
        }
    }

    async fn driver(&mut self) {
        println!("Driver!");
        self.resync_outputs();

        // Calibration runs here: driver control has no time limit (the auton period is too
        // short for CALIB_PRINT). Running the program from the brain with no competition switch
        // goes straight to driver control.
        if let Some(run) = config::AUTON.calib() {
            self.run_calib(run).await;
        }
        self.bot.drive.stop();

        // Driver control is commented out while calibrating. To restore it, uncomment the block
        // below and the `Ticker` / `LOOP_PERIOD` imports.
        // let mut ticker = Ticker::new(&VexClock, LOOP_PERIOD);
        //
        // loop {
        //     // Controller disconnected -> all zeros/released -> robot stops.
        //     let s = self.controller.state().unwrap_or_default();
        //
        //     // Split arcade: left stick Y = forward, right stick X = turn.
        //     self.bot.drive.split_arcade(s.left_stick.y_raw(), s.right_stick.x_raw());
        //
        //     // Lift. In v1 the R1 (claw) block ran last and overwrote the lift, so the effective
        //     // priority is R1 > L1 > L2. One write per loop instead of two.
        //     if s.button_l1.is_pressed() {
        //         self.lift.motors.set_voltage(config::LIFT_UP_V);
        //     } else if s.button_l2.is_pressed() {
        //         self.lift.motors.set_voltage(config::LIFT_DOWN_V);
        //     } else {
        //         self.lift.motors.brake();
        //     }
        //
        //     // Claw: R1 opens, R2 closes, otherwise 0 V.
        //     if s.button_r1.is_pressed() {
        //         self.claw.set_voltage(config::CLAW_OPEN_V);
        //     } else if s.button_r2.is_pressed() {
        //         self.claw.set_voltage(config::CLAW_CLOSE_V);
        //     } else {
        //         self.claw.set_voltage(0.0);
        //     }
        //
        //     // Toggles: hold Y.
        //     let toggles_v = if s.button_y.is_pressed() { config::TOGGLES_V } else { 0.0 };
        //     self.toggles.set_voltage(toggles_v);
        //
        //     // Pistons: D-pad left / right toggle on press.
        //     if s.button_left.is_now_pressed() {
        //         let _ = self.flipper.toggle();
        //     }
        //     if s.button_right.is_now_pressed() {
        //         let _ = self.park.toggle();
        //     }
        //
        //     ticker.tick().await;
        // }
    }
}

/// Step lists (`v2_core::auton::run_steps`) can run on the whole robot, so their `Do` actions
/// can reach the mechanisms.
impl Auton for Robot {
    type H = Vex;
    fn bot(&mut self) -> &mut Bot<Vex> {
        &mut self.bot
    }
}

fn adi_port(p: &mut DynamicPeripherals, port: u8) -> vexide::adi::AdiPort {
    p.take_adi_port(port).expect("adi port is already in use")
}
