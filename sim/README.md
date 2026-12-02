# sim — 2496Z drivetrain simulator (host only)

Runs the robot's own `v2-core` code (autons, Ramsete, corrector, odometry) against a
differential-drive model. Odometry only sees simulated tracking wheels and IMU.
All physics numbers are in `sim_params.json` and are **PLACEHOLDERS** until the CALIB auton
(`robot/src/calib.rs`) has been run and fitted.

```bash
cargo run -p sim -- --list
cargo run -p sim -- --auton straight_48 --seed 42 --trace out.csv
cargo run -p sim -- --auton test_move --noise --seed 7
cargo run -p sim --bin viz
cargo run -p sim --bin viz -- --auton phase_2
cargo run -p sim --bin viz -- --replay out.csv
cargo test --workspace
```

Visualizer keys: WASD drive, R reset to origin, E debug overlay, Space play/pause, 1 / 4 speed,
L load a trace CSV, Left/Right seek a replay, mouse wheel zoom. The tan square is the true pose,
the outline is the odometry pose.
