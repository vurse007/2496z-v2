# sim — 2496Z drivetrain simulator (host only)

Runs the robot's own `v2-core` code against a differential-drive model. It can only run routines
from core's auton registry (`v2_core::auton::Routine`, the list the robot's `autonomous()`
dispatches), and by default runs `AUTON` (core/src/autons.rs). Odometry only sees simulated tracking
wheels and IMU. All physics numbers are in `sim_params.json` and are **PLACEHOLDERS** until the
CALIB auton (`robot/src/calib.rs`) has been run and fitted.

```bash
cargo run -p sim                       # window: runs AUTON at 1x, seed 42, noise off
cargo run -p sim -- --headless         # same run, no window, trace table on stdout
cargo run -p sim --bin viz             # window on AUTON at its start pose; press Run Auto
cargo test --workspace
cargo run -p sim --example diagnose    # Ramsete/corrector layer-by-layer diagnosis (SIM_AUDIT.md §16); `-- N` for one layer
cargo run -p sim --example calib_print # CALIB_PRINT on the sim physics, printing the robot's terminal lines: compare with sim/calib_runs/*.txt
cargo run -p sim --example refit -- calib.txt # refit a saved CALIB_PRINT terminal capture (its RAW dump) with the current fitter
```

Every flag is an optional override; the defaults are the no-argument run:
`--auton <name>`, `--seed <n>`, `--noise`, `--trace <file.csv>`, `--headless`,
`--params <file>`, `--speed 4`, `--replay <file.csv>`, `--list` (`--help` for the rest).

Visualizer (buttons bottom-right, keys in brackets):
- **Run Auto [Enter]** — reset to the selected routine's start pose, clear the trace, run it from
  the beginning. Pressing it mid-run throws the run away and restarts.
- **routine picker [Tab]** — cycles the registry routines the sim can run (CALIB is robot-only).
- **Pause/Play [Space]**, **1x [1]**, **4x [4]**, **Load CSV [L]** (replay a trace).
- R reset to the start pose without running, E debug overlay, Left/Right seek a replay,
  mouse wheel zoom.

The background is a fixed VEX field: 6 x 6 tiles of 24 in (144 x 144 in, walls at +/-72 in),
centred on the origin and letterboxed to fit the window without stretching; resizing the window
only rescales it. The tan square is the true pose, the outline is the odometry pose.
