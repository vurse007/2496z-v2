# 2496Z v2

VEX V5 robot code in Rust ([vexide](https://vexide.dev)). Everything goes through one script:

```
./v5                 # list of commands
```

## Day to day

| I want to...                         | Run                              |
|--------------------------------------|----------------------------------|
| upload to the robot                  | `./v5 upload`                    |
| see when I last uploaded             | `./v5 last`                      |
| watch robot output (timestamped)     | `./v5 terminal`                  |
| see / pick the auton                 | `./v5 autons` / `./v5 auton NAME`|
| try an auton without the robot       | `./v5 viz` (or `./v5 sim`)       |
| run all tests                        | `./v5 test`                      |

Every command prints a timestamp when it starts and ends. `./v5 upload` records each upload in
`.v5-log/` and **skips the upload if the robot code is identical to the last one** (use
`--force` to override).

For timestamps on *every* command you type, add `PROMPT='%* '$PROMPT` (zsh) to `~/.zshrc`.

## Autons: one file

**`core/src/autons.rs`** is the only file you touch.

- **Pick which runs:** change `pub const AUTON` (or `./v5 auton NAME`).
- **Add one:** write `pub async fn my_auton<H: Hal>(bot: &mut Bot<H>) { ... }`, then add
  `MY_AUTON @ Pose::new(x, y, heading) => my_auton;` to the `autons { }` list.

It then appears in `./v5 autons`, the simulator (`--auton MY_AUTON`, Tab in the visualizer) and
on the robot. The sim runs exactly the same list as the robot.

## Where things are

```
core/    pure control logic (odometry, Ramsete, PID, tuning numbers); runs on robot AND sim
  src/autons.rs   <- your autons + which one runs
  src/config.rs   tuning numbers (gains, limits, geometry)
robot/   vexide program for the brain
  src/config.rs   ports, motor directions, gearsets
  src/robot.rs    driver control + competition modes
sim/     host-only simulator and visualizer (never built for the brain)
SIM_AUDIT.md      notes on the sim and measured drivetrain numbers
```

## Setup

Install `rustup`, then: `rustup default nightly && rustup component add rust-src && cargo install cargo-v5`.
(Nix users: `flake.nix` + `.envrc`.) Upload settings (slot, icon) are in `robot/Cargo.toml`.
`CALIB_*` routines (drivetrain calibration) are described in `robot/src/calib.rs`.
