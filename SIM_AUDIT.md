# SIM_AUDIT — hardware & control facts read off the code

Phase 0 of the simulator build. Everything below was read directly from the source at commit
`fb09fe1` ("controls update") on `main`. File:line references are to that commit (pre-workspace
layout, `src/...`). Nothing here was measured on the robot; values the code itself calls
placeholders are flagged **PLACEHOLDER**.

Baseline before any change: `cargo v5 build` green with **1 warning** (`LIFT_DOWN_WITH_CLAW_V`
never used, `src/config.rs:224`); `cargo v5 build --release` → `v2-2496z.bin` = **172 808 bytes**;
host `cargo test` builds and runs 0 tests.

## 1. Platform

| item | value | where |
|---|---|---|
| runtime | vexide 0.8.0 (`full`, `default-sdk`), vex-sdk 0.28 for raw controller text | `Cargo.toml` |
| toolchain | `nightly-2025-11-26`, `build-std = [std, panic_abort]` | `rust-toolchain.toml`, `.cargo/config.toml` |
| target | `armv7a-vex-v5`, built with `cargo v5 build` | `.github/workflows/rust.yml` |
| release profile | `opt-level=3`, `lto=fat`, `codegen-units=1` | `Cargo.toml` |
| upload | slot 1, differential, compressed | `Cargo.toml [package.metadata.v5]` |
| scheduler | vexide single-threaded cooperative async; tasks only switch at `.await` | `drive.rs:13-20` |

## 2. Timing

| constant | value | where |
|---|---|---|
| `LOOP_PERIOD` | **10 ms** (driver, every auton motion, odometry task, lift PID) | `config.rs:25` |
| `LOOP_DT`, `INV_LOOP_DT` | 0.01 s, 100 /s | `config.rs:27-28` |
| `TELEMETRY_PERIOD` | 50 ms (controller pose readout, alternates lines 2/3) | `config.rs:56` |
| `Ticker` | fixed grid `t0+period, t0+2·period…`; first tick at `now+period`; if overrun by a whole period, re-anchors to `now+period` (no burst catch-up) | `ticker.rs` |
| IMU data interval | `InertialSensor::MIN_DATA_INTERVAL` (5 ms) | `localization/mod.rs:176` |
| rotation-sensor data interval | `RotationSensor::MIN_DATA_INTERVAL` (5 ms) | `localization/mod.rs:99`, `lift.rs:31` |
| trajectory buffer | `TRAJECTORY_MAX_SAMPLES` = 1000 samples (10 s), boxed once at boot | `config.rs:133`, `trajectory.rs:58-65` |

PID gains are **per loop** (not per second) and assume the 10 ms period (`config.rs:229-233`).

## 3. Drivetrain hardware

| item | value | where |
|---|---|---|
| left motors (port, dir) | (4, Reverse), (10, Reverse), (21, Reverse) | `config.rs:39` |
| right motors (port, dir) | (3, Forward), (14, Forward), (20, Forward) | `config.rs:40` |
| cartridge | `Gearset::Blue` (600 rpm) | `config.rs:41` |
| brake mode used by `stop()` | `BrakeMode::Coast` | `config.rs:43` |
| wheel diameter | 2.75 in **PLACEHOLDER** (rampage-v3's value) | `config.rs:103` |
| gear ratio | 0.75 wheel rev / motor rev **PLACEHOLDER** | `config.rs:105` |
| effective track width | 12.37 in (tape 11.25 in; from `measure_track_width`) **PLACEHOLDER** per the comment at `config.rs:102` | `config.rs:108` |
| derived: in / motor deg | π·2.75/360·0.75 | `config.rs:116` |
| derived: free speed | 600 rpm × π·2.75·0.0254·0.75/60 ≈ 1.646 m/s (comment says ~1.76; the formula gives 1.646 with these numbers) | `config.rs:130` |

Motor groups (`motor_group.rs`) are fixed-size arrays with **write-on-change** (compare in whole
mV, `resync()` forces the next write). Group velocity = mean rpm of readable motors; group
position = mean degrees of readable motors. Drive encoder = mean of left and right group.

Split-arcade driver mapping: `left = curve(fwd) + curve(turn)`, `right = curve(fwd) - curve(turn)`,
scaled so max(|l|,|r|) ≤ 1 then × 12 V. Curve = v1 exponential, `DRIVE_CURVE_T = 2.8`, precomputed
128-entry table (`drive.rs:132-159`).

## 4. Sensors

| item | value | where |
|---|---|---|
| IMU | smart port **2**, calibrated at boot (2-3 s still) | `config.rs:50`, `localization/mod.rs:165-176` |
| IMU heading used | `imu.heading()` compass **0..360°, clockwise positive** | `localization/mod.rs:119-122` |
| vertical (forward) tracking pod | port **9**, `Forward`, 2.0 in wheel, offset 0.0 in **PLACEHOLDER** | `config.rs:85-90` |
| horizontal (sideways) tracking pod | port **7**, `Forward`, 2.0 in wheel, offset 0.0 in **PLACEHOLDER** | `config.rs:93-98` |
| pod sign convention | vertical: forward travel reads +; horizontal: rightward travel reads + | `config.rs:67` |
| pod offset convention | vertical: + = **left** of tracking centre; horizontal: + = **forward** of centre | `config.rs:70-73` |
| pod reading | `RotationSensor::position()` (continuous, does not wrap) × π·d/360 | `localization/mod.rs:57-61, 103-105` |
| fallback when `VERTICAL_POD = None` | drive-motor mean × `DRIVE_IN_PER_MOTOR_DEG` | `localization/mod.rs:135-138` |

Both pods are `Some`, so odometry runs in the rampage-v3 "DUAL" mode (vertical pod forward,
horizontal pod sideways). The drive motors are **not** used by odometry in this configuration.

## 5. Pose convention

`Pose { x, y, theta }`: x, y in **inches**; theta in **radians, 0 = +Y ("north"), clockwise
positive**, wrapped to [-π, π). Same frame as rampage-v3 (`localization/mod.rs:64-71`,
`odom.rs:6-8`). So +X = East, +Y = North, heading 90° = facing +X.

The Ramsete layer works in **SI** (metres, m/s) internally: field poses convert with
`IN_TO_M = 0.0254`; `HALF_TRACK_M = 12.37·0.0254/2` (`config.rs:120-125`).

## 6. Odometry (`localization/odom.rs`, `localization/mod.rs`)

- Background task spawned once at boot, one `update()` per 10 ms `Ticker` tick, forever, in every
  competition mode.
- Heading is **absolute** from the IMU: `theta = wrap(imu_heading − heading_offset)`.
  `reset(pose)` stores the offset instead of re-zeroing the IMU and latches current encoder
  readings as the baseline (no encoder resets).
- Encoder deltas per tick (a failed read contributes 0 and the next good read picks up the
  whole distance).
- Arc correction: `local = chord(dθ)·(d − offset·dθ)` with `chord(dθ) = 2 sin(dθ/2)/dθ`
  (Taylor series below 0.25 rad).
- Field update at the mid-step heading:
  `x += lx·cos h + ly·sin h`, `y += ly·cos h − lx·sin h`, `h = θ + dθ/2`.
- `Localizer` = `Rc<RefCell<Tracker>>` handle; `heading_deg()` (raw IMU), `pose()`, `raw()`
  (CALIB logging), `reset()`.

## 7. Ramsete motion stack (`ramsete/`)

**Move** (`ramsete/mod.rs:36-110`): target (x, y in, heading deg), modifiers `reverse`,
`speed(frac)` (scales `PATH_V_MAX`, clamped 0.05..1), `precise()` (run corrector), `stop()`,
`open_loop()` (feedforward only).

**Trajectory** (`trajectory.rs`): cubic Bézier from current pose to target, handle length
`PATH_TANGENT_SCALE (0.4) × chord`; 64-segment arc-length table; v capped so the outer wheel
stays ≤ v_max (`v_max / (1 + κ_max·half_track)`); samples every 10 ms with pose, v, ω
(clockwise +), Ramsete gain `k = 2ζ√(ω² + b v²)` and wheel accelerations for kA.

**Profile** (`profile.rs`): trapezoid (any start/end speed) smoothed by a moving average of
`PATH_JERK_TIME_S` = 0.1 s → S-curve. `PATH_V_MAX = 0.8 × free speed`, `PATH_A_MAX = 2.5 m/s²`.

**Controller** (`controller.rs`): WPILib Ramsete with `b = 2.0`, `ζ = 0.7`, written in the
CW/+Y frame. Wheel loop per side:
`V = kS·sgn(v) + kV·v + kA·a + kP·(v − v_measured)` with `WHEEL_KS = 0.5`,
`WHEEL_KV = 12 / free speed`, `WHEEL_KA = 1.0`, `WHEEL_KP = 2.0`; kS skipped below 0.005 m/s;
if either side exceeds 12 V both scale down by the same factor. Wheel targets:
`left = v + ω·half_track`, `right = v − ω·half_track` (clockwise ω speeds up the left).
Measured wheel speed = group rpm × `WHEEL_MPS_PER_MOTOR_RPM` (the motor's own filtered
velocity). All four wheel gains are guesses in the code, not measurements.

**Follow loop** (`ramsete/mod.rs:197-227`): one sample per 10 ms tick: read pose → Ramsete →
wheel volts → `move_raw` → tick. Live tracking error on controller line 1.

**Corrector** (`corrector.rs`, only for `.precise()`): boomerang move-to-pose with carrot
`CORRECT_LEAD = 0.5`; reuses `DRIVE_PID` (fed in motor-degree units) and `TURN_PID`; phases
Approach / Pivot (aim error > 45° until < 20°) / FinalHeading (within 1 in; leaves past 1.5 in).
Direction (nose/tail first) fixed at start. Caps: drive 0.4×12 V, turn 0.5×12 V; minimum volts
turn 2.5 V, drive 1.5 V. Done inside 1 in and 1.5° for `TURN_PID.settle_ms + 1` ms; stall after
300 ms without progress (0.05 in / 0.1°); hard timeout 15 s.

## 8. v1 PID motions (`motion.rs`, `pid.rs`)

`turn_to` (point / swing, IMU heading, `TURN_PID`) and `straight` (motor-encoder degrees,
`DRIVE_PID`, heading hold with `HEADING_PID`). Module is `#[expect(dead_code)]` — no current
auton calls them. PID: per-loop gains, deadband, trapezoidal integral with threshold & clamp,
general/refined gain sets, slew per loop, `12 × scale` cap; `Settle` holds for `settle_ms + 1`.

| PID | general (kp,ki,kd) | refined | refined_range | settle | slew | settle_ms |
|---|---|---|---|---|---|---|
| HEADING | 0.3,0,0 | 0,0,0 | 0 | 0 | 12 | 0 |
| TURN | 0.6,0,3.73 | 0.6,0,3.73 | 3 | 1 | 3 | 150 |
| DRIVE | 0.3,0,3.21 | 0.05,0,0.205 | 25 | 5 | 2 | 200 |
| LIFT | 0.2,0,0 | 0.2,0,0 | 0 | 2 | 12 | 200 |

## 9. Autons (`auton/`)

- `config::AUTON = Routine::TEST_MOVE` (`config.rs:35`). `TEST_MOVE` = reset to origin, then
  `go(Move::to(24, 48, 90).precise())`, then show the report (`robot.rs:57-66`).
- Step lists (`auton/mod.rs`): `Step::Move | Do(fn(&mut Robot)) | Wait`. Pose reset once at the
  start. **Chaining/blending:** a move ends at `min(v_max, next.v_max)` instead of 0 when the next
  step (skipping instant `Do`s) is a move, the current move is not `.stop()`/`.precise()`, and both
  go the same direction; the next profile then starts from the *measured* forward wheel speed
  (mean of both sides, sign-corrected for reverse, ≥ 0).
- Phase tests (`auton/tests.rs`): `PHASE_1` (36 in, half speed, open loop), `PHASE_2` (curve to
  (24,36,90°), wait 0.5 s, reverse home), `PHASE_3` (same, precise), `PHASE_4` (chain
  (0,24)→(24,48,90°) with a `Do` → (40,48).stop → (48,48).precise). Plus `measure_track_width`
  and `show_report`.
- CALIB routines (`auton/calib.rs`): open-loop voltage tests writing CSVs to the SD card. **Not
  run in this build.** Its header lists exactly what the fitter needs.
- **There is no straight 48 in auton** in the code. (Phase 2 briefly added a sim-only
  `straight_48`; it was removed again — the sim runs only registry routines, see §15.)

## 10. Out of scope for the sim (still built for the robot)

Lift (ports 13, 1, Green, rotation sensor 8 Reverse), claw (11, Blue), toggles (6 Fwd, 16 Rev,
Green), pistons (ADI A flipper, H park), driver bindings for them, controller telemetry task.

Observation (not changed): `LIFT_DOWN_WITH_CLAW_V` (`config.rs:224`) is documented as "lift
voltage while R1 is held" but `Robot::driver` never uses it — that is the pre-existing build
warning. Phase 1 silences the warning with an `#[expect(dead_code)]`; the driver behaviour is
left exactly as it was.

## 11. What the simulator needs that the code does not contain

| quantity | status |
|---|---|
| drive kS/kV/kA (linear and angular), motor lag τ | not in code; CALIB + fitter |
| max velocity / traction-limited acceleration | not in code; CALIB + fitter |
| wheel diameter, gear ratio, track width | in code, **PLACEHOLDER** |
| pod wheel diameters and offsets | in code, **PLACEHOLDER** |
| robot footprint (visual only) | not in code |
| coast-down behaviour in `BrakeMode::Coast` | not in code; CALIB stop phase records it |
| IMU gyro-rate sign vs heading | unknown (`calib.rs:52-53` says so) |
| battery sag | not modelled |

## 12. Phase 1/2 plan (as implemented on this branch)

- Cargo workspace: `core/` (package `v2-core`, `#![no_std]` + `alloc`, no vexide), `robot/`
  (package `v2-2496z`, the vexide binary), `sim/` (package `sim`, host-only).
  `default-members = ["robot"]` so `cargo v5 build` builds only the robot.
- Traits in core: `Motor`, `Encoder`, `Gyro`, `Clock` (+ a small `Console` for controller text and
  log lines). Pure logic moved to core: angle, pid, ticker, odometry + localizer, drivetrain logic
  (split arcade, v1 motions), ramsete (profile, trajectory, controller, follower, corrector),
  step-list runner, phase tests, `TEST_MOVE`.
- The robot keeps ports, directions, gearsets, vexide types, lift/claw/toggles, telemetry, the
  controller text call and the CALIB SD-card runner.
- The sim runs the same core futures on a deterministic single-threaded executor whose clock is
  simulation time; physics steps at 1 ms between task wake-ups; odometry is fed only from simulated
  pod encoders and IMU.

## 13. What moved where (phase 1)

| before (`src/`) | after |
|---|---|
| `angle.rs`, `pid.rs`, `ticker.rs` | `core/src/` (Ticker now takes a `Clock`) |
| `localization/odom.rs` | `core/src/localization/odom.rs` (unchanged math) |
| `localization/mod.rs` | `core/src/localization/mod.rs` (`Tracker`, `Localizer<H>`, `task()`); IMU calibration + pod bring-up → `robot/src/odometry.rs`; `Encoder for RotationSensor` → `robot/src/hal.rs` (`Rotation`) |
| `drive.rs` | `core/src/drive.rs` (`Drivetrain<H>` over two `Motor` sides; split arcade + stick curve) |
| `motion.rs` | `core/src/motion.rs` |
| `ramsete/*` | `core/src/ramsete/*` (`println!` → `Console::log`, + a no-op `Console::probe` per tick) |
| `auton/mod.rs` (`go`, `run_steps`, `Step`) | `core/src/auton/mod.rs` (`Bot<H>`, `run_steps`, `Step<A>`, `test_move`) |
| `auton/tests.rs` | `core/src/auton/tests.rs` (step lists became `fn phase_N<A>()`; content unchanged) |
| `auton/mod.rs` `Routine` + `config::AUTON` | `core/src/auton/calib.rs` + `core/src/config.rs` (the auton registry; robot and sim both dispatch through `Bot::run_routine`) |
| `auton/calib.rs` | CALIB `Test` definitions → `core/src/auton/calib.rs`; the SD-card runner stays in `robot/src/calib.rs` |
| `config.rs` | split: pure numbers → `core/src/config.rs`; ports/directions/gearsets/brake/mechanisms/lift PID → `robot/src/config.rs` (re-exports core's, with compile-time consistency checks) |
| `display.rs` | `write_line` stays in `robot/src/display.rs`; `show_error`/`show_track_error`/`show_final_error` → `core/src/display.rs` |
| `robot.rs`, `lift.rs`, `telemetry.rs`, `motor_group.rs`, `main.rs` | `robot/src/` |
| — | `core/src/hal.rs` (traits), `time.rs`, `math.rs`, `probe.rs`; `robot/src/hal.rs` (vexide impls) |

Robot release binary: 172 808 → 176 732 bytes after the split (+3.9 KB, the clock/console
indirection). Adding the sim changed it by 0 bytes (`cargo tree -p v2-2496z` has no `sim`).

## 14. Sim findings (not acted on: no gains were tuned, no auton changed)

- **Curved moves end 3-4 in off under the placeholder physics.** The physics, as specified, has an
  angular `kS·sgn(ω)` term (placeholder 0.5 V). The controller's per-wheel feedforward only adds kS
  per wheel, so on a curve with both wheels driving forward its kS terms cancel in
  `(V_l − V_r)/2` and nothing pays the angular friction: the robot under-turns (e.g. `test_move`'s
  Ramsete phase ends at (22.45, 51.05, 85.2°) instead of (24, 48, 90°); the corrector then fixes it).
  Whether this is real is exactly what `CALIB_ANG_RAMP` measures.
- `BrakeMode::Coast` is modelled as 0 V into the same drive model; the real coast-down will differ
  (the CALIB stop phase records it).
- Not modelled: battery sag, IMU calibration time, wheel slip beyond the optional noise term,
  motor current limits, collisions/field walls.
- The real IMU's gyro-rate sign is unknown; the sim reports clockwise-positive.

## 15. Running the sim (registry routines only)

The sim and the visualizer run only routines from core's auton registry
(`v2_core::auton::Routine`, dispatched by `Bot::run_routine`, the same call the robot's
`autonomous()` makes), defaulting to `v2_core::config::AUTON`. CALIB routines are listed but
robot-only (SD card). There is no manual driving and no sim-only auton.

```bash
cargo run -p sim                       # window: runs config::AUTON at 1x, seed 42, noise off
cargo run -p sim -- --headless         # same run, no window, trace table on stdout
cargo run -p sim --bin viz             # window on config::AUTON at its start pose; press Run Auto
cargo test --workspace
```

Optional overrides (defaults = the no-argument run): `--auton <name>`, `--seed <n>`, `--noise`,
`--trace <file.csv>`, `--headless`, plus `--params`, `--speed 4`, `--replay <file.csv>`, `--list`.
