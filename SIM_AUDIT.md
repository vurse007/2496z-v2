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
`PATH_TANGENT_SCALE (0.4) × chord`; 64-segment arc-length table; v capped (whole move) so the
outer wheel stays ≤ v_max (`v_max / (1 + κ_max·half_track)`) **and** so the cruise feedforward
of the outer wheel fits in `PATH_VOLTS` = 10 V (`volts_cap`, from the controller's own FF
numbers); samples every 10 ms with pose, v, ω (clockwise +), path and angular acceleration, and
Ramsete gain `k = max(2ζ√(ω² + b v²), RAMSETE_K_MIN)`. `Trajectory::at(pos)` interpolates
between samples (fractional index, for pacing).

**Profile** (`profile.rs`): trapezoid (any start/end speed) smoothed by a moving average of
`PATH_JERK_TIME_S` = 0.1 s → S-curve. `PATH_V_MAX = 0.8 × free speed`, `PATH_A_MAX = 2.5 m/s²`.

**Controller** (`controller.rs`): WPILib Ramsete with `b = 2.0`, `ζ = 0.7`, `k ≥ 2.0 /s`,
written in the CW/+Y frame. Every number is in `Gains` (`Gains::CONFIG` = config.rs, which is
what the robot runs; tests and the diagnosis vary single fields). Drive volts (`drive_volts`),
linear + angular feedforward plus P per wheel:
`V_lin = kS·sgn(v) + kV·v + kA·a`, `V_ang = kS_ang·ramp(ω) + kV_ang·ω + kA_ang·α`,
`left = V_lin + V_ang + kP·(v_left − measured)`, `right = V_lin − V_ang + kP·(…)`.
Linear `WHEEL_KS 0.5, WHEEL_KV 12/free speed, WHEEL_KA 1.0`; angular PLACEHOLDERS derived from
them (`TURN_KS = WHEEL_KS`, `TURN_KV = WHEEL_KV·half_track`, `TURN_KA = WHEEL_KA·half_track`);
`WHEEL_KP 2.0`; `ramp(ω)` reaches full kS at 0.1 rad/s; linear kS skipped below 0.005 m/s. The
feedforward is taken `DRIVE_LAG_S` (PLACEHOLDER 0) ahead on the reference to cancel motor lag.
If either side exceeds 12 V both scale down by the same factor. Measured wheel speed = group
rpm × `WHEEL_MPS_PER_MOTOR_RPM`. None of the FF numbers are measured yet.

**Follow loop** (`ramsete/mod.rs`, `follow`): each 10 ms tick: reference at fractional index
`pos` → pose → Ramsete → drive volts → `move_raw` → tick. `pos` normally advances 1 per tick;
while the reference is ahead of the robot along the path by more than `FOLLOW_LAG_START_IN`
(0.5 in) it slows, and stops at `FOLLOW_LAG_STOP_IN` (2 in). At the last sample it holds the
final pose while the robot is still more than 0.5 in short. Total holding is capped at
`FOLLOW_MAX_HOLD` × the trajectory's duration, so a blocked robot can't hang the auton.
Open-loop moves run on the plain clock. Live tracking error on controller line 1.

**Corrector** (`corrector.rs`, only for `.precise()`): boomerang move-to-pose with carrot
`CORRECT_LEAD = 0.5`; reuses `DRIVE_PID` (fed in motor-degree units) and `TURN_PID`; phases
Approach / Pivot (aim error > 45° until < 20°) / FinalHeading (within 1 in; leaves past 1.5 in).
Direction (nose/tail first) fixed at start. Caps: drive 0.4×12 V, turn 0.5×12 V; minimum volts
turn 2.5 V, drive 1.5 V. Done inside 1 in and 1.5° for `TURN_PID.settle_ms + 1` ms. Stalled if
the robot doesn't move (0.05 in / 0.1°) for 300 ms, or the phase's error makes no new low for
1 s (`CORRECT_NO_PROGRESS_TIME`); a stall inside the advertised 1 in / 3° counts as settled.
Hard timeout 15 s.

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

## 14. Sim findings (no gains were tuned, no auton changed)

- **Curved moves under-turn**: see §16 (diagnosed and fixed in the controller's structure; the
  remaining error is the unmeasured feedforward numbers).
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
cargo run -p sim --example diagnose    # Ramsete/corrector diagnosis, layer by layer (§16)
```

Optional overrides (defaults = the no-argument run): `--auton <name>`, `--seed <n>`, `--noise`,
`--trace <file.csv>`, `--headless`, plus `--params`, `--speed 4`, `--replay <file.csv>`, `--list`.

## 16. Ramsete + corrector diagnosis (Dec 2, 2026)

Symptom on the robot: `Move::to(24, 48, 90)` ends about 6 in off; `.precise()` doesn't pull it
in; b/zeta make no difference. Reproduced in the sim with the APPROXIMATE `sim_params.json` of
Dec 1: **13.58 in, 26.5°** off (odometry exact, so this is all control). Every layer was checked
in order with `cargo run -p sim --example diagnose [-- N]`, which runs the real core code
(`Follower::run_move`, `corrector::run`) via `Sim::with_bot` and changes one thing at a time.
Errors are measured against truth, not odometry.

| # | layer | finding |
|---|-------|---------|
| 1 | geometry / units / frame | OK. Config and the code that reads it agree: metres/SI inside Ramsete, inches for poses, 0 = +Y clockwise everywhere, clockwise ω speeds up the left wheel, rpm→m/s factor 0.002743. Odometry error 0.00 in without noise. The sim uses the same placeholder geometry, so a wrong wheel size on the robot would not show up here. |
| 2 | feedforward | **Structural bug.** The FF was per wheel only (kS, kV, kA), so its implied angular model was kS_ang = 0 whenever both wheels drive forward (the two kS terms cancel), kV_ang = 1.145, kA_ang = 0.157, against 1.2 / 1.8 / 0.30 in the plant. FF alone (Ramsete off, kP = 0): straight 7.84 in short, curve 21.8 in off. In the curve trace the robot drives dead straight for 0.9 s while the reference is already 12° into the turn. |
| 3 | wheel P | Restoring kP: straight 6.33 in, curve 20.8 in with Ramsete off; Ramsete on is better (1.45 in, 13.6 in), so Ramsete isn't making anything worse. |
| 4 | profile limits | **Bug.** `PATH_V_MAX` (1.317 m/s) is 0.8 × the *no-load* free speed, but the loaded drive tops out at (12 − kS)/kV = 1.354 m/s, so a straight runs at 12 V with no headroom for feedback (saturated 21-25% of the time). On its own it isn't the cause: speed(0.6), 0% saturation, still ends 13.7 in off. |
| 5 | motor model | Removing τ, the speed cap or the accel cap one at a time changes the curve by ≤ 0.2 in. Making the plant's angular terms equal linear × half track (no scrub) halves it (6.7 in). τ = 60 ms does matter once everything else is fixed: about v·τ of overshoot on every stop. |
| 6 | b / zeta | Read correctly: `RAMSETE_B` in the controller and both b and ζ in `k`, nothing shadowing them. Before the fixes the curve's final error ran 9.2 to 18.5 in across b 0.5/2/5 × ζ 0.3/0.7/0.9; no setting fixed it and more gain meant more saturation. After the fixes (FF = plant): 0.05 to 0.16 in for all of them. |
| 7 | final vs tracking error | The trajectory ends exactly on the target (0.000 in). The final error **is** the tracking error at the last sample: the reference runs on the clock and stops while the robot is 13.6 in behind, and Ramsete's k ∝ reference speed is ~0 by then, so b/zeta have no authority at the end. That is why b/zeta "don't change the error" on the robot. |
| 8 | scrub / slip | Sim track 11.25 vs 12.37 in: 0.06 in difference. Noise on (3 seeds): odometry error 0.04-0.08 in, final error unchanged. Not the cause here; the scrub that matters is the angular feedforward (layer 2). |
| 9 | corrector alone | **Bug.** The stall check ("error not 0.1° / 0.05 in better than its best for 300 ms") fires on momentum: at a phase change the robot is often still turning the wrong way, or it overshoots through the target, and the error grows for > 300 ms while the correction is working fine. From a ring of 60 starts 6 in from the target, **36 ended outside tolerance and 56 reported Stalled**, some 114-151° off in heading. Min volts (2.5 V turn, 1.5 V drive) are above the plant's kS; also checked at kS 1.6 / 2.6 V with no stall-out. The exit test uses the full hypot distance plus heading; 15 s timeout never reached. |

### Fixes, in priority order (each with a test)

1. **Angular feedforward channel** (`controller::drive_volts`, `TURN_KS/KV/KA`): FF is now
   `V_lin ± V_ang`, the split CALIB measures and the sim models. The angular kS is ramped in over
   0.1 rad/s so straight-line corrections don't flick. Defaults are derived from the linear numbers
   (PLACEHOLDER) until CALIB_ANG_* measures them. Test: `angular_feedforward_applies_on_forward_curves`.
2. **Reference pacing + end hold** (`Follower::follow`, `FOLLOW_LAG_*`, `FOLLOW_MAX_HOLD`): the
   reference slows/waits while the robot is behind along the path and holds the final pose until
   it's within 0.5 in, with a bounded budget. Test: `reference_waits_for_a_robot_slower_than_its_model`
   (30% weaker drive: 2.62 in short without it, 0.49 in with it).
3. **Ramsete gain floor** (`RAMSETE_K_MIN` = 2 /s ≈ k at a 1 m/s cruise): keeps along-track and
   heading feedback alive as the reference stops. Covered by the pacing test above.
4. **Corrector stall detection** (`CORRECT_NO_PROGRESS_TIME` 1 s + a separate "not moving for 300 ms"
   check; a stall inside 1 in / 3° counts as settled). Ring of 60 starts: 36 failures → 0, 56
   false Stalled → 0. Test: `corrector_converges_from_every_side_without_false_stalls`.
5. **Voltage headroom in the profile** (`PATH_VOLTS` = 10 V, `trajectory::volts_cap`): the move
   is slowed until the outer wheel's cruise FF (linear + angular) fits in 10 V. Test:
   `trajectory_leaves_voltage_headroom_on_curves`.
6. **Motor-lag lead** (`DRIVE_LAG_S`, PLACEHOLDER 0): feedforward taken τ ahead on the reference.
   Test: `feedforward_lead_cancels_motor_lag_overshoot` (straight: 2.0 in overshoot without, < 0.3 in with).

No b/zeta, kP, PID gain or auton was changed. Diagnostics only: `Follower::gains` (a `Gains`
value, `Gains::CONFIG` by default) so a test can vary one number, and `Sim::with_bot`.

### (24, 48, 90) before / after (sim, APPROXIMATE params, noise off)

| run | before | after |
|-----|--------|-------|
| `TEST_MOVE` as in the registry (config FF, no `.precise()`) | 13.58 in, 26.5° (max mid-move 14.1 in) | 7.04 in, 0.7° (max 7.2 in) |
| same move, FF = the plant's numbers (what CALIB would give) | 1.57 in, 2.7° (no pacing / lead / headroom) | **0.10 in, 0.1°** (max 0.35 in) |
| straight 48, config FF | 1.45 in | 0.46 in |
| `.precise()`, config FF | 0.17 in from this start (but 36/60 failures from others) | 0.16 in, 1.0°; 0/60 failures |

The 7 in that is left with config FF is the numbers, not the structure: `TURN_KS` 0.5 V against
the plant's 1.2 V means the robot can't start turning until a large error builds up. Sensitivity
with everything else matched: angular FF within ±10% → under 2 in; 25% low → 4.7 in; 50% low →
10.7 in. Linear FF 25% off → 2.5-3.2 in. **Next step: run CALIB_ANG_* and CALIB_RAMP/STEP_* on the
robot and put the fitted kS/kV/kA (linear and angular) and τ into `config.rs`.**

One modelling assumption decides how much the angular kS matters: the sim applies angular
static friction even while the robot is driving forward (yaw and translation are independent).
CALIB_ANG_* measures turning from rest; a constant-curvature arc on the robot would show whether
the same kS applies while moving.

## 17. CALIB_PRINT (on-robot calibration with terminal summary)

`Routine::CALIB_PRINT` (robot-only) reuses the CALIB runner in `robot/src/calib.rs`: every test
with `Profile::PRINT` (1 V/s ramps, 7 V / 3 s steps, all straight tests inside one 60 in lane so the run fits 10 ft of floor, 10 s hard limit), then a
Ramsete straight 48 in and a 90° point turn, 2 s stops between. Same SD-card CSVs as before, a
terminal line at the start/end of each test, then `v2_core::auton::fit` fits on the brain and
prints a summary block (kS/kV/kA linear + angular with R², τ, max velocity/acceleration,
effective vs tape track width, pod offsets, paste-ready `sim_params.json` / `config.rs` lines),
then `CALIB DONE`. `CALIB_ALL` and the single tests are unchanged (`Profile::FIELD`).

The fitter is checked against the sim (`cargo run -p sim --example calib_print`,
`sim/tests/calib.rs`): it recovers every `sim_params.json` drive number within 1% (kA within
1%, τ exactly), with sensor noise on, and detects the 3 m/s² traction limit instead of fitting
it into kA. It works from encoder positions (not the motors' filtered velocity) and gets the
turn rate from the encoders over the spin-measured effective track width, because
differentiating the IMU every 10 ms turned its noise into a 16% kS / 55% kA error.
