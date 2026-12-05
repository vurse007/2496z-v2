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
- `BrakeMode::Coast` was modelled as 0 V into the same drive model; the real coast-down will differ (fixed in section 18: the robot coasts 13-20 in where 0 V stopped in ~4)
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
Ramsete straight 48 in and a 90° point turn, 2 s stops between. Terminal only (no SD card; it runs at the start of driver control), a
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

## 18. Measured physics (CALIB_PRINT on the robot, Dec 4, 2026)

The robot's terminal output is saved in `sim/calib_runs/2026-12-04_calib_print.txt`. Every
drivetrain value in `sim_params.json` now comes from it; each entry's `source` says how.

| param | value | status | from |
|---|---|---|---|
| linear kS / kV | 1.333 V / 6.138 V/(m/s) | MEASURED | ramp fit, R² 0.998 |
| linear kA | 0.92 V/(m/s²) | MATCHED | see "lag vs inertia" below; kA/kV = 0.15 s |
| angular kS / kV | 2.125 V / 1.056 V/(rad/s) | MEASURED | angular ramp fit, R² 0.976 |
| angular kA | 0.20 V/(rad/s²) | MATCHED | CALIB_ANG_STEP t63 0.21 s, ss 267 rpm |
| motor tau | 0.01 s | MATCHED | below what the run resolves (0-0.01 s reproduce it) |
| max accel | 3.66 m/s² | MEASURED | peak in the 7 V steps (uncapped model: 6.2; uncapped sim peaks 4.8) |
| max vel | 1.65 m/s | DERIVED | 600 rpm x 0.75 x pi x 2.75 in free speed (fit extrapolates 1.74) |
| track width | 12.32 in effective | MEASURED | spin, 366.9° (tape 11.25 in) |
| coast | 0.85 m/s², 14.2 rad/s² | MEASURED | four straight coasts of 13-20 in; the spin's 6.4° coast |
| pod offsets | +0.11 in / +0.05 in | MEASURED | spin |

Wheel diameter, gear ratio and the pods' wheel diameters are still PLACEHOLDER; kV/kA are in
those units. The 48 in validation straight read 48.77 in on odometry and was not taped.

**Lag vs inertia.** From voltage and speed alone, a motor lag `tau` and the drive's own time
constant `kA/kV` can't be told apart: the response `1/((tau s + 1)(kA/kV s + 1))` is symmetric
in them. The robot's fitter took the swapped branch (tau 0.150 at its search limit, kA -0.004).
A sim with kA = 0.92 (kA/kV = 0.15 s), tau = 0.01 and the 3.66 m/s² cap reproduces that exact
printout (tau 0.150, kA -0.04, peak 3.66) and the steps' t63 and steady rpm, while a true
lag-only drive (tau 0.15, kA 0) peaks at 4.8 m/s² instead of 3.66. Physically the V5 motor
responds within ~10 ms and a ~7 kg drive's kA/kV is ~0.13-0.15 s, so the sim uses the inertia
branch. The fitter now does too: of the lags that fit within 5% of the best, it takes the
shortest with kA > 0, searching 0-0.25 s (`fit_does_not_swap_lag_and_inertia` fails on the old
fitter). On the matched sim it gives back kA 0.939, tau 0.025.

**Coast.** `DRIVE_BRAKE` is `Coast`: after `stop()` the motors are open circuit. The sim used to
brake against back-EMF (0 V), stopping in ~4 in; the robot coasted 13-20 in after each straight
test (v²/2d = 0.70-1.12 m/s², mean 0.85). `Body::coast` now slows the robot at the measured
friction decelerations when both sides are braked. The 21 in lane margin held, but only just:
the 7 V step forward coasted ~20 in.

**Checking it.** `cargo run -p sim --example calib_print` prints the robot's terminal lines on
the sim. On the measured params it matches the robot run within: ramp travel 1-3 in per second,
step t63 0.18 s (robot 0.18/0.21), step steady 337 rpm (robot 332 fwd / 347 rev), angular step
t63 0.21 s / 263 rpm (robot 0.21 / 267), spin 3.75 s (robot 3.94), and the fit's kS/kV within
2%. `sim_reproduces_the_dec_4_robot_run` pins this. The fitter and follower tests now run on a
fixed plant (`Params::test_plant()`, the Dec 1 approximate values) so a new measurement doesn't
change what they test.

**Not modelled (seen in the run).**
- Forward is ~4% slower than reverse (steps 332 vs 347 rpm; ramps ~0.25 V more kS forward).
  That's either the robot or a floor slope of ~0.8°, and one run can't tell. Running CALIB_PRINT
  again facing the other way down the lane would settle it. The sim uses the average.
- Driving forward, the left side runs ~3% faster (step L340 R329 rpm): heading drifted ~8° over
  60 in open loop, with reverse symmetric. The sim's linear/angular split has angular stiction
  (kS 2.1 V), so it can't drift from a small side imbalance. Closed loop, Ramsete takes it out.
- In the spin the left motors turned 2335° vs the right's 2017° (16% more): the robot turns
  about a point right of centre, or the left side scrubs more.
- Below ~2 V the robot barely moves (0.1 in at 2 V forward); the linear kS is the moving fit.

**Controller on the measured plant.** Before the update below, the controller's feedforward
(`config.rs` WHEEL_K*, TURN_K*, DRIVE_LAG_S) was its own placeholder guess. On the measured
sim:
- `TEST_MOVE` (50, 50, 45°) ends 16.7 in off with the config feedforward, and 0.21 in with the
  feedforward set to the measured values.
- The (24, 48, 90°) curve ends 8.6 in off (0.97 in with `.precise()`, after 7.4 s), and 0.09 in
  in 2.9 s with measured feedforward.
- Two of the corrector's 24 test starts end 1.03-1.1 in from the target. It settles inside
  1 in, then the robot coasts. `CORRECT_DRIVE_MIN_V` (1.5 V) is barely above the measured
  linear kS (1.33 V, ~1.45 forward).

**config.rs updated (Dec 4, 2026).** At the user's request, `WHEEL_KS/KV/KA` = 1.333 / 6.138 /
0.92, `TURN_KS/KV/KA` = 2.125 / 1.056 / 0.20, `DRIVE_LAG_S` = 0.01 and `DRIVE_TRACK_WIDTH_IN` =
12.32. These are the measured drive numbers, not tuned gains (b, zeta, kP, PID unchanged). On
the measured sim `TEST_MOVE` now ends 0.21 in off (max tracking error 0.21 in) and the
(24, 48, 90°) curve 0.09 in. The corrector doesn't use the feedforward: still 2/24 starts end
1.01-1.03 in off after coasting past its 1 in tolerance.

## 19. Fixes after the Dec 4 run, and a better CALIB_PRINT for the rerun

No gains tuned and no auton changed. The fitter, corrector and calibration plan changed.
Each change has a test.

**Corrector: 2/24 starts ended ~1.03 in off.** There were two causes:
- **Pod offsets.** `config.rs` had them at 0, but the run measured 0.11 / 0.05 in. On a pivot
  that is an odometry error, so the corrector was chasing a pose that wasn't there.
  `VERTICAL_POD` / `HORIZONTAL_POD` `offset_in` are now the measured values.
- **Settling.** The corrector settled while the robot was still rolling. It now also needs the
  wheels under `SETTLED_MPS` (0.02 m/s) before it calls the move done.
  `follower::corrector_*` now runs on both plants, and all 24 starts converge on each.

**Fitter: lag and inertia swapped.** The step response `1/((tau s+1)(kA/kV s+1))` is
symmetric in tau and kA/kV. The fitter took the wrong branch (tau 0.150 at the search limit,
kA −0.004). Changes:
- tau now searches 0–0.25 s.
- Among fits within 5% (`TAU_TIE`) of the best with kA > 0, it takes the shortest lag.
- `fit_does_not_swap_lag_and_inertia` fails on the old fitter and passes now.
- The sim's matched kA 0.92 / tau 0.01 stands. Expect the rerun's printed fit to agree.

**Coast.** `brake()` is open-circuit on the robot, so the sim now coasts at constant friction
deceleration (`coast` in sim_params.json) instead of braking on back-EMF.

**CALIB_PRINT plan (`PRINT_PLAN`, 17 steps).**
1. Ramps and steps facing down the lane.
2. Drive to mid-lane (`LANE_MID_IN` 30 in).
3. Angular ramp, angular step and spin.
4. Turn around and go back to the start.
5. The same straight tests again facing back up the lane (`CALIB_*_BACK`).
6. Turn back down the lane and run the validation.

The straight tests now stop by lane position from odometry (`Lane`), so both directions fit
in 10 ft.

**New in the summary.**
- **Forward vs reverse:**
  - `robot_fwd_v` = ½((fwd_a+fwd_b)−(rev_a+rev_b)), the robot's own asymmetry.
  - `down_lane_v` = ½((fwd_a+rev_b)−(rev_a+fwd_b)), the floor.
  - Slope = asin(½·down_lane_v/(kA·g)).
  - Both feed sim_params.json `direction` (`linear_fwd_extra_v`, `floor_slope_deg`), which
    is NOT_MEASURED until the rerun. `fit_separates_robot_asymmetry_from_floor_slope` checks
    it recovers 0.3 V / 0.8° from the sim.
- **Tracking wheel / drive encoders:** a ratio over the straight tests. It warns if the ratio
  is more than 2% off 1, which means a wheel diameter or gear ratio is wrong.

**Raw dump and refit.**
- After the summary, CALIB_PRINT prints every sample between `RAW BEGIN` and `RAW END`:
  `t,vl,vr,pos_l,pos_r,imu,vert,horiz`, 3 decimals, about 7,000 lines.
- Paced at 5 lines per 20 ms, it takes about 30 s.
- `cargo run -p sim --example refit -- calib.txt` refits a saved capture with the current
  fitter, so fitter changes can be checked on the real data without another run.
- Full rate and 3 decimals are needed. At 20 ms or 0.1° the twice-differentiated acceleration
  is too noisy, and kA comes out 27–48% low.
- `refit_of_the_raw_dump_matches_the_on_run_fit` checks the round trip.
- `sim::calib::run_print_text` gives the sim's version of the terminal text.

**Second run (Dec 4, `sim/calib_runs/2026-12-04b_calib_print.txt`).**

The per-test lines arrived intact. The summary and about 85% of the raw dump were lost on the
terminal link. Rust std's vexos stdout blocks until the brain's 2 KB FIFO drains, so the brain
doesn't drop bytes; the loss is downstream, a slow link such as the controller radio.

- **Forward vs reverse is noise.**
  - Robot −0.06 V, floor +0.04 V (about 0.1° with kA 0.92).
  - Step steady speeds were 325–343 rpm with no direction pattern.
  - `direction` is now MEASURED at 0 / 0. The first run's ~4% forward deficit was run-to-run
    spread.
- **Left side stronger, both runs, both directions.**
  - Steps: L354/R321 and L362/R341.
  - Spin: L2309 vs R2018 motor degrees (+14%).
  - Not modelled yet (it needs a per-side gain); Ramsete closes it.
- **Step rise is a plain exponential.**
  - About 335·(1−e^(−t/0.18)) rpm, with no dead time. The sim with kA 0.92 / tau 0.01 /
    cap 3.66 matches it within ~10 rpm from 0.15 s on.
  - The fitter on this run still printed tau 0.135 / kA 0.066, so the fitter misreads real
    step data. The physics doesn't change. Diagnosing the fitter needs an intact raw dump.
- **Raw dump hardened for lossy links.**
  - Each row is `log:...*XX`: the test index in `PRINT_PLAN` order, plus an XOR checksum.
  - `refit` keeps only rows that check out.
  - The fitter skips derivative windows across gaps longer than 2.5 loop periods.
  - The summary is printed paced, and printed again after the dump.
  - Progress lines say how long is left.
  - `refit_survives_a_lossy_terminal_link` keeps 1/3 of the lines in chunks with spliced
    lines: every spliced row is rejected and kS/kV stay within 10%.

## 20. Third run: final numbers (Dec 4, 2026, `sim/calib_runs/2026-12-04c_calib_print.txt`)

A complete run: every test both ways, and the validation. The summary arrived whole (paced).
The raw dump arrived 14% intact again, too little to refit.

**Lag and inertia are one number.** The robot's fit came back tau 0.150 / kA 0.082 a third
time.
- With either term small, the drive is a single pole: a lag and `kA/kV` give the same speed for
  any commanded voltage. Only `kA + tau·kV` is measurable.
- The fitter no longer searches tau. It uses `config::DRIVE_LAG_S` (0.01, ASSUMED), fits kA for
  it, and prints the effective inertia and time constant.
- `fit_measures_the_effective_inertia_whatever_the_lag`: plants splitting the same inertia
  with lags of 0–0.15 s all fit the same kA.

**kA from what the robot measures directly.** The 7 V steps give, over four steps:
- travel at 1 s: 27.5–28.2 in
- travel at 2 s: 62.4–64.4 in
- t63: 0.20–0.24 s
- peak acceleration: 3.66 m/s² (the same in both complete runs)

An uncapped sim with kA 1.25–1.3 reproduces all four. The 3.66 is simply (7 V − kS)/kA, so
the acceleration cap is gone (`max_accel_mps2` 0). The old kA 0.92 + cap 3.66 had been matched
to the swapped fitter outputs and left early step travel about 1.5 in high.

**Values (sim_params.json and config.rs agree).**

| | value | status |
|---|---|---|
| linear kS / kV | 1.279 V / 6.265 V/(m/s) | MEASURED (R² 0.997) |
| linear kA | 1.28 V/(m/s²) | MATCHED to step travel, t63 and peak |
| angular kS / kV | 2.21 V / 1.038 V/(rad/s) | MEASURED (R² 0.963) |
| angular kA | 0.20 V/(rad/s²) | MATCHED to ang step t63 0.21 s |
| tau / DRIVE_LAG_S | 0.01 s | ASSUMED |
| accel cap | none | MEASURED (not traction-limited) |
| track width | 12.32 in | MEASURED (12.32 in both complete runs) |
| vertical pod offset | 0.09 in | MEASURED (first run 0.11) |
| horizontal pod offset | 0.05 in | UNCERTAIN: the spins gave 0.05 and 0.43; measure with a ruler |
| direction | 0 / 0 | MEASURED: robot +0.02 V, floor −0.10 V (~0.3°), opposite signs to run 2 |

**Fitter output fix.** The "fastest wheel speed seen" line now comes from encoder positions.
A motor velocity reading had printed 7.05 m/s.

**Controller on the new plant.** No gains changed.
- `TEST_MOVE` ends 0.26 in off (0.27 in with noise).
- The (24, 48, 90°) curve ends 0.09 in off.
- The `diagnose` sweeps behave as before.

**Not modelled.**
- The left side is 2–10% stronger (steps L>R in every run; spin L+14%).
- The first ramp of a run breaks away later than the others (2.7 in at 3 s vs 6–7 in).
- Tracking wheel / drive encoders read 0.984: within 2%, but the wheel diameters are still
  placeholders.

**Validation straight.** Odometry said 49.51 in for a 48 in move. Tape it to check the wheel
diameters.

`AUTON` is back to `TEST_MOVE`, the driver-control calibration block is commented out again,
and `PRINT_RAW` is off.

## 21. Filling the gaps from the data we have (no new robot run)

**Pod offsets (APPROXIMATED).**
- Least squares of pod travel against IMU angle over the ANG_RAMP, ANG_STEP and SPIN raw rows
  of runs b and c gives vertical **0.02** and horizontal **0.12** in.
- The turning centre moves with turn speed. The fast turn tests give 0.00–0.02 / 0.04–0.15,
  the 4 V spins 0.10–0.12 / 0.19–0.52. That's why the two spins' printed horizontal offsets
  disagreed.
- config.rs and sim_params.json match.

**Validation overshoot explained.**
- Diagnose layer 12 runs VALIDATE_STRAIGHT with the feedforward config.rs had on Dec 4 (kS
  1.333, kV 6.138, kA 0.92), on the measured plant. It ends 1.21 in past the target; the robot
  ended 0.77 and 1.51 in past.
- Current config: 0.13 in. That is evidence for the new kA.
- The tape measurement is still needed for absolute scale.

**Wheel diameters.**
- Tracking wheel / drive encoders read 0.984. The placeholder 2.0 in pods and 2.75 in / 0.75
  drive agree with each other to 1.6% (a wrong pod size, e.g. 2.75 in, would read 1.375).
- Absolute size still needs a tape: nothing in a run measures length.

**Left side runs ahead: a drive imbalance, not geometry.**
- In every straight test (runs b and c), the IMU heading change equals the left-minus-right
  motor travel / 12.32 in, within about 1°. The left motors really turn further, so it isn't
  a bigger wheel or toe-in.
- New `friction.*` in sim_params.json and physics.rs:
  - `left_easier_v`: the left side has that many volts less friction than the right.
  - `scrub_fade_m` L: once rolling, friction is per wheel (`kS_lin·sgn(v_side)`), plus side
    scrub `(kS_ang − kS_lin)·wL/|(v, wL)|`, which fades while the robot rolls forward.
  - Pure straights and spins keep the same kS.
- Fitted to the six straight-test drifts and the spin's left/right travel: left_easier 0.22 V,
  L 0.8 m (0.6–1.0).
- The sim then drifts +7..9° forward and −7..−9° reverse per 60 in (robot +8..9 / −6..−8),
  with spin L/R travel 1.139 (robot 1.136).
- The fit is unchanged. Test: `coupled_friction_reproduces_the_robot_drift`.

**Open question: the two friction models disagree on curves.** Diagnose layer 13, config FF:

| | axis-wise (default) | coupled scrub 0.8 m |
|---|---|---|
| straight 48 | 0.12 in | 0.13 in |
| curve (24, 48, 90) | 0.91 in | 9.47 in |
| TEST_MOVE (50, 50, 45), max tracking error | 1.49 in | 7.63 in |

- The drift data only constrains gentle turning. If side scrub really fades on curves, the
  controller's TURN_KS (2.21 V from in-place turns) over-drives curves by ~2 V.
- `scrub_fade_m` stays **0** (axis-wise) until a curve is run on the robot.
- With the imbalance on, the axis model's TEST_MOVE tracking error went from 0.26 to 1.49 in
  (Ramsete fighting the stronger left side through the turn).
- No controller gains changed.

**Settled on the robot (Dec 4): scrub holds on curves.**
- TEST_MOVE on the robot, at 43% battery: a smooth arc, ending at (49.3, 49.6, 45°) by
  odometry, 0.8 in short. The `done in` terminal line was lost on the link; the controller's
  R/E lines showed the result.
- The coupled model predicts a hard early turn (~20° past the planned heading within a foot)
  and a wiggle back. That didn't happen.
- `scrub_fade_m` stays 0, and the controller's TURN_KS is consistent with the robot.
- What's left: side scrub gives a little at very small turn rates (so the 0.11 V imbalance
  curves an open-loop straight ~8°/60 in) but grips at curve rates. That's tire-like
  saturation, not modelled. The axis model reproduces the in-place turns and curves; it can't
  reproduce the open-loop straight drift or the spin's 13.6% left/right travel. Closed loop,
  Ramsete corrects both.

**Geometry confirmed (Dec 4).**
- Drive wheels measured at 2.75 in (config already had 2.75). `DRIVE_GEOMETRY_MEASURED` is
  now true, so CALIB_PRINT stops flagging it.
- TEST_MOVE's end pose on the controller matched the tape, so the 2.0 in effective
  tracking-wheel size is right.
- With both, the straight tests' 0.984 tracking/drive travel ratio checks the 0.75 gear ratio.
- kV/kA are unchanged: they were already in these units.
- Left as PLACEHOLDER: only the sensor noise and timing values (noise.*, motor_period_ms).
  They're illustrative, and the noise is off by default.
