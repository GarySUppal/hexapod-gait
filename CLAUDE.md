# Hexapod robot — Claude Code project instructions

Physical six-legged robot (Teensy 4.0), not a software exercise. Priorities: safe, repeatable hardware tests and honest validation over adding features quickly. Explain work in plain English for a mechanical engineering student — forces, torque, geometry, stability, sensor behavior, physical test results. Avoid unnecessary software jargon and file-by-file narration.

**`AGENTS.md` is authoritative for safety rules and the hardware verification order — read it before any change that touches motion, calibration, or sensing.** This file adds the technical map AGENTS.md doesn't: file roles, firmware architecture, and the current code-verified state.

## What is actually verified on hardware

**`docs/HARDWARE_LOG.md` is the record.** If something isn't in there, it hasn't been
confirmed on the robot, whatever the code or the simulations imply. Never
describe simulation or a clean build as physical validation.

Verified so far (2026-08-01): all I2C devices present; all four ToF sensors
returning real distances; body-height direction and its travel limits.

Still unverified: servo power gating, per-servo calibration, swing lift
direction, mass/centre of mass/current, walking of any kind.

## Hardware

- Teensy 4.0, Arduino framework, PlatformIO (`env:teensy40`).
- Two PCA9685 servo boards on `Wire`: right `0x40`, left `0x41`.
- 18× MG90S servos (3 per leg): channels `{coxa, femur, tibia}` per leg — see `CH_LF/CH_LM/CH_LR/CH_RF/CH_RM/CH_RR` in the firmware. Note `CH_RF = {0, 2, 1}` — femur/tibia are physically swapped in wiring for that leg only.
- BNO085 IMU (`Wire1`, address `0x4A`).
- Four VL53L1X ToF sensors (`Wire1`, addresses `0x30`-`0x33` via XSHUT sequencing on pins 2-5).
- 3S LiPo, separate logic and 6.2 V servo UBEC rails.

## Geometry (from firmware constants, body X=forward, Y=left, Z=up)

- `L_COXA = 60.0 mm`, `L_FEMUR = 45.5 mm`, `L_TIBIA = 120.68 mm`.
- `BODY_RADIUS = 92.58 mm` — coxa pivot to body center.
- `REST_Y_MAG = 140 mm` — nominal foot radius from the coxa pivot, *not* the body center. Nominal body-center-to-foot radius ≈ `232.58 mm`.
- `REST_Z = -75 mm` — negative Z is below the coxa pivot. This convention is now physically true on the robot; it was not before 2026-08-08 (see Known issues #1).
- Mount angles: LF -30°, LM -90°, LR -150°, RF +30°, RM +90°, RR +150°. Tripod A = LF/LR/RM, Tripod B = LM/RF/RR. Front legs lead their tripod by 0.05 cycle (offsets LF `0.05`, RF `0.55`, vs `0.0`/`0.5` for mid/rear). A LARGER offset swings EARLIER — this was inverted until 2026-08-01.

## File map

| File | Role |
|---|---|
| `firmware/hexapod_gait_controller/hexapod_gait_controller.ino` | **Canonical firmware source.** Edit this, never `src/`. |
| `src/*.ino` | Disposable build output. `sync_sketch.py` puts exactly one sketch here per build target and deletes the rest. Never hand-edit. |
| `sync_sketch.py` | Pre-build step: extracts the firmware or a chosen diagnostic into `src/`. |
| `check_parity.py` | Pre-build step: fails the build if firmware and both Python tools disagree on any shared constant. Also runnable standalone. |
| `hexapod_gui.py` | Control panel — auto-connects over USB or HC-05 bluetooth, sends the same single-character commands. |
| `docs/HARDWARE_LOG.md` | **What has actually been verified on the robot.** The record of truth for hardware claims. |
| `platformio.ini` | Board/framework/lib_deps, pinned to versions verified to compile 2026-08-01. |
| `AGENTS.md` | Safety rules, geometry conventions, hardware verification order. Authoritative — read first. |
| `docs/PROJECT_AUDIT.md` | Dated (July 2026) audit snapshot: findings, risks, corrections made. Historical record — don't edit to "fix" it, file a new note instead if things change. |
| `docs/hexapod_context.md` | Project/hardware history (upgrade log, learning-objective tracker). Update when hardware or verified behavior changes. |
| `firmware/diagnostics/diagnostics.md` | Standalone diagnostic sketches, one per `## ` section. Each is flashable via its own build target — see below. |
| `simulation/hexapod_simulation.py` | Kinematic/stability Python workbench. |
| `simulation/hexapod_mujoco.py` | MuJoCo physics model. Renamed from `hexapod_pybullet.py`, which never used PyBullet. |

## Firmware architecture

**Command pipeline**, run every loop iteration (`loop()` in the firmware):

```
handleSerial()                 user keys -> cmdX/cmdY/cmdW, or runAutoMode() sets them in MODE_AUTO
    -> applyGovernor()         scales by IMU tilt (govScale), enforces panic hold
    -> tofUpdate()             reads + median/IIR-filters the 4 ToF sensors
    -> tofModifyCommands()     braking (s factor), yaw/strafe avoidance, stop latch
    -> updateLeg() x6          per-leg: foot trajectory -> body->leg transform -> IMU-leveling dZ -> computeIK() -> writeLeg()
    -> writeServo()            slew-limited, dead-banded, safety-clamped PWM write
```

Modes (`RobotMode`): `MODE_OFF` (servos idle), `MODE_STANCE` (hold + level, no stride), `MODE_WALK` (full gait), `MODE_AUTO` (state machine drives cmdX/Y/W; `AUTO_CRUISE` <-> `AUTO_AVOID`).

**Gait**: selectable, **wave by default** since 2026-08-08. `applyGait()` swaps the trajectory parameters, the per-leg phase offsets and each leg's foot target. Swing/stance foot path is `footTrajectory()`.

| | stance frac | period | foot radius | lift | feet down | femur torque | peak femur rate |
|---|---|---|---|---|---|---|---|
| **wave** (default, `8`) | 0.85 | 6500 ms | 130 mm | 20 mm | 5 always | 0.184 N·m, **85%** of stall | 178 °/s |
| tripod (gated, `9`) | 0.75 | 2200 ms | 140 mm | 30 mm | 3 for 40% of cycle | 0.351 N·m, **162%** | 385 °/s |

`STEP_LENGTH = 65 mm` for both. The 220 °/s femur slew cap is the reference for those rates — tripod also busts the 260 °/s tibia cap at 304 °/s. **Tripod is physically out of reach at the measured 1.34 kg** and is gated behind a `y` confirmation.

Wave lift order is LR, RR, LM, RM, LF, RF (offset `(6-k)/6` for the k-th to lift). `STANCE_FRAC = 0.85` not 5/6, so there is a handover window instead of a foot landing the same instant the next lifts.

**`REST_Y_MAG` (140 mm) is the servo-centre calibration radius, not the gait's foot radius** — that is `restRadius`, which wave sets to 130 mm. They must stay separate: the IK neutrals are computed at `REST_Y_MAG`, so if the neutral tracked the gait, commanding 130 mm would still emit 90° on every servo and the legs would not move at all.

`Z_LIFT_SIGN` sets the swing-lift direction (see Known issues below).

**IK**: `computeIK(X, Y, Z, &alpha, &thetaF, &thetaT)` — coxa angle from `atan2`, femur/tibia from law-of-cosines on the 2-link chain. Silently `constrain()`s reach to `[|femur-tibia|+0.01, femur+tibia-0.01]` instead of flagging unreachable targets.

**IMU governor** (`applyGovernor()`): full speed below 5° tilt (`T_OK`), scales to zero by 12° (`T_MAX`), panic hold latched above 16° (`T_PANIC`) for 600 ms.

**ToF avoidance**: per-sensor median-of-5 + IIR filter; stop latch trips at ≥2 sensors inside `D_STOP` (220 mm) or 1 sensor persisting `PERSIST_FRAMES`; clears at `D_CLEAR` (320 mm) or 3 sensors clear. No sensor-staleness timeout yet — see Known issues.

**Serial commands** (`handleSerial()`):
- Modes: `0` off, `1` stance, `2` walk, `6` auto, `3` level-test (blocking loop), `4` leg-ID test, `5` joint-channel test, `7` single-leg swing test.
- Gait: `8` wave, `9` tripod (prints the stall-torque warning and needs a `y`). Both refuse to run in `MODE_WALK`/`MODE_AUTO`.
- Motion: `w/s` fwd/back, `a/f` strafe, `q/e` yaw, `x` zero.
- Calibration/trim: `+/-` tibia trim, `u/j` body height (`REST_Z`).
- Diagnostics: `R` smooth reset, `D` print leg angles, `v` per-leg vx/vy snapshot, `L` bounded ToF/stride debug capture, `g` ToF status, `G` blocking ToF read test, `T` ToF reinit, `p` print commands.

## Known unresolved blockers

Full safety rules and verification order are in `AGENTS.md` — this is the short list of what's currently wrong or unverified:

1. ~~`Z_LIFT_SIGN = -1` drives the swing foot down~~ — **RESOLVED 2026-08-08.** The sign was never the bug. The femur and tibia servos ran *backwards* relative to `computeIK()`, so a "downward" target came out as a physical lift and the robot walked anyway; every doc, sim and comment was wrong in a way that cancelled. Fixed at the source: `invertFemur`/`invertTibia` in `writeLeg()` mirror those joints about the neutral pose, and `Z_LIFT_SIGN` is now `+1` in all three files. Confirmed one joint at a time on the robot — see `docs/HARDWARE_LOG.md`. **Not yet flown:** the corrected gait has not been walked. Side effect worth knowing: the old geometry lifted the foot only 18.3 mm of the commanded 30 mm and dragged it 12.4 mm inward during swing; both are now correct, so the swing is a visibly bigger motion than before.
2. **No per-servo calibration.** All 18 servos share one `500-2400 µs` / `20-160°` map. `invertCoxa` is `false` on every leg — the claimed left-coxa mounting compensation is not actually implemented. (`invertFemur`/`invertTibia` *are* now set, but uniformly on all six legs, not per-servo.)
3. **`computeIK` silently clamps** unreachable targets instead of flagging them.
4. **ToF sensors work on hardware** (fixed 2026-08-01 — XSHUT must be held low before the IMU comes up, see `docs/HARDWARE_LOG.md`). But no reading has been checked against a known distance, and there is still no age/staleness limit on the last good reading — a dead or frozen sensor looks like open space in `MODE_AUTO`.
5. No low-battery cutoff and no servo current/stall protection. A command-loss watchdog now exists: a controller sends `H` as a heartbeat, and the firmware zeroes motion and drops to stance if it stops arriving for 500 ms. It arms only on the first heartbeat, so hand-driving from a serial monitor is unaffected.

## Build / run

```
pio run                          # compile the firmware
pio run -t upload                # flash it
pio device monitor               # serial console, 115200

pio run -e diag_i2c     -t upload   # I2C bus scan (run with servo power OFF)
pio run -e diag_tofinit -t upload   # ToF init: bus speed / IMU interaction
pio run -e diag_servo   -t upload   # raw PCA9685 channel test
pio run -e diag_imu     -t upload   # BNO085
pio run -e diag_tof     -t upload   # range sensors
pio run -e diag_bt      -t upload   # HC-05 bluetooth

python3 hexapod_gui.py           # control panel (USB or bluetooth)
python3 check_parity.py          # firmware vs simulations
```

Edit `firmware/hexapod_gait_controller/hexapod_gait_controller.ino` for firmware and `firmware/diagnostics/diagnostics.md` for diagnostics — never `src/`, which is regenerated every build.

**Wireless:** commands are accepted from USB and from an HC-05 on `Serial1` (9600) equally. Console output is mirrored to the radio but *drops characters rather than blocking*, because a long dump at 9600 baud would stall the gait loop mid-stride.
