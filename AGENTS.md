# Hexapod project instructions

## Purpose and priorities

This is a physical six-legged robot, not only a software exercise. Improve stable walking, sensing, and autonomy while keeping the mechanisms and control logic understandable from first principles. Safety, repeatable hardware tests, and honest validation take priority over adding features quickly.

Explain work in plain English for a mechanical engineering student. Emphasize forces, torque, geometry, stability, sensor behavior, and physical test results. Avoid unnecessary software jargon and file-by-file narration.

## Current hardware

- Teensy 4.0 controller.
- Two PCA9685 servo boards: right `0x40`, left `0x41`.
- 18 MG90S servos, three per leg.
- BNO085 IMU on `Wire1`.
- Four VL53L1X time-of-flight sensors on `Wire1`, assigned `0x30` through `0x33` using XSHUT pins 2 through 5.
- 3S LiPo with separate logic and 6.2 V servo UBEC rails.
- Link lengths: coxa 60.0 mm, femur 45.5 mm, tibia 120.68 mm in the current firmware.
- Coxa pivots are approximately 92.58 mm from the body center.

## Leg geometry and names

Body X is forward, body Y is left, and body Z is up. The saved gait code uses negative foot Z below the coxa pivot.

| Leg | Mount angle | Tripod |
|---|---:|---|
| LF | -30 degrees | A |
| LM | -90 degrees | B |
| LR | -150 degrees | A |
| RF | +30 degrees | B |
| RM | +90 degrees | A |
| RR | +150 degrees | B |

Tripod A is LF/LR/RM. Tripod B is LM/RF/RR. The front legs currently lead their tripod by 0.05 gait cycle.

`REST_Y_MAG = 140 mm` is the nominal radial foot distance measured in a leg's local frame from its coxa pivot. Do not treat it as the foot radius from the body center; the nominal body-center-to-foot radius is approximately `92.58 + 140 = 232.58 mm`.

## What each file is for

```
AGENTS.md                                   this file
firmware/
  hexapod_gait_controller/*.ino             the robot's control program
  diagnostics/                              one-purpose test sketches
    raw_channel_test/                       drive any PCA9685 channel directly
    bno085_imu_test/                        IMU orientation output
    vl53l1x_tof_test/                       ToF addressing and range output
    leg_channel_verify/                     one leg at a time: channel, centre, direction
simulation/
  hexapod_simulation.py                     kinematic and stability workbench (GUI)
  hexapod_mujoco.py                         MuJoCo physics model
docs/
  hexapod_context.md                        goals, history, architecture, IK reasoning
  PROJECT_AUDIT.md                          July 2026 audit: risks and test order
```

Each sketch lives in a folder of the same name because the Arduino IDE requires
it. `hexapod_simulation.py` launches `hexapod_mujoco.py` by filename from its own
directory, so those two must stay side by side.

**This file is the single source of truth for physical numbers** — link lengths,
I2C addresses, mount angles, rest geometry. Do not restate them in other
documents; reference this file instead. A dimension written down twice is a
dimension that will eventually disagree with itself.

## Important current limitations

- The four ToF sensors and the end-to-end autonomous avoidance behavior are not verified on hardware. The firmware now treats a sensor as trusted only if it initialized, was seeded with a real sample, and reported within 200 ms; untrusted sensors are dropped from the braking and steering logic rather than reading as clear road, auto mode requires all four live to start, and it aborts to stance if any drops out. That is fail-safe logic, not evidence the sensors work.
- The saved firmware and both Python simulations do not currently use the same swing-foot path. In the stated coordinate system, firmware `Z_LIFT_SIGN = -1` drives the swing target downward, while the Python tools model an upward lift. Do not claim simulation/firmware parity until an unloaded single-leg test establishes the physical sign and all three implementations are synchronized.
- The firmware has no recorded per-servo center, direction, or pulse-limit calibration. The project notes say left coxa direction is compensated, but every leg currently initializes `invertCoxa = false`; verify this on the robot.
- The physics model omits the measured complete robot mass and distributed masses, and historically allowed more than the stated MG90S stall torque. It is useful for qualitative experiments, not proof that the real robot can carry its weight.
- The `leg_channel_verify` diagnostic declares the PCA9685 addresses as right `0x41` / left `0x40`, the opposite of the main controller, `raw_channel_test`, and this file. It may therefore drive the opposite side from the leg name it prints. Resolve by I2C scan before using it.
- There is no verified low-battery cutoff, foot-contact sensing, or servo current/stall protection. A 2 s command-loss watchdog now exists in firmware but has not been tested on hardware.
- **The torque budget does not close.** At the nominal 140 mm stance the foot sits 80 mm out from the femur pivot, so on a tripod each supporting femur carries `m·g/3` at that arm: about 0.26 N·m at 1.0 kg against the MG90S's ~0.216 N·m stall. Standing on six legs halves it and is fine; walking is not. The robot has never been weighed, and every torque and stability figure in this project depends on that unmeasured mass. Weigh it before drawing any conclusion about whether the servos are adequate.
- The firmware's stance profile is linear while both simulators use a cosine ease, so their foot-speed profiles differ by about 57 % at peak and only the simulators scrub their planted feet. Firmware foot velocity is also discontinuous at the stance/swing handover. Treat any simulated yaw drift or torque figure as an artifact until these agree.
- The uniform +25° tibia trim is applied after the IK, so the real foot sits roughly 50 mm from where either simulator places it. No stability margin either tool reports describes the pose the robot actually adopts.

## Safe change rules

- Never infer a servo direction from leg names or a visual model. Verify one joint at a time with the robot supported and feet clear of the ground.
- Before changing gait geometry, preserve and state the coordinate convention, joint zero definitions, leg mount angle, and whether a distance is measured from the body center or coxa pivot.
- Do not enlarge servo pulse ranges, joint limits, body-height range, stride, or speed without measured clearance and current/temperature checks.
- A motion command must default to zero at boot. Any future wireless/manual controller must stop on stale commands or disconnect.
- Autonomous motion must fail safe when required range data are missing, stale, or invalid. A failed sensor must not silently look like open space.
- Keep the robot supported during first motion after code, wiring, calibration, or channel-map changes. Have a physical power disconnect within reach.
- Do not describe a desktop simulation as physical validation unless geometry, total mass, center of mass, joint directions/limits, actuator torque, contact properties, and the exact firmware trajectory match measured hardware.

## Verification order

1. Compile the complete Teensy sketch with the exact installed board and library versions.
2. With servo power disconnected, scan both I2C buses and verify every expected address.
3. Support the body; verify leg identity, joint identity, center, and positive direction one actuator at a time.
4. Verify that swing Z actually lifts the unloaded foot, then synchronize the firmware and simulation trajectories.
5. Measure complete robot mass, center of mass, servo-rail voltage under load, and peak/steady current.
6. Test static stance and body leveling at low gain before walking.
7. Test slow tethered walking, then commanded stop and command-loss behavior.
8. Characterize each ToF sensor using logged distance, status, and freshness before enabling autonomous movement.
9. Test avoidance at low speed with a soft obstacle and a spotter.

Record actual measurements and pass/fail results in the project notes. Keep unverified assumptions labeled as assumptions.

