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

Body X is forward, body Y is left, and body Z is up. The saved gait code uses negative foot Z below the coxa pivot. As of 2026-08-08 this is true of the hardware as well as the code; before that the femur and tibia ran backwards and the robot did the opposite of what the convention said.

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

- `firmware/hexapod_gait_controller/hexapod_gait_controller.ino` is the current Teensy/Arduino sketch and the primary control source.
- `docs/hexapod_context.md` is the project history and hardware summary. Update it when hardware or verified behavior changes.
- `firmware/diagnostics/diagnostics.md` contains isolated hardware diagnostic sketches.
- `simulation/hexapod_simulation.py` is a kinematic/stability workbench.
- `simulation/hexapod_mujoco.py` is the MuJoCo physics model.
- `docs/PROJECT_AUDIT.md` records the July 2026 audit, unresolved risks, and recommended test order.

## Important current limitations

- The four ToF sensors and the end-to-end autonomous avoidance behavior are not verified on hardware.
- Swing-foot direction was settled on the robot 2026-08-08. The root cause was not the sign: the femur and tibia servos turn opposite to what the inverse kinematics intends, so a downward target produced a physical lift. Both joints are now corrected in `writeLeg()` (`invertFemur`, `invertTibia`) and `Z_LIFT_SIGN = +1` in the firmware and both Python tools. The corrected gait has **not** been walked yet; treat first walking as a new test, not a repeat.
- The firmware has no recorded per-servo center or pulse-limit calibration. Femur and tibia *direction* is now recorded and applied, but uniformly across all six legs rather than per servo. The project notes say left coxa direction is compensated, but every leg still initializes `invertCoxa = false`; verify this on the robot.
- The physics model omits the measured complete robot mass and distributed masses, and historically allowed more than the stated MG90S stall torque. It is useful for qualitative experiments, not proof that the real robot can carry its weight.
- There is no verified command-loss watchdog, low-battery cutoff, foot-contact sensing, or servo current/stall protection.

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

