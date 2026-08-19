# Hexapod project audit — July 18, 2026

> **Status note added 2026-08-01.** This document is a dated snapshot and its
> findings are deliberately left as written. Some have since been resolved on
> hardware — notably finding 3: the ToF sensors now work, root cause identified
> and fixed. Body-height direction, servo power-on behaviour, a command-loss
> watchdog, and firmware/simulation trajectory parity were also addressed.
> **`HARDWARE_LOG.md` is the current record of what has actually been verified
> on the robot.** Where the two disagree, the log wins.

## Bottom line

The project has a thoughtful foundation: the leg geometry is explicit, the gait has a long 75% stance period, commands are bounded, servo motion is rate-limited, boot motion defaults to zero, IMU corrections are reduced during swing, and sensor diagnostics are intentionally bounded.

It is not ready to be called a validated autonomous robot. The saved firmware had a compile error, distance sensing is not proven, simulation and firmware trajectories disagree, actuator calibration is missing, and the physics model is too incomplete to establish torque or stability margins. The next productive step is controlled hardware characterization, not path planning.

## Corrections made during this audit

- Added the two missing cosine constants used by the left ToF sensors. Without them, the saved Teensy sketch could not compile.
- If a ToF sensor fails initialization, its XSHUT line is now returned low. This prevents a failed unit at the default `0x29` address from colliding with the next sensor during startup.
- The ToF median and low-pass filters now start from the first real measurement instead of several artificial 2000 mm samples. This removes avoidable braking delay after startup or reinitialization.
- Corrected both Python models to place each coxa pivot 92.58 mm from the body center, making the nominal support radius about 232.58 mm. The previous 140 mm footprint understated and misrepresented the physical geometry.
- Changed the kinematic workbench's default servo limits from 5–175 degrees to the firmware's 20–160 degrees.
- Removed the duplicated phase endpoint from the workbench's circular velocity and acceleration calculation, which had distorted the cycle-boundary derivatives.
- Made the speed optimizer enforce its acceleration limit; it previously accepted configurations based on velocity, position, and static margin while ignoring the acceleration setting.
- Reduced the MuJoCo actuator ceiling from 0.40 N·m to the stated approximate MG90S stall torque of 0.216 N·m.
- Added `AGENTS.md` so future work preserves the physical geometry, known uncertainties, safety rules, and test sequence.

These are logic corrections only. A Teensy build and hardware test are still required.

## Highest-priority findings

### 1. Establish the real swing direction before walking tests

The code says negative Z is downward. At rest, `REST_Z = -75 mm`, but firmware uses `Z_LIFT_SIGN = -1`, so a nominal 30 mm swing moves the target toward roughly `-105 mm`: 30 mm farther down. Both Python tools instead add 30 mm, moving toward `-45 mm`, which is an upward lift.

Do not flip this sign while the robot is bearing weight. Support the chassis, command one leg through a slow cycle, and measure whether the foot rises or pushes down. Then make the firmware, kinematic workbench, and MuJoCo model identical in swing sign and timing.

### 2. Build a per-servo calibration table

All 18 servos currently share the same 500–2400 microsecond mapping and 20–160 degree limits. Tibia trim is a common +25 degrees, and no leg enables the available coxa inversion flag. That is not enough to protect a mechanism with mirrored brackets and individual horn-placement errors.

For every joint, record:

- PWM channel and physical leg/joint.
- Pulse width at a measured mechanical center.
- Positive command direction.
- Minimum and maximum pulse that preserve hard-stop clearance.
- Neutral trim under the robot's actual assembly.

The context says left coxa reversal is compensated, but the saved code sets `invertCoxa = false` for all six legs. Treat that claim as unverified.

### 3. Make autonomous mode fail safe on missing or stale range data

The ToF startup sequence is structurally reasonable, but the controller still treats an unavailable sensor as a far distance. It also has no age limit for the last good reading. A disconnected or frozen sensor can therefore look like clear space. Auto mode should remain stopped unless the required sensors are initialized, producing valid status, and updating within a defined time limit.

Before changing avoidance gains, log each sensor's raw distance, range status, timeout flag, and time since last update against known targets. Wide-angle outer sensors should be characterized near walls because projecting their slanted range onto the forward axis can create conservative stops.

### 4. Add command-loss and battery protection

Manual velocity commands remain active until another character arrives. A Bluetooth or serial disconnect can leave the robot walking. Add a command timestamp and reduce motion to zero if manual commands become stale. Auto mode should be an explicit exception with its own stop conditions.

The 3S LiPo also needs a verified low-voltage strategy. If no battery management system provides cutoff, measure pack voltage and stop motion before cell voltage becomes unsafe under load. Brownout, servo-rail sag, and logic resets should also force zero motion.

### 5. Rebuild simulation credibility before using its optimization results

Before this audit, the Python tools used a 140 mm foot radius from the body center even though the firmware uses 140 mm from the coxa pivot and separately records a 92.58 mm body radius. They now use the resulting 232.58 mm nominal support radius, and the MuJoCo actuator ceiling now matches the stated approximate 0.216 N·m MG90S stall torque.

The physics model still omits the measured complete robot mass and center of mass, including the distributed mass of 18 servos and the battery. Its body mass is only a placeholder. Contact friction and joint stiffness are also assumptions.

Until those values are measured and modeled, stability and speed sweeps are comparative design aids only. They cannot demonstrate that the real servos have enough continuous torque or that the robot will not tip.

## Gait and stability assessment

The 75% stance fraction is conservative. With two groups half a cycle apart, each tripod swings for 25% of the cycle and there is nominally a six-foot support interval between swings. The 0.05-cycle front-leg lead softens simultaneous contact but briefly changes the support set from a pure tripod. This should be evaluated with the measured center of mass, especially when the battery moves the center fore or aft.

At the default 65 mm stride and 2.2 second period, the ideal no-slip travel rate is about 30 mm/s. That is appropriately slow for early tests. Increasing step height does not increase forward speed; it increases joint travel, peak acceleration, energy use, and the chance of reaching a singular or hard-stop region.

Stopping currently sets gait amplitude to zero, which sends all feet back toward their rest locations rather than truly freezing their current Cartesian positions. Slew limiting softens the motion, but an obstacle stop can still drag planted feet. A later gait revision should lower swing feet, smoothly reduce stride, and settle into a defined six-foot stance.

The IMU governor is a useful secondary safeguard, but it is not a balance controller. It scales velocity above 5 degrees of tilt and reaches zero at 12 degrees, while a panic hold begins at 16 degrees. Verify IMU zero, axis signs, and correction direction before relying on these numbers. Absolute leveling can also fight a deliberate slope; it should be gain-limited and tested on known inclines.

## Project organization assessment

The main weakness is not code volume; it is lack of a single testable source of truth. The primary sketch is stored as `firmware/hexapod_gait_controller/hexapod_gait_controller.ino`, the Python tools claim parity while differing from it, the MATLAB workbench contains older parameters, and the context file still says the primary source is missing.

Recommended cleanup after the hardware baseline is preserved:

1. Put the verified firmware in a normal Arduino/PlatformIO project while keeping one authoritative calibration file.
2. Add small automated checks for IK reach, gait continuity, servo limits, phase groups, and constant parity between firmware and simulation.
3. Record dated hardware test results, complete mass, center of mass, current draw, battery limits, and exact library/board versions.
4. Add sensing in layers: reliable ToF freshness first, then foot contact or servo-current evidence, then higher-level navigation.

## Safest next test

Compile the corrected Teensy sketch, disconnect servo power, and run an I2C/address diagnostic. Confirm BNO085 `0x4A`, both PCA9685 boards, and four unique ToF addresses. Then power only one unloaded leg and use the joint/leg diagnostics to establish channel, center, and direction. Do not begin autonomous walking until these checks pass.

## Verification completed in this workspace

- Both Python files pass Python syntax compilation after the edits.
- A full numerical simulation run was not possible because the active Python installation does not have NumPy (and therefore the simulation dependency set) installed.
- A Teensy firmware build was not possible because no Arduino CLI or PlatformIO toolchain is available in this folder environment. The missing ToF constants were corrected by source inspection, but the complete sketch still needs to be compiled with the actual Teensy board package and installed libraries.
- No claims in this audit substitute for a powered hardware test.
