# Hexapod Robot — Claude Code Project Context

This document provides complete project context for an ongoing hexapod robot development effort. It is intended as a cold-start reference for Claude Code sessions.

---

## 1. Project Goals

- Build a hexapod robot capable of stable autonomous locomotion and obstacle avoidance.
- Use the project as a hands-on learning platform for: inverse kinematics, gait control, sensor fusion, and real-time control systems.
- Priority is **conceptual understanding** alongside working code — design decisions should be explainable from first principles.

---

## 2. Hardware Inventory

The component list, I2C addresses and power arrangement live in `AGENTS.md`.
They are not repeated here.

### Upgrade History
- Previous MCU: Arduino Mega → replaced by Teensy 4.0
- Electrical overhaul implemented dual-UBEC power architecture, achieving ~251g weight reduction and cleaner power separation between logic and servo rails.

---

## 3. Mechanical Geometry — why it is shaped this way

Link lengths and the six mount angles are listed in `AGENTS.md`. What matters
conceptually:

**Uniform 60° spacing.** The six legs are spaced at 360°/6, so at rest they
form a regular hexagon. This gives a support polygon with the same stability
margin in every direction of travel — the robot is no less stable walking
sideways than forwards. The forward axis is 0° and no leg points directly
forward or backward, so no single leg is uniquely loaded when pushing ahead.

**Radial distance is measured from the coxa pivot, not the body centre.** This
is the single easiest number to get wrong here, and it has caused a real error
in this project before: the foot sits `REST_Y_MAG` from its own pivot, and the
pivot itself sits out from the body centre. Confusing the two understates the
support polygon and makes the robot look more stable on paper than it is.

**Mirrored coxa brackets.** The servo brackets orient the legs radially about
90° neutral positions, and the left-side coxas therefore turn the opposite way
from the right-side ones for the same command. This is a consequence of
mechanical mounting, not a software bug, and must be compensated in software.
Treat the compensation as unverified until checked on the robot — the saved
firmware currently sets `invertCoxa = false` on every leg.

## 4. Software Architecture

### Communication & Timing
- Protocol: I2C for PCA9685, BNO085, and VL53L1X
- Control loop rate: 60–70 Hz
- Servo output: Floating-point PWM calculations

### Command Pipeline (in order)
```
User commands
    → Governor scaling
    → ToF sensor modification
    → Gait execution
```

### Motion Control
- **Inverse kinematics**: Fully implemented. Trigonometric derivation handles coxa/femur/tibia chain with proper coordinate frame transforms accounting for leg mounting angles.
- **Trajectory smoothing**: Min-jerk trajectory smoothing for stable, continuous motion.
- **Gait**: Tripod gait — legs divided into two alternating groups of three. Supports:
  - Forward / backward translation
  - Lateral strafe
  - Yaw rotation (body turn)
- **Planar motion control**: All of the above are implemented as planar (2D ground plane) motions.

### Body Leveling
- BNO085 IMU provides orientation feedback.
- IMU-based body leveling is implemented — the robot compensates for tilt by adjusting leg endpoints to keep the body plane level.

### Obstacle Avoidance (Partially Implemented)
- VL53L1X ToF sensors provide range data.
- Two-state autonomous state machine:
  - **Cruise state**: Normal forward locomotion.
  - **Avoidance state**: Modified velocity/heading when obstacle detected.
- **Current status**: ToF sensor functionality issues have been identified and require debugging. Sensor integration into the pipeline is present but not verified operational.

---

## 5. Inverse Kinematics — Key Principles

The IK chain for each leg proceeds as follows:

1. **Target position** is specified in the body frame (x, y, z).
2. **Coordinate transform** rotates the target into the leg's local frame using the leg's mounting angle.
3. **Coxa angle** is computed from the planar (x, y) position of the target in the leg frame: `θ_coxa = atan2(y, x)`.
4. **Reach** in the leg's sagittal plane is computed: `r = sqrt(x² + y²) - coxa_length`, `z` is the vertical offset.
5. **Femur and tibia angles** are solved using the law of cosines on the 2-link (femur + tibia) chain:
   - `L = sqrt(r² + z²)` (distance from femur pivot to foot)
   - `cos(θ_knee) = (femur² + tibia² - L²) / (2 · femur · tibia)`
   - Femur angle accounts for both the geometric elevation and the knee configuration.

Gary has independently rederived and validated this geometry — it is understood from first principles, not just implemented.

---

## 6. Known Issues

| Issue | Status |
|---|---|
| VL53L1X ToF sensors not functioning correctly | Under investigation — root cause not yet confirmed |
| Obstacle avoidance state machine untested end-to-end | Blocked by ToF sensor issue |
| Left-side coxa directional compensation | Addressed in software; verify in any coxa-related changes |

---

## 7. Development Conventions

- **Testing**: Custom hardware testing modes are used for isolated servo/sensor validation. Diagnostic output is bounded to prevent serial buffer overload.
- **No boilerplate**: Implementation should focus on logic that has conceptual significance. Trivial scaffolding is secondary.
- **Explain decisions**: Any non-obvious design choice in generated code should include a comment explaining *why*, not just *what*.
- **Concept parity**: When introducing new algorithms or control logic, the underlying principle should be surfaced alongside the code.

---

## 8. Where the Code Lives

See the file map in `AGENTS.md`. In short: the Teensy program is under
`firmware/`, one-purpose test sketches under `firmware/diagnostics/`, the two
simulators under `simulation/`, and notes under `docs/`.

`PROJECT_AUDIT.md` holds the July 2026 engineering audit. Firmware/simulation
swing-path parity and the physical servo directions remain unverified.

## 9. Immediate Development Priorities (as of last session)

1. **Debug VL53L1X ToF sensors** — confirm hardware wiring, I2C addressing, and sensor initialization sequence.
2. **Validate obstacle avoidance pipeline** — once sensors are confirmed operational, test the cruise→avoidance state transitions.
3. **Refine avoidance behavior** — tune thresholds, response scaling, and re-entry conditions for the cruise state.
4. **Longer-term**: Path planning and more sophisticated sensor fusion for full autonomous operation.

---

## 10. Learning Objectives Tracker

| Concept | Status |
|---|---|
| Inverse kinematics (3-DOF leg) | ✅ Mastered — independently rederivable |
| Coordinate frame transforms | ✅ Understood |
| Tripod gait mechanics | ✅ Implemented and operational |
| PWM / servo control via PCA9685 | ✅ Operational |
| IMU integration (BNO085) | ✅ Operational |
| ToF sensor integration (VL53L1X) | 🔧 In progress |
| Autonomous state machines | 🔧 Partially implemented |
| Sensor fusion | ⬜ Not yet started |
| Path planning | ⬜ Not yet started |
