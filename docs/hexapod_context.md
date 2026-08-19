# Hexapod Robot — Claude Code Project Context

This document provides complete project context for an ongoing hexapod robot development effort. It is intended as a cold-start reference for Claude Code sessions.

---

## 1. Project Goals

- Build a hexapod robot capable of stable autonomous locomotion and obstacle avoidance.
- Use the project as a hands-on learning platform for: inverse kinematics, gait control, sensor fusion, and real-time control systems.
- Priority is **conceptual understanding** alongside working code — design decisions should be explainable from first principles.

---

## 2. Hardware Inventory

| Component | Details |
|---|---|
| Microcontroller | Teensy 4.0 |
| Servo controllers | Dual PCA9685 (I2C addresses `0x40` and `0x41`) |
| Servos | 18× MG90S (3 DOF per leg × 6 legs) |
| IMU | BNO085 (I2C) |
| Range sensors | VL53L1X Time-of-Flight (I2C) — multiple units |
| Battery | 3S LiPo |
| Power regulation | Dual-UBEC architecture — one rail for logic, one for servos |
| Servo voltage | 6.2V (via UBEC) for improved torque and speed |

### Upgrade History
- Previous MCU: Arduino Mega → replaced by Teensy 4.0
- Electrical overhaul implemented dual-UBEC power architecture, achieving ~251g weight reduction and cleaner power separation between logic and servo rails.

---

## 3. Mechanical Dimensions

| Segment | Length |
|---|---|
| Coxa | 60.0 mm |
| Femur | 45.5 mm |
| Tibia | 120.68 mm |

### Leg Mounting Angles
Legs are mounted at the following body angles (measured from forward axis):

| Leg | Side | Body Mount Angle |
|---|---|---|
| LF (L1) | Left | −30° |
| LM (L2) | Left | −90° |
| LR (L3) | Left | −150° |
| RF (R1) | Right | +30° |
| RM (R2) | Right | +90° |
| RR (R3) | Right | +150° |

Legs are uniformly spaced at **60° increments** (360° / 6 legs), forming a regular hexagon when extended to REST_R. The forward axis is 0°; no leg points directly forward or backward.

**Note:** Servo brackets orient legs radially at 90° neutral positions. Left-side coxas have an apparent reversed direction vs. right-side due to mechanical mounting asymmetry — this is a hardware artifact, not a software bug, and needs compensation in software. **Not yet done**: the firmware's `invertCoxa` flag exists for exactly this but is `false` on every leg in the current code — treat left-coxa direction as unverified/uncompensated until confirmed on hardware.

### Robot mass budget

⚠️ **Inherited, not re-weighed on this robot.** These come from the portfolio
project log (`~/Documents/portfolio/docs/projects/hexapod/`), where they are
labelled "Measured" but carry **no date**. `simulation/hexapod_mujoco.py` now uses them
instead of its old 0.25 kg placeholder. `HARDWARE_LOG.md` Step 5 stays open
until they are put on a scale again.

| Item | Mass | Notes |
|---|---:|---|
| Body + PCBs + Teensy + wiring, no servos | 426 g | Derived: 1020 − 6 × 99 |
| Each leg (structure + femur servo + tibia servo) | 90 g | Coxa servo **not** included |
| Each coxa servo | 9 g | MG90S, body-mounted at the pivot |
| Full leg incl. coxa servo | ~99 g | |
| All six legs | ~594 g | |
| Body + legs, no battery | ~1020 g | |
| 3S LiPo | 318 g | |
| **Total all-up** | **~1338 g** | |

Structural model used by the simulation: leg structure = 90 − 2 × 9 = 72 g of
printed PLA+ over Lc + Lf + Lt = 226.2 mm, i.e. linear density
**k ≈ 0.32 g/mm**. This is a smeared average, not a per-part measurement.

**Two known weaknesses in these numbers:**

1. The 90 g leg figure may **predate the lower-leg redesign** (20 g → 10.2 g per
   lower leg, six legs, ~58.8 g saved). If so the legs are now lighter than
   modelled — and lighter at the far end, where it matters most for swing
   inertia and coxa torque.
2. The uniform k contradicts that same redesign: k × Lt predicts a 38.6 g tibia
   against a measured 10.2 g lower leg. The mass is really concentrated at the
   joints (servos, brackets), not spread evenly along the links.

Centre of mass is **not measured**. `compute_stability()` in
`simulation/hexapod_simulation.py` still assumes it sits at the body origin.

---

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
| VL53L1X ToF sensors not functioning correctly | **RESOLVED 2026-08-01.** All four sensors return real distances. Cause: the breakout boards pull XSHUT high, so all four were awake on the shared default address `0x29` from power-on, and the firmware only drove those pins low inside `tofInit()` — after the IMU handshake. The BNO085 negotiated with four sensors on the bus, leaving it in a state where every `init()` failed. Fixed by holding XSHUT low at the top of `setup()`. Evidence in `HARDWARE_LOG.md`. |
| ToF sensors characterised against known distances | Not started — sensors work but no reading has been checked for accuracy |
| Obstacle avoidance state machine untested end-to-end | Unblocked, but still untested. Auto mode has no sensor-staleness check: a dead sensor reads as open space |
| Left-side coxa directional compensation | Not implemented — `invertCoxa=false` on every leg in the current firmware, despite this row's original claim otherwise |
| Femur/tibia servo direction inverted vs. the IK | **FIXED 2026-08-08.** Both joints turned backwards relative to `computeIK()`, which made every statement about `Z` in this project backwards: `U`/`J` were reversed, and `Z_LIFT_SIGN = -1` produced a *lift* instead of the documented downward push. Two errors cancelled, so the robot walked while no document matched it. Fixed with `invertFemur`/`invertTibia` mirroring about the neutral pose (standing pose unchanged), paired with `Z_LIFT_SIGN = +1` in all three files. Confirmed one joint at a time on the robot. **Corrected gait not yet walked.** |
| Coxa servos burning out while stationary, audible buzzing at rest | **Undiagnosed, 2026-08-08.** Physics rules out gravity: coxa static torque demand is ~0 because the axis is vertical. Suspects are a servo stalled against a mechanical limit (one shared calibration map for all 18, `invertCoxa` never applied) or hunting on a sagging servo rail. See `HARDWARE_LOG.md`. |
| Femur/tibia servos are over budget for walking | **New 2026-08-08, simulation only.** With the ~1.34 kg mass model, a three-leg tripod stance needs 0.351 N·m at the femur and 0.221 N·m at the tibia against an MG90S stall of 0.216 N·m — 162% and 102%. Standing on six legs is already 81% / 51%. Depends on inherited masses; re-weigh before acting. |

---

## 7. Development Conventions

- **Testing**: Custom hardware testing modes are used for isolated servo/sensor validation. Diagnostic output is bounded to prevent serial buffer overload.
- **No boilerplate**: Implementation should focus on logic that has conceptual significance. Trivial scaffolding is secondary.
- **Explain decisions**: Any non-obvious design choice in generated code should include a comment explaining *why*, not just *what*.
- **Concept parity**: When introducing new algorithms or control logic, the underlying principle should be surfaced alongside the code.

---

## 8. File / Code Location Note

The current Teensy sketch is stored locally as `firmware/hexapod_gait_controller/hexapod_gait_controller.ino`. Despite the extension, it is raw Arduino/Teensy C++ and is the present primary control source. `simulation/hexapod_simulation.py` is the kinematic workbench, `simulation/hexapod_mujoco.py` is the MuJoCo physics model, and `hexapod_matlab.md` is legacy reference material.

See `PROJECT_AUDIT.md` for the July 2026 logic and engineering audit. In particular, firmware/simulation swing-path parity and physical servo directions remain unverified.

---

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
| Tripod gait mechanics | 🔧 Implemented in code — not yet verified walking on hardware |
| PWM / servo control via PCA9685 | 🔧 Implemented in code — no per-servo calibration yet, see PROJECT_AUDIT.md |
| IMU integration (BNO085) | 🔧 Implemented in code — zero/axis-sign/correction direction not yet verified on hardware |
| ToF sensor integration (VL53L1X) | ✅ Working on hardware (2026-08-01) — but not yet checked for accuracy |
| Autonomous state machines | 🔧 Partially implemented — needs a sensor-staleness fail-safe before use |
| Sensor fusion | ⬜ Not yet started |
| Path planning | ⬜ Not yet started |
