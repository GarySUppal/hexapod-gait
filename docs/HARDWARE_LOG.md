# Hardware test log

Actual measurements and pass/fail results from the real robot, in the order
`AGENTS.md` requires. Anything not written down here has **not** been verified,
regardless of what the code or the simulations claim.

Keep entries dated. Do not delete failed results — a test that failed and was
later fixed is the most useful thing in this file.

---

## 2026-08-01 — first hardware session

**Setup:** Teensy 4.0, PlatformIO, `pio run -t upload` (via Teensy Loader).
Libraries pinned in `platformio.ini`: Adafruit PWM Servo Driver 3.0.3,
SparkFun BNO08x 1.0.6, Pololu VL53L1X 1.3.1. Firmware flash 54 KB.

### Step 1 — Compile ✅ PASS

Clean build. `check_parity.py` confirms firmware, kinematic workbench and
MuJoCo model agree on all 23 shared constants.

### Step 2 — I2C address scan ✅ PASS

Run with `pio run -e diag_i2c -t upload`.

| Bus | Expected | Result |
|---|---|---|
| `Wire` | `0x40` PCA9685 right | **FOUND** |
| `Wire` | `0x41` PCA9685 left | **FOUND** |
| `Wire1` | `0x4A` BNO085 IMU | **FOUND** |
| `Wire1` | 4× VL53L1X | **all 4 respond at `0x29`** when woken one at a time |

Every chip on the robot is present and addressable.

### ToF sensors — ROOT CAUSE FOUND AND FIXED ✅

**Symptom (long-standing):** all four range sensors reported `NOT INITIALIZED`;
`tofInit()` failed every one. Open in `hexapod_context.md` as "root cause not
yet confirmed".

**Not the cause** — both ruled out by measurement, not argument:
- *Power or wiring.* The I2C scan found all four alive.
- *Bus speed / settle time.* A sweep of 100 kHz and 400 kHz against 10/50/100 ms
  settle times initialised 4 of 4 in **every** combination, including the
  firmware's exact 400 kHz / 10 ms.

**Actual cause:** the VL53L1X breakout boards pull XSHUT high, so from power-on
all four sensors are awake and answering on the same default address `0x29`.
The firmware only drove those pins low inside `tofInit()`, which runs *after*
the BNO085 handshake. The IMU therefore negotiated its protocol with four
sensors squatting on the bus, leaving it in a state where every subsequent
`init()` failed.

The giveaway was symmetry: with the sensors awake first, the **IMU** fails
instead. Whichever device initialises second loses.

**Fix:** drive all four XSHUT pins low at the top of `setup()`, before anything
touches `Wire1`. The IMU gets a clean bus; `tofInit()` then brings the sensors
up one at a time as it always intended.

**Result** — `G` blocking read, two consecutive samples:

| Sensor | read 1 | read 2 |
|---|---:|---:|
| T1 inner right | 207 mm | 214 mm |
| T2 outer right | 73 mm | 68 mm |
| T3 inner left | 87 mm | 86 mm |
| T4 outer left | 959 mm | 942 mm |

Stable, and each sensor reads independently. **Not yet characterised against
known distances** — see step 8 below, still outstanding.

### Body height limits ⚠️ PARTLY WRONG — see correction below

*Original entry, 2026-08-01, left intact:*

> `U` now raises the body and `J` lowers it. Both were previously inverted in the
> firmware *and* in the workbench comments; caught on the robot.

Travel clamped to the band where a full gait cycle produces no servo-limit
violations and no unreachable foot targets (from a workbench sweep):

| | value | verified on robot |
|---|---|---|
| `REST_Z = -110 mm` | end of travel | stops, reports `AT LIMIT` ✅ |
| `REST_Z = -75 mm` | default | ✅ |
| `REST_Z = -55 mm` | other end of travel | stops, reports `AT LIMIT` ✅ |

**Correction, 2026-08-08.** The travel limits above are real and still stand. The
*direction* claim is wrong. Observed on the robot: pressing `U` moves the femur
so the foot goes **UP** and the body goes **DOWN** — the opposite of the label,
and the opposite of what this entry recorded as fixed.

The original "which way does the body go" test was evidently read backwards. The
labels on `REST_Z = -110` / `-55` as "highest"/"lowest body" have been removed
above rather than swapped, because which end is which is exactly what is now in
doubt. Re-establish it when the direction fix lands.

**Root cause (analysis, not yet confirmed one joint at a time):** the femur and
tibia servos turn opposite to what `computeIK()` intends, so more-negative `Z`
folds the leg up instead of reaching it down. Traced through the real numbers:

| Commanded | femur cmd | tibia cmd | IK intends | Robot does |
|---|---|---|---|---|
| rest, `Z = -75` | 90.00 | 115.00 | — | — |
| `U`, `Z = -80` | 83.76 | 110.62 | foot down | foot **up** |
| swing, `Z_LIFT_SIGN = -1` | 53.53 | 86.05 | foot down | foot **up** |

Two consequences worth recording:

1. **`Z_LIFT_SIGN = -1` is currently producing a correct physical lift**, via two
   cancelling errors. That is why the robot walks despite the code and both
   simulations claiming the swing foot is driven into the ground.
2. Both Python tools model the foot going *down* during swing. `check_parity`
   passes only because all three files share the number `-1`.

`invertFemur` / `invertTibia` now exist in the firmware for this, mirroring about
the neutral pose so the standing pose cannot shift. **Both are `false`** — no
behaviour change yet.

**Both joints confirmed inverted, 2026-08-08**, one at a time as `AGENTS.md`
requires:

| Joint | Observed | IK expects | Verdict |
|---|---|---|---|
| Femur `+15°` | foot pushes **DOWN**, body rises | foot up | **inverted** |
| Tibia `+15°` | leg **STRAIGHTENS**, foot reaches further out | knee folds, foot tucks in | **inverted** |

The tibia was independently confirmed a second way: the `+` tibia trim increases
`tibiaCmd` and visibly extends the leg, while `thetaT` is a *bend* angle where
larger means more folded.

**Fix applied.** `invertFemur = invertTibia = true`, mirroring about the neutral
pose so the standing pose cannot shift, paired with `Z_LIFT_SIGN = +1` in the
firmware and both Python tools. Verified in analysis:

| Case | femurCmd | tibiaCmd | Result |
|---|---|---|---|
| Rest, before **and** after | 90.00 | 115.00 | standing pose unchanged ✅ |
| Swing, before | 53.53 | 86.05 | foot up |
| Swing, after | 49.75 | 91.44 | foot up — direction preserved ✅ |
| Press `U`, before | 83.76 | 110.62 | body **down** ❌ |
| Press `U`, after | 96.24 | 119.38 | body **up** ✅ |

**Side effect, and it is not small.** The old mirrored geometry did not just
reverse direction, it distorted the swing path. Forward kinematics on the actual
physical joint angles:

| | Foot lift | Foot radius during swing |
|---|---|---|
| Before | **18.3 mm** of the commanded 30 mm | drifts inward to 127.6 mm |
| After | **30.0 mm**, the true commanded value | stays at 140.0 mm |

So the corrected swing is a visibly larger motion with 64% more ground clearance
and no inward drag. This is an improvement, but it is a **behaviour change** —
the first walk on this firmware is a new test, not a repeat of a known-good one.

### Outstanding after this fix ⬜

Nothing below has been run on the robot yet. Do them in order, chassis supported
and feet clear until step 3 passes.

| # | Check | Expected | Result |
|---|---|---|---|
| 1 | Mode `1` stance | body height looks unchanged | |
| 2 | Press `U` | body now goes **UP** | |
| 3 | Mode `7` swing test | foot still **lifts**, ~30 mm | |
| 4 | Mode `3` level test | levelling still corrects the right way | |

Step 4 is the real risk. IMU levelling adds its `dZ` to the same `footZ`, so its
direction may have been relying on the inverted convention. It was deliberately
**not** pre-flipped — that gets observed, not guessed.

---

### HC-05 bluetooth ⬜ PARKED 2026-08-01 — not a blocker

Wireless is a convenience; USB control works fine and walking does not depend on
it. Everything below is recorded so none of it has to be re-derived. The one
test that would settle it is a phone (Android only — iOS cannot do Bluetooth
Classic SPP): pair, send `D`, see whether the robot answers.

Commands sent from the Mac over bluetooth never reach the Teensy. Firmware
support is in and correct; this is below that level.

**Proven good, by measurement:**

| Check | Result |
|---|---|
| Teensy + firmware over USB | works, all session |
| `TXD` wire lands on Teensy pin 0 | **yes** — pin 0 reads driven-high against an internal pulldown, which is an idle serial line. Nothing else on the board explains it |
| Shared ground | yes |
| macOS reports HC-05 | **Connected** |
| Module LED | slow double blink = connected, data mode (rules out AT mode) |
| Port control lines `CD`/`DSR`/`CTS` | all asserted |
| `out_waiting` after write | 0 — macOS accepted and flushed the bytes |

**Proven not the cause:**

- Wrong UART — all five serial ports listened, zero bytes.
- Wrong baud — 9600/19200/38400/57600/115200 all swept, zero bytes.
- Pin 0 never registered a single transition while 13,248 bytes were sent.
- **Stuck macOS RFCOMM state.** This is a documented macOS bug matching the
  symptoms exactly, and the documented fix is to restart the bluetooth daemon.
  Tried: `sudo pkill bluetoothd` (pid confirmed changed 392 → 68430). **No
  change.** Toggling bluetooth off/on does not restart the daemon, so it cannot
  clear the state — pid stayed 392 through a toggle.
- `/dev/tty.*` vs `/dev/cu.*` — both silent.

**Still open:**

1. The module is connected but not forwarding SPP data to its UART output.
2. macOS never truly establishes the serial data channel despite reporting
   Connected. (It classifies the module oddly — `Services: 0x802000 < Braille
   ACL >` — probably a red herring from the HC-05's default device class.)
3. Teensy pin 0 input damaged. Less likely: it senses the idle-high line
   correctly against a pulldown.

**Next test — needs no rewiring:** connect to the HC-05 from a phone with any
bluetooth serial terminal app and send characters. If the robot answers the
phone, the module and wiring are fine and this is purely a macOS problem. If it
does not, the module is at fault. Nothing else separates those two.

Checking the module's own config (`AT+ROLE?`, `AT+UART?`) would settle it too —
a module left in master role would behave like this — but HC-05 AT mode is only
reachable over its UART pins, which are not accessible here.

Result: ______________________  Date: __________

### Flashing became unreliable ⚠️ CURRENT BLOCKER 2026-08-01

Large writes fail partway through; small ones always succeed.

| sketch | hex size | result |
|---|---|---|
| Pin Activity Scan | 66 KB | flashed first time, every time |
| Control firmware | 222 KB | **failed 6 of 8 attempts**, `error writing to Teensy` |

The failure point **varies** (17–31 blocks), which rules out a corrupt hex — a
bad image would fail at the same byte every time. A varying failure point during
a longer transfer is a marginal physical link.

**Ruled out:** battery (measured 4.14 V/cell, essentially full).

**Remaining suspects:**
1. USB cable, or the Teensy's micro-USB connector — it has been plugged and
   unplugged many times, and that connector is fragile.
2. The `VIN` solder joint. Since the VUSB trace is cut, `VIN` is load-bearing:
   a marginal joint can pass enough current to enumerate over USB but brown out
   during a sustained flash write. Same varying-failure signature.

**To fix:** try a different USB cable, plugged directly into the Mac (no hub or
dock). If that fails, measure the Teensy's `3.3V` pin during a flash — a dip
below ~3.2 V points at the `VIN` joint rather than the cable.

The board currently has the **Pin Activity Scan** on it, not the control
firmware. Reflash with `pio run -t upload` once the link is reliable.

## Outstanding — not yet verified

### Servo power gating ⬜ NEEDS VISUAL CONFIRMATION

Boot used to drive all 18 servos to 90° and hold them **indefinitely**; a joint
whose horn is splined slightly off then stalled against its hard stop for as
long as the robot had power. Suspected cause of the repeated coxa burnouts.

Now: boots with both PCA9685s asleep and every channel at zero pulse, energizes
only on an explicit mode command, and de-energizes when the leg-ID and joint
tests finish.

**To confirm:** power on and watch that nothing twitches or hums until you press
a mode key.

Result: ______________________  Date: __________

### Step 3 — Per-servo calibration ⬜ NOT STARTED

All 18 servos currently share one 500–2400 µs map and 20–160° limits.
`invertCoxa` is `false` on every leg despite the docs claiming left-coxa
compensation is done. Fill this in with `pio run -e diag_servo -t upload` and
the firmware's `4` (leg ID) and `5` (joint test) modes, body supported.

| Leg | Joint | PCA | Ch | Measured centre (µs) | +ve direction | Min safe | Max safe | Notes |
|---|---|---|---|---|---|---|---|---|
| LF | coxa | 0x41 | 8 | | | | | |
| LF | femur | 0x41 | 9 | | | | | |
| LF | tibia | 0x41 | 10 | | | | | |
| LM | coxa | 0x41 | 4 | | | | | |
| LM | femur | 0x41 | 5 | | | | | |
| LM | tibia | 0x41 | 6 | | | | | |
| LR | coxa | 0x41 | 0 | | | | | |
| LR | femur | 0x41 | 1 | | | | | |
| LR | tibia | 0x41 | 2 | | | | | |
| RF | coxa | 0x40 | 0 | | | | | femur/tibia swapped in wiring |
| RF | femur | 0x40 | 2 | | | | | |
| RF | tibia | 0x40 | 1 | | | | | |
| RM | coxa | 0x40 | 6 | | | | | |
| RM | femur | 0x40 | 4 | | | | | |
| RM | tibia | 0x40 | 5 | | | | | |
| RR | coxa | 0x40 | 8 | | | | | |
| RR | femur | 0x40 | 9 | | | | | |
| RR | tibia | 0x40 | 10 | | | | | |

### Step 4 — Swing direction 🟡 PARTLY CONFIRMED 2026-08-08

Superseded by the bench session below. The root cause was **not** `Z_LIFT_SIGN`:
the femur and tibia servos ran backwards relative to `computeIK()`, so a
downward target produced a physical lift and two errors cancelled.
`invertFemur`/`invertTibia` now correct this in `writeLeg()`, and
`Z_LIFT_SIGN = +1` in the firmware and both Python tools.

**Body-height direction confirmed on the robot 2026-08-08** — see
`## 2026-08-08 — bench session` below. **Swing lift (mode `7`) still unrun.**

To finish it: `pio device monitor`, press `7`, pick a leg, press `y`, watch the
foot for twelve seconds. If it presses down, do **not** flip `Z_LIFT_SIGN` back
on its own — that recreates the old cancelling-errors bug. Recheck
`invertFemur`/`invertTibia` instead.

Result: ______________________  Date: __________

### Step 5 — Mass, centre of mass, current 🟡 MASS CONFIRMED 2026-08-08

**Total mass re-weighed on this robot 2026-08-08 and the ~1.34 kg figure holds.**
It is no longer inherited. The MuJoCo model's mass budget (798 g body incl.
battery and the six body-mounted coxa servos, 90.4 g per leg — see
`hexapod_context.md`) can now be treated as matching the real robot at the total
level. The per-component split is still unverified; only the total was weighed.

This closes handoff §8, which listed mass as the uncertainty that scaled every
other number. The torque conclusions below now rest on a measured mass:

| Gait | Fewest feet down | Femur torque | % of MG90S stall |
|---|---|---|---|
| Tripod (current) | 3, for 40% of cycle | 0.351 N·m | **162% — cannot hold** |
| Wave, 5 down | 5 | 0.210 N·m | 97% |
| Standing, 6 down | 6 | 0.175 N·m | 81% |

**The robot can stand but cannot hold a tripod.** With the mass measured, this is
a physical limit, not a modelling artifact.

Centre of mass, current draw and rail voltage under load remain unmeasured.

| Measurement | Value | Date |
|---|---|---|
| Total robot mass | | |
| Centre of mass (X from body centre) | | |
| Centre of mass (Y from body centre) | | |
| Servo rail voltage, idle | | |
| Servo rail voltage, under load | | |
| Peak current, all legs moving | | |
| Steady current, walking | | |
| Battery pack voltage, loaded | | |

### Step 6–7 — Stance, leveling, walking ⬜ BLOCKED on step 4

Verify IMU zero, axis signs and correction direction before trusting the
leveling. The governor scales speed above 5° tilt, zero by 12°, panic hold at
16° — none of those numbers are validated.

### Step 8 — ToF characterisation ⬜ NOT STARTED

Sensors now work, but no reading has been checked against a known distance.
Record raw distance, range status, timeout flag and time since last update
against measured targets. Characterise the wide-angle outer sensors near walls:
projecting their slanted range onto the forward axis can produce conservative
stops.

| Target distance | T1 | T2 | T3 | T4 | Notes |
|---|---|---|---|---|---|
| 100 mm | | | | | |
| 200 mm | | | | | |
| 400 mm | | | | | |
| 800 mm | | | | | |
| 1500 mm | | | | | |

### Step 9 — Avoidance ⬜ BLOCKED

Auto mode still treats a dead or frozen sensor as open space — there is no
age limit on the last good reading. Do not enable autonomous movement until
that fails safe.

---

## 2026-08-08 — coxa servo burnouts while stationary ⚠️ UNDIAGNOSED

**Reported observation (not yet instrumented):** multiple coxa servos have burned
out, and the burnouts happened **mostly while the robot was sitting still**, not
while walking. Servos were audibly **buzzing at rest**. This is why the firmware
now boots with all servos de-energised (`deenergizeAllServos()` in `setup()`).

**What the physics model rules OUT.** With the real ~1.34 kg mass model, holding
the rest pose needs, per leg:

| Joint | Static demand, six legs down | In a three-leg tripod |
|---|---|---|
| Coxa | **~0 N·m** | **~0 N·m** |
| Femur | 0.175 N·m (81% of stall) | 0.351 N·m (162% of stall) |
| Tibia | 0.111 N·m (51% of stall) | 0.221 N·m (102% of stall) |

MG90S stall at 6 V ≈ 0.216 N·m. The coxa axis is **vertical**, so a vertical
foot load produces essentially no moment about it. MuJoCo agrees — measured coxa
demand at rest was `0.0000 N·m`.

**So gravity cannot explain a coxa burning out while standing still.** The
overloaded joints under weight are the femur and tibia, not the coxa. The coxa
failure is something else. Nothing in the firmware commands coxa motion while
stationary either (`computeIK` sets coxa from `atan2(Y, X)`, which IMU levelling
does not touch — levelling only shifts Z).

**Candidate causes, none confirmed. Investigate in this order:**

1. **Servo commanded outside its mechanical range → dead stall.** All 18 servos
   share one `500–2400 µs` / `20–160°` map with no per-servo calibration, and
   `invertCoxa` is `false` on every leg despite the documented left-side
   mounting reversal. A coxa told to hold an angle its horn physically cannot
   reach pushes against a hard stop forever: full stall current, no movement,
   and it cooks. This fits "burns out while sitting still" best.
2. **Splined horn mounted a tooth or two off**, same failure as (1) but
   per-servo and random across legs.
3. **Servo hunting on a sagging 6.2 V UBEC rail.** Buzzing is the classic
   signature — rail droops, the servo's internal feedback shifts, it oscillates
   around the setpoint drawing near-stall current each cycle, which droops the
   rail further.

**Measurements needed to tell these apart** (none taken yet):
- Servo rail voltage at idle vs. with legs loaded.
- Per-leg current draw standing still — a stalled MG90S pulls roughly an amp;
  six of them would be plainly visible on a bench supply.
- For each coxa individually: command 90°, then sweep slowly, and record the
  angles at which it audibly loads up or stops moving. That maps the real
  mechanical range against the assumed `20–160°`.

Until this is understood, **do not leave the servos energised unattended.**

Date investigated: __________  Result: ______________________

---

## 2026-08-08 — bench session: joint-direction fix confirmed ✅ PARTIAL PASS

First hardware run of the corrected `invertFemur`/`invertTibia` firmware.

**Flashed successfully.** `pio run` compiles clean (59,920 B flash, 1.9 MB free).
Board enumerated at `/dev/cu.usbmodem185625501` and answered `p` with
`cmd X:0.00 Y:0.00 W:0.00`, confirming motion defaults to zero at boot.

Note on flashing: bare `pio run -t upload` fails instantly with `Error -1`
because `upload_protocol = teensy-gui` wants the Teensy Loader app.
`pio run -t upload --upload-port /dev/cu.usbmodem185625501` works. This is a
*different* failure from the 2026-08-01 "fails partway through" problem, which
did not reappear in this session.

### Stance pose unchanged ✅ PASS

Pressed `1`. Rest pose is visually identical to before the fix, as predicted —
the inversion mirrors each joint about its own neutral, and every deviation is
zero at rest (`alphaNeutral`/`fNeutral`/`tNeutral` come from IK at the rest pose),
so femur commands 90.0° and tibia 115.0° with the flags on or off.

### Body-height direction ✅ PASS — this was the original bug

Pressed `u`: **the body rises.** Before the fix `u` made it go *down*, which is
what exposed the reversed joints in the first place. `j` lowers it.

### Coordinated two-link motion ✅ PASS — unplanned, and the better evidence

While driving body height up and down, the **tibia now tracks the femur** so the
foot holds its position instead of staying stagnant while the femur swings.

This matters more than the direction check. `computeIK()` always *commanded* the
foot to hold its X/Y radius; before the fix the physical leg did not follow that
solution because both joints were mirrored, so the foot wandered. The foot now
staying put while the leg articulates means the physical leg is tracking the IK
solution. It is the same error that was dragging the swing foot 12.4 mm inward
on every step, observed directly on the body-height path.

### Swing lift, mode `7`, all six legs ✅ PASS — direction only

Ran mode `7` on legs 0–5. **Every leg lifts.** No leg pressed down. Motion
looked the same height on all six, which is the expected result of applying
`invertFemur`/`invertTibia` uniformly across all legs — it rules out a per-leg
direction inconsistency.

**Lift magnitude was not measured.** Direction is confirmed; the predicted
30.0 mm (up from 18.3 mm before the fix) is still unverified on hardware. The
`footZ` range mode `7` prints at the end is the *commanded* height, not a
measurement, so it cannot substitute for a ruler.

**Step 4 direction question is closed.** Firmware, both simulations, the docs and
the robot now agree.

### IMU levelling sign, mode `3` ✅ PASS

Stance held. Tilted nose-down: **front legs extend, rear legs lift.** That is the
correct antisymmetric response, so levelling was *not* relying on the old
inverted convention and needs no sign change.

**Observed:** the rear lift looks smaller than the front extension. Checked
against the geometry — the *commanded* motion is symmetric.
`bodyX = BODY_RADIUS * cos(mount)`, and `cos(±30°) = +0.866` against
`cos(±150°) = −0.866`, so front and rear receive equal and opposite `dZ`, capped
at `LEVEL_MAX_DZ_MM = 15`.

The **joint travel** is genuinely asymmetric, which is what the eye picks up.
For the same 15 mm of foot movement at the rest pose:

| | femur | tibia |
|---|---|---|
| Extend (front, Z −75→−90) | 8.03° | 13.61° |
| Retract (rear, Z −75→−60) | 6.93° | 12.35° |

The retract side rotates about **14% less** for the same Cartesian displacement,
because the two-link chain is nonlinear about the rest pose. Watching the legs
rather than the feet, the rear does visibly less work. No clamping is involved —
all four commands sit well inside the 20–160° servo map.

**Levelling quality is a separate open item**, flagged by the operator during the
test. The knobs are `IMU_DEADBAND_DEG = 2.0`, `LEVEL_GAIN_STANCE = 0.4` and
`LEVEL_MAX_DZ_MM = 15.0`. Tuning them is not worth doing before the mass is
measured, since gain interacts with how much the legs actually deflect under load.

### Mass ✅ CONFIRMED

Re-weighed. The ~1.34 kg figure is correct — see step 5 above. Total only; the
per-component budget was not itemised.

### Note on a mid-session upload failure — cable, not a fault

One upload failed with "Please press the PROGRAM MODE BUTTON" and
`/dev/cu.usbmodem185625501` was gone. **The board had simply been unplugged**,
confirmed by the operator; it enumerated again once replugged and the next
upload succeeded first time. This was NOT the 2026-08-01 marginal-link blocker.

**That blocker did not reappear at any point in this session.** Three uploads
were attempted with the board actually connected and all three succeeded on the
first try. That is not proof it is fixed — it was intermittent before — but it
is the first session since 2026-08-01 with no flashing trouble.

### Wave gait flashed and running ✅

Firmware with the selectable gait is **on the board** (61,264 B). Confirmed by
querying it over serial — the robot reports:

```
GAIT: WAVE (5 feet down)
  stance frac 0.85   period 6500 ms
  foot radius 130 mm   lift 20 mm   stride 65 mm
  lift order LR RR LM RM LF RF (alternating sides)
  femur 85% of stall, 178 deg/s -- inside every limit
```

**Not yet stood on or walked.** Selecting the gait only sets parameters; no
servo has moved under it.

### Session verdict

**All three planned tests passed.** The joint-direction fix is confirmed on the
robot, IMU levelling needs no sign change, and the mass is measured. The tripod
gait is now known to be physically out of reach at 162% of stall.

### Not run in this session ⬜

- **Swing lift magnitude.** Ruler against one foot during mode `7`; expect
  ~30 mm peak above rest.
- **Mass.** Still the inherited 1.34 kg, never weighed on this robot.
- **Walking.** First walk on this firmware is a new test, not a repeat.

Runbook for the remainder: `BENCH_2026-08-08.md`.

---

## Known-good commands

```
pio run -t upload              the real firmware
pio run -e diag_i2c   -t upload  I2C bus scan (servo power OFF)
pio run -e diag_tofinit -t upload  ToF init: bus speed / IMU interaction
pio run -e diag_servo -t upload  raw PCA9685 channel test
pio run -e diag_imu   -t upload  BNO085
pio run -e diag_tof   -t upload  range sensors
pio run -e diag_bt    -t upload  HC-05 bluetooth
python3 hexapod_gui.py           control panel (USB or bluetooth)
python3 check_parity.py          firmware vs simulations
```
