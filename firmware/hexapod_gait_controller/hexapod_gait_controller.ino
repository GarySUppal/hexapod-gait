// HEXAPOD GAIT CONTROLLER v2.0
// Teensy 4.0 + Dual PCA9685 + BNO085 IMU + 4x VL53L1X ToF

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include <VL53L1X.h>

// RAD_TO_DEG and DEG_TO_RAD already defined by Teensy


Adafruit_PWMServoDriver pcaRight = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pcaLeft  = Adafruit_PWMServoDriver(0x41);

BNO08x imu;
bool imuOK = false;
float imuPitch = 0.0;  // degrees (raw)
float imuRoll = 0.0;   // degrees (raw)
float imuPitchFilt = 0.0;  // degrees (filtered)
float imuRollFilt = 0.0;   // degrees (filtered)
bool imuFiltInit = false;
// Timestamp of the last rotation-vector update. The filtered tilt values hold
// their last reading forever if the IMU stops reporting, and 0.0 at boot reads
// as "perfectly level" -- so freshness must be checked, not just imuOK.
unsigned long imuLastUpdateMs = 0;
const unsigned long IMU_STALE_MS = 250;  // ~5x the 20ms report interval

// ==================== ToF SENSOR CONFIGURATION ====================
// Physical mapping (left-to-right): T4(outer-L), T3(inner-L), T1(inner-R), T2(outer-R)
// Aim angles from +X forward: T4=+56.74°, T3=+19.07°, T1=-19.07°, T2=-56.74°
// XSHUT pins for address sequencing
const uint8_t TOF_XSHUT[4] = {2, 3, 4, 5};  // T1, T2, T3, T4
const uint8_t TOF_ADDR[4] = {0x30, 0x31, 0x32, 0x33};  // Assigned addresses

VL53L1X tof[4];
bool tofOK[4] = {false, false, false, false};

// ToF filtering: median-of-5 + IIR
uint16_t tofRawBuf[4][5];  // Circular buffer for median (window=5)
uint8_t tofBufIdx[4] = {0, 0, 0, 0};
float tofRaw[4] = {0, 0, 0, 0};   // Latest raw reading (mm)
float tofFilt[4] = {0, 0, 0, 0};  // Filtered reading (mm)
const float TOF_IIR_ALPHA = 0.2;  // IIR smoothing factor
unsigned long tofReadCount[4] = {0, 0, 0, 0};  // Count of successful reads
bool tofFilterSeeded[4] = {false, false, false, false};
unsigned long tofLastValidMs[4] = {0, 0, 0, 0};
unsigned long tofDecisionReadCount[4] = {0, 0, 0, 0};
uint8_t tofRangeStatus[4] = {255, 255, 255, 255};
bool tofDecisionFrameReady = false;
unsigned long tofDecisionGeneration = 0;
const unsigned long TOF_STALE_MS = 200;  // roughly six 33 ms measurements

// ToF behavior parameters
const float D_STOP = 220.0;   // Full stop distance (mm)
const float D_SLOW = 350.0;   // Start braking distance (mm)
const float D_CLEAR = 320.0;  // Hysteresis clear distance (mm)
const float K_W = 0.6;        // Yaw avoidance gain
const float K_Y = 0.4;        // Strafe avoidance gain
const float SIDE_DEADBAND = 0.05;  // Deadband on side before applying avoidance
const int PERSIST_FRAMES = 3;      // Frames single sensor must persist to trigger stop

// Stop latch state
bool stopLatched = false;
uint8_t sensorStopCount[4] = {0, 0, 0, 0};
int stopClearFrameCount = 0;
bool obstacleConfirmed = false;
bool pathClearConfirmed = false;

// Safe commands (after ToF modification)
float cmdXsafe = 0.0;
float cmdYsafe = 0.0;
float cmdWsafe = 0.0;

// ToF debug - bounded capture only
unsigned long tofDebugEndTime = 0;
int tofDebugLineCount = 0;

// IMU leveling tuning constants
const float IMU_LPF_TAU_SEC = 0.15;     // Low-pass filter time constant (smoother)
const float IMU_DEADBAND_DEG = 2.0;     // Ignore small tilts
const float LEVEL_GAIN_STANCE = 0.4;    // Slightly reduced for smoother response
const float LEVEL_GAIN_SWING = 0.1;     // Reduced response during swing
const float LEVEL_MAX_DZ_MM = 15.0;     // Reduced max adjustment

const float BODY_RADIUS = 92.58;  // mm from center to coxa pivot

#define SERVO_FREQ 50
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2400

// Channel mappings: {coxa, femur, tibia}
// Left side: 0x41 (pcaLeft)
const uint8_t CH_LR[3] = {0, 1, 2};     // coxa=0, femur=1, tibia=2
const uint8_t CH_LM[3] = {4, 5, 6};     // coxa=4, femur=5, tibia=6
const uint8_t CH_LF[3] = {8, 9, 10};    // coxa=8, femur=9, tibia=10
// Right side: 0x40 (pcaRight) - RF/RR swapped in physical wiring
const uint8_t CH_RF[3] = {0, 2, 1};     // physical front-right uses ch 0-2, F/T swapped
const uint8_t CH_RM[3] = {6, 4, 5};     // coxa=6, femur=4, tibia=5
const uint8_t CH_RR[3] = {8, 9, 10};    // physical rear-right uses ch 8-10

#define J_COXA  0
#define J_FEMUR 1
#define J_TIBIA 2

const float L_COXA  = 60.0;
const float L_FEMUR = 45.5;
const float L_TIBIA = 120.68;
const float DEFAULT_TIBIA_TRIM = 25.0;

// Bound for the +/- trim keys. writeServo() already clamps the PWM to the
// 20-160 safe range, so an unbounded trim could not damage a servo -- but it
// could accumulate silently past saturation, so the operator sees the printed
// trim keep climbing while the leg has stopped moving. Clamp the stored value.
const float TRIM_TIBIA_LIMIT = 45.0;

// CALIBRATION radius, not the gait's foot radius. This is the pose that maps to
// a 90 degree command on every servo: writeLeg() sends 90 + (theta - neutral),
// and the neutrals are computed by IK at (REST_Y_MAG, 0, REST_Z) once at boot.
//
// It must NOT track the active gait. If the neutral moved with restRadius, then
// commanding a 130 mm foot radius would still come out as 90 degrees on every
// servo -- the bookkeeping would change and the legs would not actually move.
// The robot would believe its feet were tucked in while they stayed at 140 mm,
// and every torque figure derived from the moment arm would be fiction.
//
// Change this only if the physical build changes and the servo horns are
// re-centred to match.
const float REST_Y_MAG = 140.0;
// Foot height RELATIVE TO THE COXA PIVOT, so the sign reads backwards at first
// glance: MORE negative means the foot reaches further below the body, which
// lifts the body HIGHER off the ground. Adjustable at runtime with U/J.
float REST_Z = -75.0;

// Broad U/J travel for supported stance setup only. Static IK remains inside
// the mathematical reach annulus here, but this entire range is NOT approved
// for walking: stride, front-leg lift and leveling consume additional joint
// travel. WALK/AUTO use the smaller admission band below. Widen neither range
// without measured clearance, current and temperature checks.
// These two labels describe the CORRECTED joint directions (invertFemur /
// invertTibia, 2026-08-08). Before that fix the robot did the opposite of what
// they say: 'u' folded the legs and dropped the body. The travel limits
// themselves were verified on the robot and are unchanged; only which end is
// "highest" was wrong. Re-observe once after flashing the fix.
const float REST_Z_MIN = -110.0;  // most negative = legs most extended = highest body
const float REST_Z_MAX = -55.0;   // least negative = legs most folded = lowest body
const float REST_Z_STEP = 1.0;    // small supported adjustment; avoids 5 mm joint jumps

const float STEP_LENGTH = 65.0;  // Reduced to prevent front feet getting trapped
// The old 1.5 multiplier demanded a 17.9 degree front-femur command during
// ordinary forward walking after the joint-direction correction, below the
// 20 degree guard. 1.2 retains extra toe clearance while keeping the complete
// commanded-direction sweep inside the shared guard.
const float FRONT_STEP_HEIGHT_MULT = 1.2;

// ---------------------------------------------------------------------------
// GAIT CONFIGURATIONS
//
// Robot mass MEASURED 2026-08-08: 1.34 kg. MG90S stall 0.216 N.m at 6 V. The
// femur carries the load through a moment arm equal to the horizontal
// pivot-to-foot distance, (foot radius - L_COXA), so pulling the feet IN is the
// cheapest way to buy torque margin -- it costs nothing but stride width.
//
//   gait    feet down          femur torque   % stall   peak femur rate
//   wave    5, always          0.184 N.m        85%      178 deg/s
//   tripod  3, for 40% cycle   0.351 N.m       162%      385 deg/s
//                                                        (cap is 220 deg/s)
//
// TRIPOD IS PHYSICALLY OUT OF REACH ON THIS ROBOT. It asks the femur for 62%
// more torque than the servo can produce, and asks for 75% more rate than
// applySlew() will pass -- so the foot never tracks its commanded path either.
// Its tibia is over budget too (304 deg/s against a 260 cap). Neither is a
// tuning problem; both are consequences of standing on three feet at 1.34 kg.
//
// Wave is therefore the boot default. Tripod is retained but gated behind a
// confirmation, because this robot has already lost coxa servos and a stalled
// MG90S draws roughly an amp while it cooks.
//
// Rates verified by finite-differencing the IK femur angle through a full cycle
// for all six legs, using the real body->leg transform (the stride is rotated
// into the leg frame, so a leg only sees stride * cos(mount) radially).
// ---------------------------------------------------------------------------
enum GaitType { GAIT_WAVE, GAIT_TRIPOD };

// -- wave: exactly one leg swings at a time, five always planted --
// STANCE_FRAC is 0.85 and NOT 5/6 (0.8333) on purpose. At exactly 5/6 one foot
// lands the same instant the next lifts: zero handover margin, and floating
// point alone drops it to four feet down. 0.85 leaves a 1.7% all-six-down
// window between each swing.
const float WAVE_STANCE_FRAC = 0.85;
const float WAVE_STEP_HEIGHT = 20.0;
const float WAVE_REST_R      = 130.0;   // feet tucked in: 70 mm moment arm
const unsigned long WAVE_PERIOD_MS = 6500;

// -- tripod: legacy, gated, cannot be held at this mass --
const float TRIPOD_STANCE_FRAC = 0.75;
const float TRIPOD_STEP_HEIGHT = 30.0;
const float TRIPOD_REST_R      = 140.0;
const unsigned long TRIPOD_PERIOD_MS = 2200;

// Phase offsets, indexed to legs[]: LF LM LR RF RM RR.
// A LARGER offset swings EARLIER (localPhase = globalPhase + offset, and swing
// runs while localPhase < swingFrac).
const float TRIPOD_PHASE[6] = { 0.05, 0.5, 0.0, 0.55, 0.0, 0.5 };

// Wave lift order is LR, RR, LM, RM, LF, RF -- ALTERNATING SIDES.
// The k-th leg to lift gets offset (6-k)/6, so LR leads at 0.0.
//
// Measured support margins, centre of mass at the body origin, feet at 130 mm:
//   all six down, no stride ......... 112.6 mm  (the hexagon's inradius)
//   one foot up,  no stride .......... 65.0 mm  (hard geometric ceiling)
//   this order, through a full cycle .. 52.9 mm
//   up-one-side-down-the-other ....... 58.0 mm
//
// Note the ordering costs about 5 mm of static margin rather than saving any:
// with only one foot ever airborne, WHICH foot is up dominates, and the order
// only redistributes where the planted feet sit in their stance sweep.
// Alternating is kept anyway for a reason this static model cannot see -- three
// consecutive lifts on one side let the body roll progressively that way under
// servo compliance, and alternating cancels that between steps.
//
// (An earlier analysis claimed 0.0 mm for same-side and ~100 mm for
// alternating. Neither is reachable: 65.0 mm is the ceiling for any one-leg-up
// gait at this foot radius. Re-derived 2026-08-08.)
const float WAVE_PHASE[6]   = { 0.333333, 0.666667, 0.0, 0.166667, 0.5, 0.833333 };

// Active gait parameters. Mutable: applyGait() rewrites them.
GaitType gaitType   = GAIT_WAVE;
float STANCE_FRAC   = WAVE_STANCE_FRAC;
float STEP_HEIGHT   = WAVE_STEP_HEIGHT;
float restRadius    = WAVE_REST_R;
unsigned long GAIT_PERIOD_MS = WAVE_PERIOD_MS;
// +1.0 = the swing foot lifts UP off the ground, which is what walking needs.
//
// This was -1.0 for most of the project's life and the robot still walked,
// which caused years of confusion. The reason: the femur and tibia servos ran
// backwards relative to computeIK(), so a "downward" target came out as
// physical lift. Two errors cancelled. invertFemur/invertTibia now correct the
// joint directions, so this sign finally means what it says. The two changes
// MUST move together -- flipping either one alone drives the swing foot into
// the ground. See writeLeg() and HARDWARE_LOG.md 2026-08-08.
const float Z_LIFT_SIGN = +1.0;

// The broad U/J range remains available for supported stance tests. Walking is
// admitted only in this smaller band, checked with the real joint inversions,
// tibia trim, front-leg lift and worst normal-operation leveling correction.
const float WALK_REST_Z_MIN = -77.0;
const float WALK_REST_Z_MAX = -73.0;

// Robot operating modes
enum RobotMode { MODE_OFF, MODE_STANCE, MODE_WALK, MODE_AUTO };
RobotMode robotMode = MODE_OFF;

// Auto mode state machine
enum AutoState { AUTO_CRUISE, AUTO_AVOID };
AutoState autoState = AUTO_CRUISE;

// Auto mode constants
const float AUTO_FWD = 0.60;        // Forward command magnitude
const float AUTO_TURN = 0.60;       // Yaw command during avoid
const float AUTO_STRAFE = 0.0;      // Strafe during avoid (0 initially)
const unsigned long AVOID_MS = 800; // Duration of avoid maneuver
const int CLEAR_FRAMES = 5;         // Frames of clear before resuming cruise

// Auto mode state
unsigned long avoidStartMs = 0;
unsigned long lastAvoidEndMs = 0;   // Tracks when last avoid finished (for min cruise time)
int avoidDir = 1;                   // +1 = turn left, -1 = turn right
int clearFrameCount = 0;
float lastSide = 0.0;               // Store side for avoid direction
float lastD1fwd = 999.0;            // Nearest projected obstacle distance
float lastD2fwd = 999.0;            // Second-nearest, retained for diagnostics

// IMU Stability Governor constants
const float T_OK = 5.0;         // Tilt below this = full speed (deg)
const float T_MAX = 12.0;       // Tilt above this = zero speed (deg)
const float T_PANIC = 16.0;     // Tilt above this = panic hold (deg)
const unsigned long PANIC_HOLD_MS = 600;
// Speed cap when tilt data is unavailable. Without the IMU there is nothing
// watching for a tip-over, so manual modes are held to a slow supervised crawl
// and autonomous mode is stopped outright (see applyGovernor).
const float GOV_SCALE_NO_IMU = 0.35;

// Governor state
float govScale = 1.0;           // Current governor scale [0..1]
bool panicHold = false;
unsigned long panicHoldEnd = 0;

// Governed commands (after governor, before ToF)
float cmdX_g = 0.0;
float cmdY_g = 0.0;
float cmdW_g = 0.0;

// Debug control - bounded capture only (no continuous mode)
const int DEBUG_MAX_LINES = 200;
const unsigned long DEBUG_WINDOW_MS = 5000;

// Planar motion commands [-1, +1]
// cmdX: forward +, back -
// cmdY: left +, right - (bodyY positive is left)
// cmdW: CCW +, CW - (yaw about +Z up)
float cmdX = 0.0;   // Default: stopped (was 1.0 — caused robot to walk on reset)
float cmdY = 0.0;
float cmdW = 0.0;
const float CMD_STEP = 0.2;  // Increment for serial control

// Executed commands are rate-limited in Cartesian command space. Joint slew
// limiting alone cannot stop a planted-foot target jumping when velocity or
// obstacle braking changes abruptly.
float cmdXexec = 0.0;
float cmdYexec = 0.0;
float cmdWexec = 0.0;
float gaitBlend = 0.0;  // 0 = six-foot rest pose, 1 = full swing height
const float CMD_RAMP_RATE_PER_SEC = 1.0;
const float CMD_STOP_RATE_PER_SEC = 3.0;
const float GAIT_BLEND_UP_PER_SEC = 0.5;   // two seconds to full gait
const float GAIT_BLEND_DOWN_PER_SEC = 1.5;
const float GAIT_BLEND_PANIC_PER_SEC = 4.0;
const float MOTION_EPS = 0.02;

// ==================== COMMAND-LINK WATCHDOG ====================
// A motion command stays active until another character arrives, so a yanked
// USB cable, a crashed control app, or a sleeping laptop used to leave the
// robot walking with nobody listening. AGENTS.md requires a manual controller
// to stop on stale commands or disconnect.
//
// The controller sends 'H' a few times a second. WALK and AUTO now require a
// fresh heartbeat before they can be entered; a plain serial monitor cannot
// provide command-loss protection and is intentionally limited to supported
// stance/diagnostic work.
//
// On timeout: zero the motion commands and fall back to STANCE. Deliberately
// NOT a de-energize -- cutting servo power mid-stride drops the body on the
// floor, which is worse than standing still.
const unsigned long LINK_TIMEOUT_MS = 500;
bool linkArmed = false;              // set by the first heartbeat
bool linkLost = false;               // latched until a heartbeat resumes
unsigned long lastHeartbeatMs = 0;
const float TURN_GAIN = 0.6; // Yaw contribution scale
const float TURN_SIGN = 1.0; // Flip if turning direction is reversed
const float CMD_X_SIGN = -1.0; // Flip X direction at command layer

// Forward declarations
float clamp1(float v);
void printCmds();
void applyGovernor();
void noteHeartbeat();   // defined with the watchdog, used by the input helpers
bool linkFresh();
void updateExecutedMotion();
bool walkHeightSafe();
void latchGaitFault(const char* reason);

const float SLEW_COXA  = 180.0;   // deg/s - gentler motion
const float SLEW_FEMUR = 220.0;
const float SLEW_TIBIA = 260.0;

enum LegPos { FRONT, MIDDLE, REAR };

struct Leg {
  bool isLeft;
  bool enabled;
  const uint8_t* ch;
  LegPos pos;
  float mountAngle;
  float mountCos, mountSin;  // Precomputed for body->leg transform
  float phaseOffset;
  float restX, restY, restZ;
  float bodyX, bodyY;  // Position of coxa pivot in body frame (for leveling)
  float alphaNeutral, fNeutral, tNeutral;
  float cmdCoxa, cmdFemur, cmdTibia;
  float trimCoxa, trimFemur, trimTibia;
  float stepHeightMult;
  bool invertCoxa;
  // Femur and tibia direction. Unlike invertCoxa, which mirrors about 180, these
  // mirror about the NEUTRAL pose, so a leg standing at rest does not move when
  // they are switched on -- only the direction of deviations reverses.
  // See the note above writeLeg() for why they exist.
  bool invertFemur, invertTibia;
  // Cleared whenever PCA output is turned off. The next normal leg update must
  // refresh all three channels even when the cached angles happen to match.
  bool outputsValid;
};

Leg legs[6];
bool gaitFaultLatched = false;

// ==================== WIRELESS LINK (HC-05 on Serial1) ====================
// Commands are accepted from USB and from the HC-05 radio equally. Console
// output goes to USB and is mirrored to the radio so a wireless controller sees
// the same log.
//
// The mirror DROPS characters instead of waiting for room. Serial1 runs at 9600
// baud -- about one byte per millisecond -- so a long diagnostic dump would
// otherwise stall the gait loop for seconds with the legs mid-stride. A
// truncated log line over the radio is cosmetic; a frozen control loop is not.
//
// Wireless makes the command-loss watchdog essential rather than nice to have:
// a radio dropout is far more likely than a yanked USB cable, and the robot
// must not keep walking when the link dies.
const long BT_BAUD = 9600;   // HC-05 factory default

class MirrorPrint : public Print {
public:
  size_t write(uint8_t c) override {
    Serial.write(c);
    if (Serial1.availableForWrite() > 0) Serial1.write(c);
    return 1;
  }
  size_t write(const uint8_t *buf, size_t n) override {
    Serial.write(buf, n);
    int room = Serial1.availableForWrite();
    if (room > 0) Serial1.write(buf, n < (size_t)room ? n : (size_t)room);
    return n;   // report success regardless: dropping radio bytes is deliberate
  }
};
MirrorPrint out;

// Command input from either link. USB wins when both have data pending, so a
// tethered operator can always talk over a misbehaving radio.
bool anyInputAvailable() {
  return Serial.available() || Serial1.available();
}

int readAnyInput() {
  if (Serial.available()) return Serial.read();
  if (Serial1.available()) return Serial1.read();
  return -1;
}

// ---- Operator input, heartbeat-filtered ----------------------------------
// A control app (hexapod_gui.py) sends 'H' every 150 ms to feed the command
// loss watchdog. The blocking diagnostic prompts used to call readAnyInput()
// directly, so they grabbed a heartbeat instead of the operator's keypress:
// mode 3 exited within 150 ms of starting, and modes 5 and 7 both reported an
// invalid leg and aborted. None of those tests could be run from the GUI at
// all. These helpers swallow heartbeats -- still feeding the watchdog, so a
// long prompt does not make the link look dead -- and surface only real keys.
//
// One byte of pushback is needed because readAnyInput() is destructive and
// there is no peek: deciding whether a key is a heartbeat means consuming it.
int pendingKey = -1;

bool operatorKeyWaiting() {
  if (pendingKey >= 0) return true;
  while (anyInputAvailable()) {
    int c = readAnyInput();
    if (c == 'H') { noteHeartbeat(); continue; }
    pendingKey = c;
    return true;
  }
  return false;
}

int takeOperatorKey() {
  while (!operatorKeyWaiting()) delay(10);
  int c = pendingKey;
  pendingKey = -1;
  return c;
}

void drainAnyInput() {
  pendingKey = -1;
  while (Serial.available()) Serial.read();
  while (Serial1.available()) Serial1.read();
}

// Blocking actuator diagnostics remain interruptible. Any real operator key
// aborts immediately; heartbeats are consumed without ending the test.
bool diagnosticWait(unsigned long durationMs) {
  unsigned long beginMs = millis();
  while (millis() - beginMs < durationMs) {
    if (linkArmed && !linkLost &&
        millis() - lastHeartbeatMs > LINK_TIMEOUT_MS) {
      linkLost = true;
      out.println("TEST ABORTED - controller heartbeat lost; removing servo power");
      return false;
    }
    if (operatorKeyWaiting()) {
      takeOperatorKey();
      out.println("TEST ABORTED - removing servo power");
      return false;
    }
    delay(5);
  }
  return true;
}

unsigned long startTime;
unsigned long lastTime;
float dtSec;
bool motionEnabled = false;

float smooth5(float t) {
  t = constrain(t, 0.0, 1.0);
  return t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
}

float clamp1(float v) {
  return constrain(v, -1.0, 1.0);
}

float lpfUpdate(float raw, float filt, float tau, float dt) {
  // First-order low-pass filter
  float alpha = dt / (tau + dt);
  return filt + alpha * (raw - filt);
}

// True only when the IMU has delivered a rotation vector recently enough to
// trust. A disconnected or frozen IMU leaves the filtered tilt frozen too, and
// a frozen 0.0 is indistinguishable from level ground unless age is checked.
bool imuFresh() {
  return imuOK && imuFiltInit && (millis() - imuLastUpdateMs) < IMU_STALE_MS;
}

float applyDeadband(float val, float deadband) {
  if (fabs(val) < deadband) return 0.0;
  return (val > 0) ? (val - deadband) : (val + deadband);
}

float normalizePhase(float phase) {
  phase = fmod(phase, 1.0);
  if (phase < 0.0) phase += 1.0;
  if (phase >= 1.0) phase = 0.0;
  return phase;
}

// ==================== ToF FUNCTIONS ====================

uint16_t medianOf5(uint16_t a, uint16_t b, uint16_t c, uint16_t d, uint16_t e) {
  uint16_t arr[5] = {a, b, c, d, e};
  for (int i = 1; i < 5; i++) {
    uint16_t key = arr[i]; int j = i - 1;
    while (j >= 0 && arr[j] > key) { arr[j+1] = arr[j]; j--; }
    arr[j+1] = key;
  }
  return arr[2];
}

bool tofStatusValid(uint8_t status) {
  return status == VL53L1X::RangeValid ||
         status == VL53L1X::RangeValidMinRangeClipped ||
         status == VL53L1X::RangeValidNoWrapCheckFail;
}

bool tofFresh(int i) {
  return tofOK[i] && tofFilterSeeded[i] &&
         (millis() - tofLastValidMs[i] <= TOF_STALE_MS);
}

bool tofControlReady() {
  for (int i = 0; i < 4; i++) {
    if (!tofFresh(i)) return false;
  }
  return true;
}

void tofInit() {
  out.println("ToF init starting on Wire1...");
  
  // Set all XSHUT pins LOW to disable all sensors
  for (int i = 0; i < 4; i++) {
    pinMode(TOF_XSHUT[i], OUTPUT);
    digitalWrite(TOF_XSHUT[i], LOW);
  }
  delay(10);
  
  // Enable and initialize each sensor one at a time
  for (int i = 0; i < 4; i++) {
    out.print("  T"); out.print(i+1); out.print(" XSHUT pin "); out.print(TOF_XSHUT[i]); out.print("...");
    digitalWrite(TOF_XSHUT[i], HIGH);
    delay(10);
    
    tof[i].setBus(&Wire1);
    tof[i].setTimeout(500);  // 500ms timeout for init
    if (tof[i].init()) {
      tof[i].setAddress(TOF_ADDR[i]);
      tof[i].setDistanceMode(VL53L1X::Medium);
      tof[i].setMeasurementTimingBudget(33000);  // 33ms for ~30Hz
      tof[i].startContinuous(33);
      tofOK[i] = true;
      out.print(" OK @ 0x"); out.println(TOF_ADDR[i], HEX);
    } else {
      out.println(" FAIL");
      // A failed sensor must not remain awake at the default 0x29 address.
      // Otherwise it collides with the next sensor during address assignment.
      digitalWrite(TOF_XSHUT[i], LOW);
    }
  }
  
  // Initialize filter buffers
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 5; j++) {
      tofRawBuf[i][j] = 2000;  // Initialize to far distance
    }
    tofBufIdx[i] = 0;
    tofRaw[i] = 2000.0;
    tofFilt[i] = 2000.0;
    tofReadCount[i] = 0;
    tofFilterSeeded[i] = false;
    tofLastValidMs[i] = 0;
    tofDecisionReadCount[i] = 0;
    tofRangeStatus[i] = VL53L1X::None;
    sensorStopCount[i] = 0;
  }
  tofDecisionFrameReady = false;
  obstacleConfirmed = false;
  pathClearConfirmed = false;
  stopClearFrameCount = 0;
  out.println("ToF init complete.");
}

void tofUpdate() {
  tofDecisionFrameReady = false;

  for (int i = 0; i < 4; i++) {
    if (!tofOK[i]) continue;
    
    if (tof[i].dataReady()) {
      uint16_t raw = tof[i].read(false);
      tofRangeStatus[i] = (uint8_t)tof[i].ranging_data.range_status;

      // A fresh I2C transaction is not automatically a trustworthy distance.
      // Reject timeout and range-status failures rather than filtering them into
      // a value that can silently look like open space.
      if (tof[i].timeoutOccurred() || !tofStatusValid(tofRangeStatus[i])) {
        continue;
      }

      tofReadCount[i]++;
      tofLastValidMs[i] = millis();

      // Seed the complete filter from the first real sample. Starting with five
      // artificial 2000 mm readings delays braking just after startup/reinit.
      if (!tofFilterSeeded[i]) {
        for (int j = 0; j < 5; j++) tofRawBuf[i][j] = raw;
        tofBufIdx[i] = 0;
        tofRaw[i] = (float)raw;
        tofFilt[i] = (float)raw;
        tofFilterSeeded[i] = true;
        continue;
      }
      
      // Store in circular buffer for median
      tofRawBuf[i][tofBufIdx[i]] = raw;
      tofBufIdx[i] = (tofBufIdx[i] + 1) % 5;
      
      // Compute median of last 5 readings (rejects paired glitches)
      uint16_t med = medianOf5(tofRawBuf[i][0], tofRawBuf[i][1], tofRawBuf[i][2], tofRawBuf[i][3], tofRawBuf[i][4]);
      tofRaw[i] = (float)med;
      
      // IIR filter
      tofFilt[i] = TOF_IIR_ALPHA * tofRaw[i] + (1.0 - TOF_IIR_ALPHA) * tofFilt[i];
    }
  }

  // Persistence counters represent complete sensor frames, not 80 Hz control
  // loop iterations. Wait until every sensor has contributed a new valid sample.
  if (tofControlReady()) {
    bool completeFrame = true;
    for (int i = 0; i < 4; i++) {
      if (tofReadCount[i] <= tofDecisionReadCount[i]) completeFrame = false;
    }
    if (completeFrame) {
      for (int i = 0; i < 4; i++) {
        tofDecisionReadCount[i] = tofReadCount[i];
      }
      tofDecisionFrameReady = true;
      tofDecisionGeneration++;
    }
  }
}

void tofModifyCommands() {
  // ToF sensor angles (degrees from forward +X axis)
  // T1=-19.07° (right inner), T2=-56.74° (right outer)
  // T3=+19.07° (left inner),  T4=+56.74° (left outer)
  // All trig is static const — computed once, not every frame
  static const float COS_A1 = 0.9448f;   // cos(19.07°) — used for forward projection
  static const float COS_A2 = 0.5477f;   // cos(56.74°)
  static const float COS_A3 = COS_A1;    // cos(+19.07°)
  static const float COS_A4 = COS_A2;    // cos(+56.74°)
  static const float SIN_A1 = -0.3272f;  // sin(-19.07°) — used for side weighting
  static const float SIN_A2 = -0.8369f;  // sin(-56.74°)
  static const float SIN_A3 =  0.3272f;  // sin(+19.07°)
  static const float SIN_A4 =  0.8369f;  // sin(+56.74°)

  if (!tofControlReady()) {
    // Missing, invalid or stale range data never means clear space. AUTO drops
    // to stance and must be deliberately reselected. Supervised manual WALK is
    // still allowed so the gait can be commissioned before the unverified ToF
    // array, but it gets no obstacle braking or avoidance.
    obstacleConfirmed = false;
    pathClearConfirmed = false;
    if (robotMode == MODE_AUTO) {
      cmdXsafe = 0.0;
      cmdYsafe = 0.0;
      cmdWsafe = 0.0;
      cmdX = 0.0;
      cmdY = 0.0;
      cmdW = 0.0;
      robotMode = MODE_STANCE;
    } else {
      cmdXsafe = cmdX_g * CMD_X_SIGN;
      cmdYsafe = cmdY_g;
      cmdWsafe = cmdW_g;

      // Release the obstacle stop latch. Without this the latch DEADLOCKS:
      // it is set and cleared further down this function, past the return
      // below, so once range data goes stale the clear path is unreachable and
      // the only other reset is mode 6 -- which itself refuses to start without
      // fresh ToF. The symptom is a robot that accepts a walk command, reports
      // cmd X:1.00, and then silently never moves, because stopLatched feeds
      // hardStop in updateExecutedMotion(). Found on the robot 2026-08-08 after
      // a hand held in front of the sensors latched it and then went away.
      //
      // Releasing is the correct behaviour, not a convenience: this branch has
      // already declared obstacle protection unavailable for manual walking, so
      // holding a stop that came from range data we no longer have is asserting
      // knowledge we do not have. AUTO is unaffected -- it drops to stance in
      // the branch above and must be deliberately reselected.
      if (stopLatched) {
        stopLatched = false;
        stopClearFrameCount = 0;
        for (int i = 0; i < 4; i++) sensorStopCount[i] = 0;
        out.println("NOTE: obstacle stop latch released - range data went stale");
      }
    }

    static unsigned long lastTofWarnMs = 0;
    if (millis() - lastTofWarnMs >= 2000) {
      lastTofWarnMs = millis();
      out.println("WARN: range data missing/invalid/stale - AUTO blocked; manual obstacle protection unavailable");
    }
    return;
  }
  
  // Get filtered distances
  float d1 = tofFilt[0];  // T1 right inner
  float d2 = tofFilt[1];  // T2 right outer
  float d3 = tofFilt[2];  // T3 left inner
  float d4 = tofFilt[3];  // T4 left outer
  
  // Project to forward distance (compensate for sensor angles)
  float d1_fwd = d1 * COS_A1;
  float d2_fwd = d2 * COS_A2;
  float d3_fwd = d3 * COS_A3;
  float d4_fwd = d4 * COS_A4;
  
  // ==================== ROBUST BRAKING ====================
  // Sort d_fwd values to find d(1) smallest, d(2) second-smallest
  float dArr[4] = {d1_fwd, d2_fwd, d3_fwd, d4_fwd};
  // Optimal 4-element sorting network (5 comparators, no nested loops)
  #define SWAPF(a,b) if(dArr[b]<dArr[a]){float _t=dArr[a];dArr[a]=dArr[b];dArr[b]=_t;}
  SWAPF(0,1); SWAPF(2,3); SWAPF(0,2); SWAPF(1,3); SWAPF(1,2);
  #undef SWAPF
  float d_min1 = dArr[0];  // Smallest
  float d_min2 = dArr[1];  // Second smallest
  
  // Count sensors in stop zone
  int N_stop = 0;
  if (d1_fwd <= D_STOP) N_stop++;
  if (d2_fwd <= D_STOP) N_stop++;
  if (d3_fwd <= D_STOP) N_stop++;
  if (d4_fwd <= D_STOP) N_stop++;
  
  // Brake on the NEAREST reading. This used to discard d(1) whenever
  // d(1) < 0.5*d(2), calling it an outlier -- but that ratio is also the exact
  // signature of a real narrow obstacle (post, table leg, chair rail) seen by
  // only one sensor. Braking then stayed at full speed until the hard stop
  // latch tripped, turning a gradual slowdown into an abrupt stop for precisely
  // the obstacle class this array exists to handle.
  //
  // Single-frame glitches are already suppressed upstream: each channel runs a
  // median-of-5, so a spurious short reading needs 3 of 5 samples to move the
  // value at all. Braking early on a false near reading only costs speed;
  // braking late costs a collision, so the conservative choice is correct here.
  float d_brake = d_min1;
  
  // s = clamp((d_brake - D_STOP) / (D_SLOW - D_STOP), 0..1)
  float s = constrain((d_brake - D_STOP) / (D_SLOW - D_STOP), 0.0, 1.0);
  
  // ==================== STOP LATCH ====================
  // Update persistence only on a complete new four-sensor frame. The old code
  // counted 80 Hz loop iterations and could count the same 30 Hz measurement
  // three times. It also cleared a one-sensor latch immediately whenever the
  // other three sensors were clear.
  if (tofDecisionFrameReady) {
    float dFwd[4] = {d1_fwd, d2_fwd, d3_fwd, d4_fwd};
    obstacleConfirmed = (N_stop >= 2);
    pathClearConfirmed = true;

    for (int i = 0; i < 4; i++) {
      if (dFwd[i] <= D_STOP) {
        if (sensorStopCount[i] < PERSIST_FRAMES) sensorStopCount[i]++;
      } else {
        sensorStopCount[i] = 0;
      }
      if (sensorStopCount[i] >= PERSIST_FRAMES) obstacleConfirmed = true;
      if (dFwd[i] < D_CLEAR) pathClearConfirmed = false;
    }

    if (robotMode != MODE_AUTO) {
      if (!stopLatched && obstacleConfirmed) {
        stopLatched = true;
        stopClearFrameCount = 0;
      }

      if (stopLatched) {
        stopClearFrameCount = pathClearConfirmed ? stopClearFrameCount + 1 : 0;
        if (stopClearFrameCount >= CLEAR_FRAMES) {
          stopLatched = false;
          stopClearFrameCount = 0;
        }
      }
    }
  }
  
  // ==================== COMPUTE SIDE (always, for logging) ====================
  float w1 = constrain((D_SLOW - d1_fwd) / (D_SLOW - D_STOP), 0.0, 1.0);
  float w2 = constrain((D_SLOW - d2_fwd) / (D_SLOW - D_STOP), 0.0, 1.0);
  float w3 = constrain((D_SLOW - d3_fwd) / (D_SLOW - D_STOP), 0.0, 1.0);
  float w4 = constrain((D_SLOW - d4_fwd) / (D_SLOW - D_STOP), 0.0, 1.0);
  
  // side = sum of wi * sin(ai)
  // Positive side = obstacle on left, negative = obstacle on right
  float side = w1 * SIN_A1 + w2 * SIN_A2 + w3 * SIN_A3 + w4 * SIN_A4;
  
  // Apply deadband to side
  if (fabs(side) < SIDE_DEADBAND) side = 0.0;
  
  // Store for auto mode state machine
  lastSide = side;
  lastD1fwd = d_min1;
  lastD2fwd = d_min2;
  
  // ==================== APPLY COMMANDS ====================
  // Use governed commands (cmdX_g, cmdY_g, cmdW_g) which have already been scaled by governor
  // AUTO does not use the manual stop latch, but panic always zeros motion.
  bool shouldStop = stopLatched || panicHold;
  
  if (shouldStop) {
    // Full stop: zero all commands
    cmdXsafe = 0.0;
    cmdYsafe = 0.0;
    cmdWsafe = 0.0;
  } else {
    // Apply braking based on governed intent (cmdX_g > 0 means user wants forward)
    if (cmdX_g > 0) {
      cmdXsafe = cmdX_g * s * CMD_X_SIGN;  // Brake then flip
    } else {
      cmdXsafe = cmdX_g * CMD_X_SIGN;  // No braking for backward, just flip
    }
    
    // Apply avoidance only when moving forward with margin
    if (cmdX_g > 0 && s > 0.15) {
      // Yaw away: if side > 0 (obstacle left), turn right (negative W)
      cmdWsafe = clamp1(cmdW_g - K_W * side);
      // Strafe away from obstacle
      cmdYsafe = clamp1(cmdY_g - K_Y * side);
    } else {
      // No avoidance for backward/stopped - pass through governed commands
      cmdWsafe = cmdW_g;
      cmdYsafe = cmdY_g;
    }
  }
  
  // ==================== Bounded Debug Output ====================
  static unsigned long lastTofDbg = 0;
  bool doTofDebug = (tofDebugEndTime > 0 && millis() < tofDebugEndTime && tofDebugLineCount < DEBUG_MAX_LINES);
  if (doTofDebug && millis() - lastTofDbg >= 100) {
    lastTofDbg = millis();
    tofDebugLineCount++;
    // Auto state info
    const char* autoStr = (robotMode == MODE_AUTO) ? (autoState == AUTO_CRUISE ? "CRU" : "AVD") : "---";
    out.print("auto:"); out.print(autoStr);
    out.print(" d2:"); out.print((int)d_min2);
    out.print(" s:"); out.print(s, 2);
    out.print(" side:"); out.print(side, 2);
    out.print(" latch:"); out.print(stopLatched ? "Y" : "N");
    out.print(" usr:"); out.print(cmdX, 2); out.print(","); out.print(cmdY, 2); out.print(","); out.print(cmdW, 2);
    out.print(" saf:"); out.print(cmdXsafe, 2); out.print(","); out.print(cmdYsafe, 2); out.print(","); out.println(cmdWsafe, 2);
    
    if (millis() >= tofDebugEndTime || tofDebugLineCount >= DEBUG_MAX_LINES) {
      tofDebugEndTime = 0;
      out.println("--- DEBUG CAPTURE END ---");
    }
  }
}

bool computeIK(float X, float Y, float Z, float &alpha, float &thetaF, float &thetaT) {
  alpha = atan2(Y, X) * RAD_TO_DEG;
  float r = hypot(X, Y) - L_COXA;
  bool reachable = (r >= 0.0);
  if (r < 0) r = 0;
  float D = hypot(r, Z);
  float reach_min = fabs(L_FEMUR - L_TIBIA) + 0.01;
  float reach_max = L_FEMUR + L_TIBIA - 0.01;
  if (D < reach_min || D > reach_max) reachable = false;
  D = constrain(D, reach_min, reach_max);
  float cT = (sq(L_FEMUR) + sq(L_TIBIA) - sq(D)) / (2.0 * L_FEMUR * L_TIBIA);
  cT = constrain(cT, -1.0, 1.0);
  thetaT = 180.0 - acos(cT) * RAD_TO_DEG;
  float cF = (sq(L_FEMUR) + sq(D) - sq(L_TIBIA)) / (2.0 * L_FEMUR * D);
  cF = constrain(cF, -1.0, 1.0);
  thetaF = (atan2(Z, r) + acos(cF)) * RAD_TO_DEG;
  return reachable && !isnan(alpha) && !isnan(thetaF) && !isnan(thetaT);
}

// Returns stride scalar strideS in [-0.5, +0.5] and footZ
// strideS drives both strideX and strideY uniformly
// Swing: strideS goes -0.5 -> +0.5 (reset direction)
// Stance: strideS goes +0.5 -> -0.5 (push direction)
void footTrajectory(float localPhase, float amp, float &strideS, float &footZ) {
  float swingFrac = 1.0 - STANCE_FRAC;
  
  if (localPhase < swingFrac) {
    // Swing phase: strideS increases from -0.5 to +0.5.
    //
    // Ground-speed-matched touchdown. A planted foot is stuck to the floor, so
    // during stance strideS must sweep at a constant rate: -1/STANCE_FRAC per
    // cycle. The old profile (smooth5) eased the foot to a dead STOP at
    // touchdown, so the instant it landed it had to be moving backward at full
    // walking speed. It cannot change speed instantly, so it scraped forward
    // across the floor on every footfall, on all six legs.
    //
    // This cubic instead arrives already moving backward at exactly the stance
    // rate, and leaves lift-off the same way. Endpoint slope m is expressed in
    // swing-local units so it stays correct if STANCE_FRAC is ever retuned:
    //   m = -swingFrac / STANCE_FRAC        (= -1/3 at the default 0.75)
    // Cubic through f(0)=-0.5, f(1)=+0.5, f'(0)=f'(1)=m.
    //
    // Side effect (intended): the foot drifts backward through roughly the
    // first and last 4% of the swing, overshooting the stride ends by ~0.5mm at
    // a 65mm stride. That is the foot matching ground speed, not an error.
    float u = localPhase / swingFrac;
    float m = -swingFrac / STANCE_FRAC;
    float a = 2.0 * m - 2.0;      // u^3 coefficient   (= -8/3 at m = -1/3)
    float b = 3.0 - 3.0 * m;      // u^2 coefficient   (= 4, and b = -1.5*a)
    strideS = ((a * u + b) * u + m) * u - 0.5;
    
    // Z lift (keep existing behavior - verified working)
    float zParam = smooth5(u) * smooth5(1.0 - u) * 4.0;
    footZ = REST_Z + Z_LIFT_SIGN * STEP_HEIGHT * zParam;
  } else {
    // Stance phase: strideS decreases from +0.5 to -0.5
    float u = (localPhase - swingFrac) / STANCE_FRAC;
    strideS = 0.5 - u;
    footZ = REST_Z;
  }
  
  strideS *= amp;
  footZ = REST_Z + amp * (footZ - REST_Z);
}

// Servo safety limits
const float SERVO_MIN_SAFE = 20.0;   // Never go below this
const float SERVO_MAX_SAFE = 160.0;  // Never go above this
const float DEAD_BAND = 0.5;         // Only write if changed > 0.5 degree

// Declared here rather than with the power-gating helpers below, because
// writeServo() needs it and C++ variables (unlike Arduino's auto-prototyped
// functions) must be declared before use.
bool servosEnergized = false;

void writeServo(Adafruit_PWMServoDriver &pca, uint8_t ch, float deg) {
  // Single choke point: every servo write in this firmware passes through here,
  // so refusing while de-energized means no code path can quietly leave a servo
  // powered and stalling.
  if (!servosEnergized) return;
  deg = constrain(deg, SERVO_MIN_SAFE, SERVO_MAX_SAFE);
  float pulseUs = SERVO_MIN_US + (deg / 180.0) * (SERVO_MAX_US - SERVO_MIN_US);
  uint16_t pulse = (uint16_t)((pulseUs * 4096.0) / 20000.0);
  pca.setPWM(ch, 0, pulse);
}

// ==================== SERVO POWER GATING ====================
// The PCA9685 latches whatever pulse it was last given and keeps emitting it
// forever, with no further involvement from the Teensy. So commanding a servo
// once leaves it energized and holding INDEFINITELY -- and a servo held against
// a mechanical hard stop draws stall current until its gears strip or the
// winding cooks.
//
// This used to happen on every single power-on: setup() drove all 18 servos to
// 90 degrees, and MODE_OFF at boot only stopped further UPDATES, it never
// turned the outputs off. Any joint whose horn is splined slightly off then sat
// stalled against its hard stop, unattended, for as long as the robot was
// powered. That is the most likely cause of the repeated coxa burnouts.
//
// Now nothing is energized until a mode that genuinely needs motion is chosen,
// and every path that drives a servo must call energizeServos() first.
// (servosEnergized itself is declared just above writeServo, which needs it.)

void deenergizeAllServos() {
  // Clear every channel, including spare channels that could retain a pulse
  // from an older sketch across a Teensy-only reset.
  for (uint8_t ch = 0; ch < 16; ch++) {
    pcaRight.setPWM(ch, 0, 0);
    pcaLeft.setPWM(ch, 0, 0);
  }
  for (int i = 0; i < 6; i++) {
    legs[i].outputsValid = false;
  }
  pcaRight.sleep();
  pcaLeft.sleep();
  servosEnergized = false;
}

void energizeServos() {
  if (servosEnergized) return;
  pcaRight.wakeup();
  pcaLeft.wakeup();
  servosEnergized = true;
  // writeLeg() sees outputsValid=false and refreshes all three channels on the
  // next control update, even if the cached target angles have not changed.
}

float applySlew(float target, float current, float maxRate, float dt) {
  float delta = target - current;
  float maxChange = maxRate * dt;
  if (fabs(delta) <= maxChange) return target;
  return current + (delta > 0 ? maxChange : -maxChange);
}

// Joint direction note (2026-08-08):
// The IK's Z convention says a more negative Z reaches the foot further DOWN.
// On this robot, pressing 'u' (which makes REST_Z more negative) was observed to
// move the foot UP and drop the body -- the opposite. That means the femur and
// tibia servos turn backwards relative to what computeIK() intends, and every
// downstream statement about Z inherits the error.
//
// invertFemur / invertTibia mirror the joint about its NEUTRAL command rather
// than about 180 degrees. Neutral is a fixed point: at rest the deviation is
// zero, so femurCmd stays 90.00 and tibiaCmd stays 90.00 + trimTibia whether the
// flag is set or not. The standing pose cannot shift; only the direction of
// movement away from rest reverses. Trim is added AFTER the mirror so the 25
// degree foot-out tibia trim is not flipped along with it.
void writeLeg(Leg &leg, float coxa, float femur, float tibia) {
  if (!leg.enabled || gaitFaultLatched) return;
  
  Adafruit_PWMServoDriver &pca = leg.isLeft ? pcaLeft : pcaRight;
  
  float coxaCmd = leg.invertCoxa ? (180.0 - coxa) : coxa;
  coxaCmd += leg.trimCoxa;

  float fDev = femur - 90.0;
  float tDev = tibia - 90.0;
  float femurCmd = 90.0 + (leg.invertFemur ? -fDev : fDev) + leg.trimFemur;
  float tibiaCmd = 90.0 + (leg.invertTibia ? -tDev : tDev) + leg.trimTibia;

  bool targetOutsideGuard =
      coxaCmd < SERVO_MIN_SAFE || coxaCmd > SERVO_MAX_SAFE ||
      femurCmd < SERVO_MIN_SAFE || femurCmd > SERVO_MAX_SAFE ||
      tibiaCmd < SERVO_MIN_SAFE || tibiaCmd > SERVO_MAX_SAFE;

  if (targetOutsideGuard) {
    latchGaitFault("servo target exceeded 20-160 degree guard");
    return;
  }

  // Apply safety limits
  coxaCmd = constrain(coxaCmd, SERVO_MIN_SAFE, SERVO_MAX_SAFE);
  femurCmd = constrain(femurCmd, SERVO_MIN_SAFE, SERVO_MAX_SAFE);
  tibiaCmd = constrain(tibiaCmd, SERVO_MIN_SAFE, SERVO_MAX_SAFE);
  
  // Apply slew rate limiting for smooth motion
  coxaCmd = applySlew(coxaCmd, leg.cmdCoxa, SLEW_COXA, dtSec);
  femurCmd = applySlew(femurCmd, leg.cmdFemur, SLEW_FEMUR, dtSec);
  tibiaCmd = applySlew(tibiaCmd, leg.cmdTibia, SLEW_TIBIA, dtSec);
  
  // Full-off clears the PCA registers but not these cached angles. Force the
  // first post-wake write or neutral coxa/femur channels would stay unpowered.
  bool forceWrite = !leg.outputsValid;
  if (forceWrite || fabs(coxaCmd - leg.cmdCoxa) > DEAD_BAND) {
    leg.cmdCoxa = coxaCmd;
    writeServo(pca, leg.ch[J_COXA], coxaCmd);
  }
  if (forceWrite || fabs(femurCmd - leg.cmdFemur) > DEAD_BAND) {
    leg.cmdFemur = femurCmd;
    writeServo(pca, leg.ch[J_FEMUR], femurCmd);
  }
  if (forceWrite || fabs(tibiaCmd - leg.cmdTibia) > DEAD_BAND) {
    leg.cmdTibia = tibiaCmd;
    writeServo(pca, leg.ch[J_TIBIA], tibiaCmd);
  }
  leg.outputsValid = true;
}

void initLeg(Leg &leg, bool isLeft, const uint8_t* channels, LegPos pos, float phaseOff, float mountAngle) {
  leg.isLeft = isLeft;
  leg.enabled = true;
  leg.ch = channels;
  leg.pos = pos;
  leg.phaseOffset = phaseOff;
  leg.mountAngle = mountAngle;
  leg.trimCoxa = 0.0;
  leg.trimFemur = 0.0;
  leg.trimTibia = DEFAULT_TIBIA_TRIM;  // Angle feet outward
  leg.stepHeightMult = 1.0;
  leg.invertCoxa = false;
  // Both CONFIRMED inverted on the robot, 2026-08-08, one joint at a time:
  //   femur +15 deg  -> foot moved DOWN. IK expects a larger femur command to
  //                     raise the foot, so the joint runs backwards.
  //   tibia +15 deg  -> leg STRAIGHTENED. IK expects a larger tibia command to
  //                     FOLD the knee (thetaT is bend: 0 straight, ~115 at
  //                     rest), so this joint runs backwards too. Independently
  //                     confirmed by the '+' tibia trim extending the leg.
  // These two flags are what make computeIK()'s Z convention physically true.
  // They are paired with Z_LIFT_SIGN = +1: together they leave the swing lift
  // and the standing pose unchanged while fixing the direction of 'u'/'j'.
  leg.invertFemur = true;
  leg.invertTibia = true;
  leg.outputsValid = false;
  
  float mountRad = mountAngle * DEG_TO_RAD;
  leg.mountCos = cos(mountRad);
  leg.mountSin = sin(mountRad);
  // Foot target for the ACTIVE gait. applyGait() rewrites these when the gait
  // changes; they are deliberately separate from the neutrals below.
  leg.restX = restRadius * leg.mountCos;
  leg.restY = restRadius * leg.mountSin;
  leg.restZ = REST_Z;
  
  // Body position of coxa pivot (for IMU leveling)
  leg.bodyX = BODY_RADIUS * leg.mountCos;
  leg.bodyY = BODY_RADIUS * leg.mountSin;
  
  // Neutral IK at the CALIBRATION pose, not the gait pose. See REST_Y_MAG.
  // Computed once, never recomputed on a gait change -- that is what makes a
  // 130 mm gait radius produce real joint movement instead of just relabelling
  // the same servo angles.
  computeIK(REST_Y_MAG, 0.0, REST_Z, leg.alphaNeutral, leg.fNeutral, leg.tNeutral);
  
  leg.cmdCoxa = 90.0;
  leg.cmdFemur = 90.0;
  leg.cmdTibia = 90.0;
}

// Switch the active gait. Rewrites the trajectory parameters, the per-leg phase
// offsets and each leg's foot target, but deliberately NOT the IK neutrals --
// those are the servo-centre calibration and belong to the physical build.
//
// Changing restRadius physically moves the feet (140 -> 130 mm is 10 mm inward
// per foot), so this must not run mid-stride. The caller is responsible for
// being in MODE_OFF or MODE_STANCE; writeLeg()'s slew limiter then eases the
// legs across rather than stepping them.
void applyGait(GaitType g, bool verbose) {
  gaitType = g;
  const float *phase;

  if (g == GAIT_WAVE) {
    STANCE_FRAC    = WAVE_STANCE_FRAC;
    STEP_HEIGHT    = WAVE_STEP_HEIGHT;
    restRadius     = WAVE_REST_R;
    GAIT_PERIOD_MS = WAVE_PERIOD_MS;
    phase          = WAVE_PHASE;
  } else {
    STANCE_FRAC    = TRIPOD_STANCE_FRAC;
    STEP_HEIGHT    = TRIPOD_STEP_HEIGHT;
    restRadius     = TRIPOD_REST_R;
    GAIT_PERIOD_MS = TRIPOD_PERIOD_MS;
    phase          = TRIPOD_PHASE;
  }

  for (int i = 0; i < 6; i++) {
    legs[i].phaseOffset = phase[i];
    legs[i].restX = restRadius * legs[i].mountCos;
    legs[i].restY = restRadius * legs[i].mountSin;
  }

  if (!verbose) return;

  out.print("GAIT: ");
  out.println(g == GAIT_WAVE ? "WAVE (5 feet down)" : "TRIPOD (3 feet down)");
  out.print("  stance frac ");  out.print(STANCE_FRAC, 2);
  out.print("   period ");      out.print(GAIT_PERIOD_MS);
  out.println(" ms");
  out.print("  foot radius ");  out.print(restRadius, 0);
  out.print(" mm   lift ");     out.print(STEP_HEIGHT, 0);
  out.print(" mm   stride ");   out.print(STEP_LENGTH, 0);
  out.println(" mm");
  if (g == GAIT_WAVE) {
    out.println("  lift order LR RR LM RM LF RF (alternating sides)");
    out.println("  femur 85% of stall, 178 deg/s -- inside every limit");
  } else {
    out.println("  femur 162% OF STALL, 385 deg/s against a 220 cap");
    out.println("  THIS GAIT CANNOT BE HELD AT 1.34 kg. Servos will stall-heat.");
  }
  out.println("  Feet move when this changes. Keep the chassis supported.");
}

void updateLeg(Leg &leg, float globalPhase, float amp) {
  if (!leg.enabled) return;
  
  float localPhase = normalizePhase(globalPhase + leg.phaseOffset);
  
  // Get stride scalar and Z from trajectory
  float strideS, footZ;
  footTrajectory(localPhase, amp, strideS, footZ);
  
  // Compute per-leg command vector with yaw contribution
  // USE SAFE COMMANDS (after ToF modification)
  // vx/vy are unitless direction in [-1, +1] range (before stride scaling)
  float vx = cmdXexec + cmdWexec * TURN_SIGN * TURN_GAIN * (-leg.bodyY / BODY_RADIUS);
  float vy = cmdYexec + cmdWexec * TURN_SIGN * TURN_GAIN * ( leg.bodyX / BODY_RADIUS);
  
  // Limit magnitude to 1
  float mag = sqrt(vx * vx + vy * vy);
  const float eps = 0.001;
  if (mag < eps) {
    vx = 0; vy = 0;
  } else if (mag > 1.0) {
    vx /= mag; vy /= mag;
  }
  
  // Scale by stride scalar and step length
  float strideX = strideS * vx * STEP_LENGTH;
  float strideY = strideS * vy * STEP_LENGTH;
  
  // Apply step height multiplier during swing
  float swingFrac = 1.0 - STANCE_FRAC;
  bool isSwing = (localPhase < swingFrac);
  if (isSwing) {
    float deltaZ = footZ - REST_Z;
    footZ = REST_Z + deltaZ * leg.stepHeightMult;
  }
  
  // Foot position in BODY frame
  float footX_body = leg.restX + strideX;
  float footY_body = leg.restY + strideY;
  float footZ_body = footZ;
  
  // Transform from body frame to leg frame using precomputed trig
  float footX_leg =  footX_body * leg.mountCos + footY_body * leg.mountSin;
  float footY_leg = -footX_body * leg.mountSin + footY_body * leg.mountCos;
  float footZ_leg = footZ_body;
  
  // IMU body leveling with filtering and stance/swing gain
  // Freshness, not just imuOK: a frozen IMU would otherwise keep applying its
  // last tilt correction indefinitely while the body attitude drifts away.
  if (imuFresh() && motionEnabled) {
    // Apply deadband to filtered values
    float rollDeg = applyDeadband(imuRollFilt, IMU_DEADBAND_DEG);
    float pitchDeg = applyDeadband(imuPitchFilt, IMU_DEADBAND_DEG);
    
    float pitchRad = pitchDeg * DEG_TO_RAD;
    float rollRad = rollDeg * DEG_TO_RAD;
    
    // Adjust Z to level the body
    // IMU axes swapped: Roll = forward/back, Pitch = left/right
    float deltaZ = leg.bodyX * sin(rollRad) + leg.bodyY * sin(pitchRad);
    
    // Smooth gain transition at stance/swing boundary
    float boundaryWidth = 0.05;  // 5% of cycle for transition
    float gain;
    if (localPhase < swingFrac - boundaryWidth) {
      gain = LEVEL_GAIN_SWING;
    } else if (localPhase < swingFrac) {
      // Transition from swing to stance
      float t = (localPhase - (swingFrac - boundaryWidth)) / boundaryWidth;
      gain = LEVEL_GAIN_SWING + smooth5(t) * (LEVEL_GAIN_STANCE - LEVEL_GAIN_SWING);
    } else if (localPhase > 1.0 - boundaryWidth) {
      // Transition from stance to swing
      float t = (localPhase - (1.0 - boundaryWidth)) / boundaryWidth;
      gain = LEVEL_GAIN_STANCE + smooth5(t) * (LEVEL_GAIN_SWING - LEVEL_GAIN_STANCE);
    } else {
      gain = LEVEL_GAIN_STANCE;
    }
    
    deltaZ *= gain;
    deltaZ = constrain(deltaZ, -LEVEL_MAX_DZ_MM, LEVEL_MAX_DZ_MM);
    
    footZ_leg += deltaZ;
  }
  
  // Solve IK in leg frame
  float alpha, thetaF, thetaT;
  bool reachable = computeIK(footX_leg, footY_leg, footZ_leg, alpha, thetaF, thetaT);

  // Never conceal an unreachable walking target by clamping it onto the edge
  // of the leg workspace. That can command a fully extended, high-current leg
  // while the controller believes the requested foot position was achieved.
  if (!reachable) {
    latchGaitFault("unreachable foot target");
    return;
  }
  
  // Map to servo angles (relative to neutral)
  float coxaDeg = 90.0 + (alpha - leg.alphaNeutral);
  float femurDeg = 90.0 + (thetaF - leg.fNeutral);
  float tibiaDeg = 90.0 + (thetaT - leg.tNeutral);
  
  writeLeg(leg, coxaDeg, femurDeg, tibiaDeg);
}

void setup() {
  Serial.begin(115200);
  // HC-05 wireless link. Commands arrive here exactly as they do over USB, and
  // console output is mirrored back (non-blocking -- see MirrorPrint).
  Serial1.begin(BT_BAUD);
  delay(500);
  
  // Silence the range sensors BEFORE anything else touches Wire1.
  //
  // The VL53L1X breakouts pull XSHUT high, so from power-on all four sensors
  // are awake and answering on the SAME default address (0x29). Until this
  // moment the firmware left those pins floating and only drove them low inside
  // tofInit() -- which runs after the IMU. The BNO085 was therefore doing its
  // handshake with four sensors squatting on the bus.
  //
  // Measured on the robot: whichever device initialises second fails. With the
  // sensors awake the IMU fails; with the IMU up first the sensors all fail,
  // which is the "ToF not working" symptom this project has carried for months.
  // Holding them in reset here gives the IMU a clean bus, and tofInit() then
  // brings them up one at a time as it always intended to.
  for (int i = 0; i < 4; i++) {
    pinMode(TOF_XSHUT[i], OUTPUT);
    digitalWrite(TOF_XSHUT[i], LOW);
  }
  delay(10);

  // Initialize IMU FIRST on Wire1
  Wire1.begin();
  Wire1.setClock(400000);
  delay(100);
  
  out.print("IMU init... ");
  if (imu.begin(0x4A, Wire1)) {
    imu.enableRotationVector(20);
    imuOK = true;
    out.println("OK");
  } else {
    out.println("FAILED (continuing without leveling)");
  }
  
  // Now initialize PCAs on Wire
  Wire.begin();
  Wire.setClock(400000);
  
  pcaRight.begin();
  pcaRight.setPWMFreq(SERVO_FREQ);
  pcaLeft.begin();
  pcaLeft.setPWMFreq(SERVO_FREQ);
  delay(10);

  // Initialize ToF sensors (on Wire1 with IMU)
  out.println("ToF init...");
  tofInit();

  out.println("\n=== HEXAPOD v2.0 + IMU + ToF ===");

  // Phase offsets: front legs lead by 0.05 cycle so they lift before the body
  // is pushed forward onto them.
  //
  // Sign matters and was previously inverted. localPhase = globalPhase + offset,
  // and swing begins at localPhase == 0, so a leg starts its swing at
  // globalPhase == -offset. A LARGER offset therefore makes a leg swing EARLIER.
  // The old values (LF -0.05 against tripod-mates at 0.0, RF 0.45 against
  // tripod-mates at 0.5) made the front legs swing 0.05 cycle LATE, the exact
  // opposite of the documented intent.
  initLeg(legs[0], true,  CH_LF, FRONT,  0.05,  -30.0);   // LF - leads tripod A (mates at 0.0)
  initLeg(legs[1], true,  CH_LM, MIDDLE, 0.5,   -90.0);   // LM
  initLeg(legs[2], true,  CH_LR, REAR,   0.0,   -150.0);  // LR
  initLeg(legs[3], false, CH_RF, FRONT,  0.55,  30.0);    // RF - leads tripod B (mates at 0.5)
  initLeg(legs[4], false, CH_RM, MIDDLE, 0.0,   90.0);    // RM
  initLeg(legs[5], false, CH_RR, REAR,   0.5,   150.0);   // RR
  
  legs[4].enabled = true;   // RM - re-enabled with new servo
  legs[2].enabled = true;   // LR - re-enabled with new servo

  // Front legs lift higher to clear during forward motion
  legs[0].stepHeightMult = FRONT_STEP_HEIGHT_MULT;  // LF
  legs[3].stepHeightMult = FRONT_STEP_HEIGHT_MULT;  // RF

  // The initLeg() calls above carry the TRIPOD phase offsets for historical
  // continuity. This immediately replaces them with whatever gaitType selects,
  // which is wave at boot.
  applyGait(gaitType, false);

  // BOOT UNPOWERED. This loop used to drive all 18 servos to 90 degrees, which
  // left every one of them energized and holding for as long as the robot had
  // power -- stalling, and eventually cooking, any joint whose horn is splined
  // slightly off. Nothing is energized now until a mode is explicitly selected.
  deenergizeAllServos();

  // Assumed starting angle for the slew limiter. The servos are limp, so their
  // true positions are wherever gravity left them; this is a guess, not a
  // measurement. The slew rate limits in writeLeg() are what keep the first
  // commanded move from being a snap. Keep the chassis supported for it.
  for (int i = 0; i < 6; i++) {
    legs[i].cmdCoxa = 90.0;
    legs[i].cmdFemur = 90.0;
    legs[i].cmdTibia = 90.0;
  }
  
  out.println("\nServos are UNPOWERED at boot. Pick a mode to energize them.");
  out.println("Press 0 at any time to cut all servo output.");
  out.println("Commands: 0=Off 1=Stance 2=Walk 3=LevelTest 4=LegID 5=JointTest 6=Auto");
  out.println("          7=SwingTest (settles the lift-direction question)");
  out.println("          8=WaveGait 9=TripodGait (gated - exceeds stall torque)");
  out.println("          R=Reset D=Diag +/-=Tibia U/J=Height");
  out.println("          w/s=Fwd/Back a/f=Strafe q/e=Turn x=Zero p=Print");
  out.println("          v=VxVy L=DebugCapture g=TofStatus G=TofTest T=TofReinit");
  out.println();

  // Announce the gait the robot actually booted into. The legs were already
  // configured during leg setup; this repeats it only to put the numbers on
  // the console, so nobody has to infer which gait is loaded.
  applyGait(gaitType, true);
  
  // Initialize safe commands
  cmdXsafe = cmdX;
  cmdYsafe = cmdY;
  cmdWsafe = cmdW;
  
  startTime = millis();
  lastTime = startTime;
  dtSec = 0.01;
}

void printCmds() {
  out.print("cmd X:"); out.print(cmdX, 2);
  out.print(" Y:"); out.print(cmdY, 2);
  out.print(" W:"); out.println(cmdW, 2);
}

void noteHeartbeat() {
  lastHeartbeatMs = millis();
  linkArmed = true;
  if (linkLost) {
    linkLost = false;
    out.println("LINK: restored");
  }
}

bool linkFresh() {
  return linkArmed && !linkLost &&
         (millis() - lastHeartbeatMs <= LINK_TIMEOUT_MS);
}

bool walkHeightSafe() {
  return REST_Z >= WALK_REST_Z_MIN && REST_Z <= WALK_REST_Z_MAX;
}

void latchGaitFault(const char* reason) {
  if (gaitFaultLatched) return;
  gaitFaultLatched = true;
  cmdX = cmdY = cmdW = 0.0;
  cmdX_g = cmdY_g = cmdW_g = 0.0;
  cmdXsafe = cmdYsafe = cmdWsafe = 0.0;
  robotMode = MODE_STANCE;
  out.print("GAIT FAULT: ");
  out.print(reason);
  out.println(" - motion stopped; use R to inspect/reset");
}

void checkLink() {
  if (!linkArmed || linkLost) return;
  if (millis() - lastHeartbeatMs <= LINK_TIMEOUT_MS) return;

  linkLost = true;
  cmdX = 0.0;
  cmdY = 0.0;
  cmdW = 0.0;
  // Drop out of any self-driving mode too: if the link is gone the operator has
  // no way to stop the robot, so AUTO must not be allowed to carry on.
  if (robotMode == MODE_WALK || robotMode == MODE_AUTO) {
    robotMode = MODE_STANCE;
  }
  out.println("LINK LOST - motion zeroed, holding stance");
}

void updateExecutedMotion() {
  bool walkingMode = (robotMode == MODE_WALK || robotMode == MODE_AUTO);
  bool hardStop = panicHold || stopLatched || gaitFaultLatched ||
                  !walkingMode || !linkFresh() ||
                  (robotMode == MODE_AUTO && !tofControlReady());

  float targetX = walkingMode ? cmdXsafe : 0.0;
  float targetY = walkingMode ? cmdYsafe : 0.0;
  float targetW = walkingMode ? cmdWsafe : 0.0;
  if (hardStop) targetX = targetY = targetW = 0.0;

  // Say why a walk command is being ignored. This used to be silent: the
  // console printed "MODE: WALK" and "cmd X:1.00", the legs did not move, and
  // nothing anywhere said a hard stop was active. Diagnosing it needed a source
  // read. A held command is exactly when the operator needs the reason.
  if (walkingMode && hardStop) {
    float wanted = fabs(cmdX) + fabs(cmdY) + fabs(cmdW);
    static unsigned long lastHoldMsgMs = 0;
    if (wanted > MOTION_EPS && millis() - lastHoldMsgMs >= 2000) {
      lastHoldMsgMs = millis();
      const char *why = panicHold        ? "IMU panic hold (tilt over limit)"
                      : gaitFaultLatched ? "gait fault latched - use R"
                      : stopLatched      ? "obstacle stop latch"
                      : !linkFresh()     ? "controller heartbeat lost"
                      : (robotMode == MODE_AUTO && !tofControlReady())
                                         ? "AUTO needs fresh range data"
                                         : "hard stop";
      out.print("MOTION HELD: ");
      out.println(why);
    }
  }

  float targetMag = sqrt(targetX * targetX + targetY * targetY + targetW * targetW);
  float commandRate = (hardStop || targetMag <= MOTION_EPS)
                    ? CMD_STOP_RATE_PER_SEC : CMD_RAMP_RATE_PER_SEC;
  cmdXexec = applySlew(targetX, cmdXexec, commandRate, dtSec);
  cmdYexec = applySlew(targetY, cmdYexec, commandRate, dtSec);
  cmdWexec = applySlew(targetW, cmdWexec, commandRate, dtSec);

  float execMag = sqrt(cmdXexec * cmdXexec + cmdYexec * cmdYexec + cmdWexec * cmdWexec);
  float targetBlend = (walkingMode && !hardStop && execMag > MOTION_EPS) ? 1.0 : 0.0;
  float blendRate = targetBlend > gaitBlend
                  ? GAIT_BLEND_UP_PER_SEC
                  : ((panicHold || gaitFaultLatched) ? GAIT_BLEND_PANIC_PER_SEC
                                                     : GAIT_BLEND_DOWN_PER_SEC);
  gaitBlend = applySlew(targetBlend, gaitBlend, blendRate, dtSec);
  gaitBlend = constrain(gaitBlend, 0.0, 1.0);
}

// IMU Stability Governor - scales commands based on tilt
void applyGovernor() {
  unsigned long now = millis();

  // Fail safe when there is no trustworthy tilt measurement. Previously this
  // function read imuRollFilt/imuPitchFilt unconditionally; if the IMU never
  // initialized they stayed at their boot value of 0.0, so theta was always 0,
  // govScale was always 1.0, and panic hold could never fire. A dead IMU
  // therefore produced full-speed motion with no tilt protection at all --
  // exactly backwards from failing safe.
  if (!imuFresh()) {
    // Autonomous motion has nobody watching it, so it must not run blind.
    // Manual modes keep a slow crawl so supported bench tests remain possible.
    bool autoWasActive = (robotMode == MODE_AUTO);
    govScale = autoWasActive ? 0.0 : GOV_SCALE_NO_IMU;
    panicHold = false;

    if (autoWasActive) {
      cmdX = cmdY = cmdW = 0.0;
      robotMode = MODE_STANCE;
    }

    static unsigned long lastImuWarnMs = 0;
    if (now - lastImuWarnMs >= 2000) {
      lastImuWarnMs = now;
      out.println("WARN: no fresh IMU data - tilt protection unavailable");
    }

    cmdX_g = cmdX * govScale;
    cmdY_g = cmdY * govScale;
    cmdW_g = cmdW * govScale;
    return;
  }

  // Compute tilt magnitude from filtered IMU
  float theta = sqrt(imuRollFilt * imuRollFilt + imuPitchFilt * imuPitchFilt);
  
  // Check for panic condition
  if (theta > T_PANIC && !panicHold) {
    panicHold = true;
    panicHoldEnd = now + PANIC_HOLD_MS;
  }
  
  // Clear panic hold after timeout
  if (panicHold && now >= panicHoldEnd) {
    panicHold = false;
  }
  
  // Compute governor scale
  if (theta <= T_OK) {
    govScale = 1.0;
  } else if (theta >= T_MAX) {
    govScale = 0.0;
  } else {
    govScale = (T_MAX - theta) / (T_MAX - T_OK);
  }
  
  // Apply governor uniformly — if tilting dangerously, stop in all modes
  cmdX_g = cmdX * govScale;
  cmdY_g = cmdY * govScale;
  cmdW_g = cmdW * govScale;
}

// Auto mode state machine
void runAutoMode() {
  unsigned long now = millis();
  static unsigned long lastAutoDecisionGeneration = 0;
  bool newSensorFrame = (tofDecisionGeneration != lastAutoDecisionGeneration);
  if (newSensorFrame) lastAutoDecisionGeneration = tofDecisionGeneration;
  
  if (autoState == AUTO_CRUISE) {
    // Set cruise commands
    cmdX = AUTO_FWD;
    cmdY = 0.0;
    cmdW = 0.0;
    
    // Check if we should transition to AVOID
    // Require minimum cruise time after last avoid to prevent oscillation at walls
    bool cruiseTimeOk = (now - lastAvoidEndMs >= 300);
    if (newSensorFrame && obstacleConfirmed &&
        lastD1fwd <= D_STOP && cruiseTimeOk) {
      autoState = AUTO_AVOID;
      avoidStartMs = now;
      
      // Choose turn direction based on side (turn away from obstacle)
      // side > 0 means obstacle on left, so turn right (avoidDir = -1)
      // side < 0 means obstacle on right, so turn left (avoidDir = +1)
      if (fabs(lastSide) < 0.05) {
        avoidDir = -avoidDir;  // Deterministically alternate on centered obstacles
      } else {
        avoidDir = (lastSide > 0) ? -1 : 1;
      }
      clearFrameCount = 0;
    }
  }
  else if (autoState == AUTO_AVOID) {
    // Set avoid commands: stop forward, turn in chosen direction
    cmdX = 0.0;
    cmdY = avoidDir * AUTO_STRAFE;
    cmdW = avoidDir * AUTO_TURN;
    
    // Check if we can return to cruise
    // Need: (1) minimum avoid time elapsed, AND (2) clear for N frames
    bool timeOk = (now - avoidStartMs >= AVOID_MS);
    
    if (newSensorFrame) {
      if (pathClearConfirmed) {
        clearFrameCount++;
      } else {
        clearFrameCount = 0;
      }
    }
    
    bool clearOk = (clearFrameCount >= CLEAR_FRAMES);
    
    if (timeOk && clearOk) {
      autoState = AUTO_CRUISE;
      clearFrameCount = 0;
      lastAvoidEndMs = now;
    }
  }
}

void handleSerial() {
  if (!anyInputAvailable()) return;
  char cmd = (char)readAnyInput();
  
  switch (cmd) {
    case '0':  // OFF - servos disabled
      robotMode = MODE_OFF;
      motionEnabled = false;
      cmdX = cmdY = cmdW = 0.0;
      cmdX_g = cmdY_g = cmdW_g = 0.0;
      cmdXsafe = cmdYsafe = cmdWsafe = 0.0;
      cmdXexec = cmdYexec = cmdWexec = 0.0;
      gaitBlend = 0.0;
      // Covers every channel on both boards, not just enabled legs.
      deenergizeAllServos();
      out.println("MODE: OFF (servos unpowered)");
      break;
    case '1':  // STANCE - hold position with IMU leveling
      if (gaitFaultLatched) {
        out.println("STANCE BLOCKED: gait fault latched; use R to inspect/reset");
        break;
      }
      cmdX = cmdY = cmdW = 0.0;
      robotMode = MODE_STANCE;
      motionEnabled = true;
      energizeServos();
      out.println("MODE: STANCE (hold position)");
      break;
    case '2':  // WALK - full gait
      if (gaitFaultLatched) {
        out.println("WALK BLOCKED: gait fault latched; use R to inspect/reset");
        break;
      }
      if (!linkFresh()) {
        out.println("WALK BLOCKED: no fresh controller heartbeat");
        break;
      }
      if (!walkHeightSafe()) {
        out.print("WALK BLOCKED: REST_Z must be ");
        out.print(WALK_REST_Z_MIN, 0);
        out.print(" to ");
        out.print(WALK_REST_Z_MAX, 0);
        out.println(" mm; use U/J while supported");
        break;
      }
      robotMode = MODE_WALK;
      motionEnabled = true;
      energizeServos();
      startTime = millis();
      out.println("MODE: WALK");
      break;
    case '6':  // AUTO - autonomous navigation
      if (gaitFaultLatched) {
        out.println("AUTO BLOCKED: gait fault latched; use R to inspect/reset");
        break;
      }
      if (!linkFresh()) {
        out.println("AUTO BLOCKED: no fresh controller heartbeat");
        break;
      }
      if (!walkHeightSafe()) {
        out.print("AUTO BLOCKED: REST_Z must be ");
        out.print(WALK_REST_Z_MIN, 0);
        out.print(" to ");
        out.print(WALK_REST_Z_MAX, 0);
        out.println(" mm");
        break;
      }
      if (!imuFresh()) {
        out.println("AUTO BLOCKED: IMU data missing or stale");
        break;
      }
      if (!tofControlReady()) {
        out.println("AUTO BLOCKED: all four ToF readings must be fresh and valid");
        break;
      }
      robotMode = MODE_AUTO;
      motionEnabled = true;
      energizeServos();
      cmdX = cmdY = cmdW = 0.0;
      autoState = AUTO_CRUISE;
      clearFrameCount = 0;
      stopLatched = false;
      stopClearFrameCount = 0;
      for (int i = 0; i < 4; i++) sensorStopCount[i] = 0;
      startTime = millis();
      out.println("MODE: AUTO (autonomous navigation)");
      break;
    case '3': {
      // Leveling test mode - no gait, just IMU compensation
      robotMode = MODE_OFF;
      motionEnabled = false;
      deenergizeAllServos();
      out.println("LEVEL TEST MODE - tilt robot to see compensation");
      out.print("IMU OK: "); out.println(imuOK ? "YES" : "NO");
      out.println("Press any key to exit");
      
      // Clear serial buffer thoroughly
      delay(50);
      drainAnyInput();

      energizeServos();
      out.println("Starting level loop...");
      bool levelLinkLost = false;

      {
        unsigned long lastPrint = 0;  // Local variable, not static
        // operatorKeyWaiting(), not anyInputAvailable(): with a control app
        // connected the 150 ms heartbeat counted as the exit key and ended
        // this test almost as soon as it started.
        while (!operatorKeyWaiting()) {
          if (linkArmed && !linkLost &&
              millis() - lastHeartbeatMs > LINK_TIMEOUT_MS) {
            linkLost = true;
            levelLinkLost = true;
            out.println("LEVEL TEST ABORTED - controller heartbeat lost");
            break;
          }
          unsigned long now = millis();
          dtSec = (now - lastTime) / 1000.0;
          dtSec = constrain(dtSec, 0.001, 0.05);
          lastTime = now;
          
          // Read IMU
          if (imuOK) {
            if (imu.wasReset()) imu.enableRotationVector(20);
            if (imu.getSensorEvent() && imu.getSensorEventID() == SENSOR_REPORTID_ROTATION_VECTOR) {
              float rawRoll = imu.getRoll() * RAD_TO_DEG;
              float rawPitch = imu.getPitch() * RAD_TO_DEG;
              if (rawRoll > 90) rawRoll -= 180;
              else if (rawRoll < -90) rawRoll += 180;
              imuRoll = rawRoll;
              imuPitch = rawPitch;
            }
          }
          
          // Apply leveling to all legs at rest position
          float debugDeltaZ = 0;
          for (int i = 0; i < 6; i++) {
            if (!legs[i].enabled) continue;
            
            float footZ = REST_Z;
            
            // IMU leveling - adjust Z to level the body
            // IMU axes are swapped: Roll = forward/back, Pitch = left/right
            float pitchRad = imuPitch * DEG_TO_RAD;
            float rollRad = imuRoll * DEG_TO_RAD;
            float deltaZ = legs[i].bodyX * sin(rollRad) + legs[i].bodyY * sin(pitchRad);
            // Use the SAME gain and travel limit as real leveling. These were
            // hardcoded to 0.5 and 20mm, so this test validated a controller the
            // robot never actually runs -- the walking path uses 0.4 and 15mm.
            // There is no gait here, so the stance gain is the right analog.
            deltaZ *= LEVEL_GAIN_STANCE;
            deltaZ = constrain(deltaZ, -LEVEL_MAX_DZ_MM, LEVEL_MAX_DZ_MM);
            footZ += deltaZ;
            if (i == 0) debugDeltaZ = deltaZ;  // Save LF deltaZ for debug
            
            // IK at the ACTIVE GAIT's foot radius, not the calibration radius,
            // so this test exercises the pose the robot will really stand in.
            float alpha, thetaF, thetaT;
            computeIK(restRadius, 0.0, footZ, alpha, thetaF, thetaT);
            
            if (!isnan(alpha) && !isnan(thetaF) && !isnan(thetaT)) {
              float coxaDeg = 90.0 + (alpha - legs[i].alphaNeutral);
              float femurDeg = 90.0 + (thetaF - legs[i].fNeutral);
              float tibiaDeg = 90.0 + (thetaT - legs[i].tNeutral);
              
              // Direct write - bypass slew and deadband for testing.
              // Joint direction must be applied here too: this path skips
              // writeLeg(), so without it the level test would drive the femur
              // and tibia opposite to every other mode.
              Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
              float coxaCmd = legs[i].invertCoxa ? (180.0 - coxaDeg) : coxaDeg;
              float fDev = femurDeg - 90.0;
              float tDev = tibiaDeg - 90.0;
              femurDeg = 90.0 + (legs[i].invertFemur ? -fDev : fDev);
              tibiaDeg = 90.0 + (legs[i].invertTibia ? -tDev : tDev);
              writeServo(pca, legs[i].ch[J_COXA], coxaCmd + legs[i].trimCoxa);
              writeServo(pca, legs[i].ch[J_FEMUR], femurDeg + legs[i].trimFemur);
              writeServo(pca, legs[i].ch[J_TIBIA], tibiaDeg + legs[i].trimTibia);
              
              // Record what was actually SENT: trim included and clamped the
              // same way writeServo() clamps. Storing the raw pre-trim,
              // pre-clamp value let a later 'D' diag print report an angle
              // outside [SERVO_MIN_SAFE, SERVO_MAX_SAFE] that the hardware
              // never received, and left writeLeg()'s slew starting from a
              // position the servo was not actually at.
              legs[i].cmdCoxa  = constrain(coxaCmd  + legs[i].trimCoxa,  SERVO_MIN_SAFE, SERVO_MAX_SAFE);
              legs[i].cmdFemur = constrain(femurDeg + legs[i].trimFemur, SERVO_MIN_SAFE, SERVO_MAX_SAFE);
              legs[i].cmdTibia = constrain(tibiaDeg + legs[i].trimTibia, SERVO_MIN_SAFE, SERVO_MAX_SAFE);
            }
          }
          
          // Print status with deltaZ
          if (now - lastPrint > 200) {
            lastPrint = now;
            out.print("P:"); out.print(imuPitch, 1);
            out.print(" R:"); out.print(imuRoll, 1);
            out.print(" dZ:"); out.print(debugDeltaZ, 1);
            out.print(" | LF F:"); out.print(legs[0].cmdFemur, 1);
            out.print(" LR F:"); out.print(legs[2].cmdFemur, 1);
            out.print(" | RF F:"); out.print(legs[3].cmdFemur, 1);
            out.print(" RR F:"); out.println(legs[5].cmdFemur, 1);
          }
          delay(20);
        }
      }
      if (!levelLinkLost) takeOperatorKey();  // Clear the exit key
      // Leave nothing holding. Exiting a test used to leave all 18 servos
      // energized against whatever they were last commanded to.
      deenergizeAllServos();
      out.println("EXIT LEVEL TEST (servos unpowered)");
      break;
    }
    case 'r':
    case 'R':
      // Smooth reset to 90 degrees
      robotMode = MODE_OFF;
      motionEnabled = false;
      energizeServos();
      out.println("RESET (smooth)");
      {
        bool resetAborted = false;
        // Gradually move to 90 over ~1 second
        for (int step = 0; step < 50; step++) {
          float t = (step + 1) / 50.0;
          t = t * t * (3.0 - 2.0 * t);  // Smooth step
          for (int i = 0; i < 6; i++) {
            if (!legs[i].enabled) continue;
            Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
            float targetCoxa = 90.0;
            float targetFemur = 90.0;
            float targetTibia = 90.0 + legs[i].trimTibia;
            
            float coxa = legs[i].cmdCoxa + t * (targetCoxa - legs[i].cmdCoxa);
            float femur = legs[i].cmdFemur + t * (targetFemur - legs[i].cmdFemur);
            float tibia = legs[i].cmdTibia + t * (targetTibia - legs[i].cmdTibia);
            
            writeServo(pca, legs[i].ch[J_COXA], coxa);
            writeServo(pca, legs[i].ch[J_FEMUR], femur);
            writeServo(pca, legs[i].ch[J_TIBIA], tibia);
          }
          if (!diagnosticWait(20)) {
            resetAborted = true;
            break;
          }
        }
        if (!resetAborted) {
          // Set final values
          for (int i = 0; i < 6; i++) {
            legs[i].cmdCoxa = 90.0;
            legs[i].cmdFemur = 90.0;
            legs[i].cmdTibia = 90.0 + legs[i].trimTibia;
            legs[i].outputsValid = true;
          }
          gaitFaultLatched = false;
          out.println("RESET COMPLETE - gait fault cleared");
        }
        cmdX = cmdY = cmdW = 0.0;
        cmdXexec = cmdYexec = cmdWexec = 0.0;
        gaitBlend = 0.0;
        deenergizeAllServos();
      }
      break;
    case 'd':
    case 'D':
      {
        out.println("\n=== DIAG ===");
        const char* names[] = {"LF", "LM", "LR", "RF", "RM", "RR"};
        for (int i = 0; i < 6; i++) {
          out.print(names[i]);
          out.print(" C:"); out.print(legs[i].cmdCoxa, 1);
          out.print(" F:"); out.print(legs[i].cmdFemur, 1);
          out.print(" T:"); out.println(legs[i].cmdTibia, 1);
        }
      }
      break;
    case '+':
      // Increase tibia trim (feet outward)
      if (robotMode != MODE_STANCE || gaitFaultLatched) {
        out.println("TRIM BLOCKED: enter a healthy supported STANCE first");
        break;
      }
      for (int i = 0; i < 6; i++) {
        legs[i].trimTibia = constrain(legs[i].trimTibia + 5.0,
                                     -TRIM_TIBIA_LIMIT, TRIM_TIBIA_LIMIT);
        if (legs[i].enabled) {
          Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
          writeServo(pca, legs[i].ch[J_TIBIA], 90.0 + legs[i].trimTibia);
        }
      }
      out.print("Tibia trim: "); out.println(legs[0].trimTibia);
      break;
    case '-':
      // Decrease tibia trim (feet inward)
      if (robotMode != MODE_STANCE || gaitFaultLatched) {
        out.println("TRIM BLOCKED: enter a healthy supported STANCE first");
        break;
      }
      for (int i = 0; i < 6; i++) {
        legs[i].trimTibia = constrain(legs[i].trimTibia - 5.0,
                                     -TRIM_TIBIA_LIMIT, TRIM_TIBIA_LIMIT);
        if (legs[i].enabled) {
          Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
          writeServo(pca, legs[i].ch[J_TIBIA], 90.0 + legs[i].trimTibia);
        }
      }
      out.print("Tibia trim: "); out.println(legs[0].trimTibia);
      break;
    // These two have a long history of being backwards, in two separate ways.
    //
    // First fix (2026-08-01): the arithmetic itself was reversed -- 'u' claimed
    // to raise the body but made REST_Z LESS negative, folding the leg. That is
    // the change these lines already carry.
    //
    // Second fix (2026-08-08): the arithmetic was then right but the ROBOT
    // still did the opposite, because the femur and tibia servos ran backwards
    // relative to computeIK(). So 'u' correctly asked the foot to reach down and
    // the hardware folded the leg up anyway. Fixed at the source with
    // invertFemur/invertTibia in writeLeg(), not by reversing these lines again
    // -- reversing them a second time would have buried a third compensating
    // error on top of the other two.
    case 'u':
    case 'U':
      if (robotMode == MODE_WALK || robotMode == MODE_AUTO) {
        out.println("HEIGHT BLOCKED: select STANCE or OFF first");
        break;
      }
      // Raise body: foot reaches further down, so REST_Z gets MORE negative.
      REST_Z = constrain(REST_Z - REST_Z_STEP, REST_Z_MIN, REST_Z_MAX);
      out.print("REST_Z: "); out.print(REST_Z);
      out.println(REST_Z <= REST_Z_MIN ? "  (body higher - AT LIMIT)" : "  (body higher)");
      break;
    case 'j':
    case 'J':
      if (robotMode == MODE_WALK || robotMode == MODE_AUTO) {
        out.println("HEIGHT BLOCKED: select STANCE or OFF first");
        break;
      }
      // Lower body: foot rises toward the pivot, so REST_Z gets LESS negative.
      REST_Z = constrain(REST_Z + REST_Z_STEP, REST_Z_MIN, REST_Z_MAX);
      out.print("REST_Z: "); out.print(REST_Z);
      out.println(REST_Z >= REST_Z_MAX ? "  (body lower - AT LIMIT)" : "  (body lower)");
      break;
    
    // Planar motion controls (w/s=fwd/back, a/f=strafe, q/e=turn)
    case 'w':  // Forward
      cmdX = clamp1(cmdX + CMD_STEP);
      printCmds();
      break;
    case 's':  // Backward
      cmdX = clamp1(cmdX - CMD_STEP);
      printCmds();
      break;
    case 'a':  // Strafe left
      cmdY = clamp1(cmdY + CMD_STEP);
      printCmds();
      break;
    case 'f':  // Strafe right
      cmdY = clamp1(cmdY - CMD_STEP);
      printCmds();
      break;
    case 'q':  // Turn CCW (left)
      cmdW = clamp1(cmdW + CMD_STEP);
      printCmds();
      break;
    case 'e':  // Turn CW (right)
      cmdW = clamp1(cmdW - CMD_STEP);
      printCmds();
      break;
    case 'H':  // Heartbeat from a control app -- see the watchdog notes above.
      noteHeartbeat();
      break;
    case 'x':  // Zero all commands
      cmdX = 0.0; cmdY = 0.0; cmdW = 0.0;
      out.println("cmd ZERO");
      break;
    case 'p':  // Print current commands
      printCmds();
      break;
    case 'v':  // Snapshot: print vx/vy for all 6 legs
      {
        out.println("=== VX/VY SNAPSHOT ===");
        printCmds();
        const char* names[] = {"LF", "LM", "LR", "RF", "RM", "RR"};
        for (int i = 0; i < 6; i++) {
          float vx = cmdX + cmdW * TURN_SIGN * TURN_GAIN * (-legs[i].bodyY / BODY_RADIUS);
          float vy = cmdY + cmdW * TURN_SIGN * TURN_GAIN * ( legs[i].bodyX / BODY_RADIUS);
          float mag = sqrt(vx * vx + vy * vy);
          if (mag > 1.0) { vx /= mag; vy /= mag; }
          out.print(names[i]);
          out.print(" mount:"); out.print(legs[i].mountAngle, 0);
          out.print(" bX:"); out.print(legs[i].bodyX, 1);
          out.print(" bY:"); out.print(legs[i].bodyY, 1);
          out.print(" vx:"); out.print(vx, 2);
          out.print(" vy:"); out.println(vy, 2);
        }
        out.println("Expected for cmdW=1 only:");
        out.println("  RF(-0.30,+0.52) RM(-0.60,0) RR(-0.30,-0.52)");
        out.println("  LF(+0.30,+0.52) LM(+0.60,0) LR(+0.30,-0.52)");
      }
      break;
    case 'L':  // Bounded debug capture (5s or 200 lines) - ToF + stride info
      tofDebugEndTime = millis() + DEBUG_WINDOW_MS;
      tofDebugLineCount = 0;
      out.println("--- DEBUG CAPTURE START (5s/200 lines) ---");
      break;
    case 'g':  // Print ToF status snapshot
      {
        out.println("=== TOF STATUS ===");
        const char* tnames[] = {"T1(inR)", "T2(outR)", "T3(inL)", "T4(outL)"};
        for (int i = 0; i < 4; i++) {
          out.print(tnames[i]); out.print(": ");
          if (tofOK[i]) {
            out.print("raw="); out.print((int)tofRaw[i]);
            out.print(" filt="); out.print((int)tofFilt[i]);
            out.print(" reads="); out.println(tofReadCount[i]);
          } else {
            out.println("FAIL");
          }
        }
        float dF = min(min(tofFilt[0], tofFilt[1]), min(tofFilt[2], tofFilt[3]));
        out.print("dF="); out.print((int)dF);
        out.print(" cmdX:"); out.print(cmdX, 2);
        out.print("->"); out.print(cmdXsafe, 2);
        out.print(" cmdW:"); out.print(cmdW, 2);
        out.print("->"); out.println(cmdWsafe, 2);
        out.println("Press G for blocking read test, T to reinit sensors");
      }
      break;
    case 'G':  // ToF BLOCKING READ TEST - verify sensors work
      {
        out.println("=== TOF BLOCKING READ TEST ===");
        out.println("Reading each sensor with blocking read...");
        const char* tnames[] = {"T1(inR)", "T2(outR)", "T3(inL)", "T4(outL)"};
        for (int i = 0; i < 4; i++) {
          out.print(tnames[i]); out.print(": ");
          if (tofOK[i]) {
            // Do a blocking read (wait for data)
            uint16_t dist = tof[i].read();  // Blocking read
            out.print(dist); out.println(" mm");
          } else {
            out.println("NOT INITIALIZED");
          }
        }
        out.println("Place hand over sensors and press G again to compare.");
      }
      break;
    case 'T':  // ToF REINIT - restart sensors
      {
        out.println("=== TOF REINIT ===");
        // Stop all sensors first
        for (int i = 0; i < 4; i++) {
          if (tofOK[i]) {
            tof[i].stopContinuous();
          }
          digitalWrite(TOF_XSHUT[i], LOW);
          tofOK[i] = false;
        }
        delay(50);
        
        // Reinitialize
        tofInit();
        out.println("ToF reinit complete. Press G to test.");
      }
      break;
    case '4':  // LEG ID TEST - cycle each leg one at a time
      {
        bool aborted = false;
        robotMode = MODE_OFF;
        motionEnabled = false;
        deenergizeAllServos();
        energizeServos();
        out.println("\n=== LEG ID TEST ===");
        out.println("Support the chassis. Each leg lifts for 1s.");
        out.println("Verify the physical leg matches the name.\n");
        
        const char* names[] = {"LF", "LM", "LR", "RF", "RM", "RR"};
        
        // First, center all legs
        for (int i = 0; i < 6; i++) {
          Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
          writeServo(pca, legs[i].ch[J_COXA], 90.0);
          writeServo(pca, legs[i].ch[J_FEMUR], 90.0);
          writeServo(pca, legs[i].ch[J_TIBIA], 90.0);
        }
        if (!diagnosticWait(500)) aborted = true;
        
        // Test each leg
        for (int i = 0; i < 6 && !aborted; i++) {
          Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
          
          out.print(">>> "); out.print(names[i]);
          out.print(" | PCA:0x"); out.print(legs[i].isLeft ? 0x41 : 0x40, HEX);
          out.print(" | CH: C="); out.print(legs[i].ch[J_COXA]);
          out.print(" F="); out.print(legs[i].ch[J_FEMUR]);
          out.print(" T="); out.print(legs[i].ch[J_TIBIA]);
          out.print(" | mount="); out.print(legs[i].mountAngle, 0);
          out.println("°");
          
          // Lift: move femur to raise leg (smaller angle = leg up for typical mounting)
          writeServo(pca, legs[i].ch[J_FEMUR], 60.0);
          if (!diagnosticWait(1000)) aborted = true;
          
          // Return to neutral
          writeServo(pca, legs[i].ch[J_FEMUR], 90.0);
          if (!aborted && !diagnosticWait(500)) aborted = true;
        }
        
        deenergizeAllServos();
        if (!aborted) {
          out.println("\n=== LEG ID TEST COMPLETE (servos unpowered) ===");
          out.println("Did each leg name match the physical leg that moved?");
          out.println("Record it in HARDWARE_LOG.md.");
        }
      }
      break;
    case '5':  // JOINT CHANNEL TEST - jog individual joints on selected leg
      {
        bool aborted = false;
        robotMode = MODE_OFF;
        motionEnabled = false;
        deenergizeAllServos();
        out.println("\n=== JOINT CHANNEL TEST ===");
        out.println("Support the chassis, feet clear of the ground.");
        out.println("Select leg: 0=LF 1=LM 2=LR 3=RF 4=RM 5=RR");
        out.println("Waiting for input...");
        
        // Wait for leg selection. takeOperatorKey() skips heartbeats -- a
        // control app's 'H' used to land here and read as an invalid leg.
        char legChar = (char)takeOperatorKey();
        int legIdx = legChar - '0';
        
        if (legIdx < 0 || legIdx > 5) {
          out.println("Invalid leg. Aborting.");
          break;   // nothing energized yet, so nothing to shut down
        }

        // Only energize once a valid leg is chosen.
        energizeServos();
        
        const char* names[] = {"LF", "LM", "LR", "RF", "RM", "RR"};
        const char* jointNames[] = {"COXA", "FEMUR", "TIBIA"};
        
        Adafruit_PWMServoDriver &pca = legs[legIdx].isLeft ? pcaLeft : pcaRight;
        
        out.print("\nTesting leg: "); out.println(names[legIdx]);
        out.print("PCA: 0x"); out.println(legs[legIdx].isLeft ? 0x41 : 0x40, HEX);
        
        // Center all joints first
        writeServo(pca, legs[legIdx].ch[J_COXA], 90.0);
        writeServo(pca, legs[legIdx].ch[J_FEMUR], 90.0);
        writeServo(pca, legs[legIdx].ch[J_TIBIA], 90.0);
        if (!diagnosticWait(500)) aborted = true;
        
        // Test each joint
        for (int j = 0; j < 3 && !aborted; j++) {
          out.print("\n>>> "); out.print(jointNames[j]);
          out.print(" (channel "); out.print(legs[legIdx].ch[j]);
          out.println(") +15° for 1s");
          
          writeServo(pca, legs[legIdx].ch[j], 105.0);  // +15 from neutral
          if (!diagnosticWait(1000)) aborted = true;
          
          writeServo(pca, legs[legIdx].ch[j], 90.0);   // back to neutral
          if (!aborted && !diagnosticWait(500)) aborted = true;
        }
        
        deenergizeAllServos();
        if (!aborted) {
          out.println("\n=== JOINT CHANNEL TEST COMPLETE (servos unpowered) ===");
          out.println("Verify:");
          out.println("  COXA  -> leg swings forward/back (horizontal)");
          out.println("  FEMUR -> leg lifts up/down (raises knee)");
          out.println("  TIBIA -> foot extends in/out (lower leg)");
          out.println("If wrong joint moved, channels are swapped.");
        }
      }
      break;
    case '7':  // SINGLE LEG SWING TEST - settles the Z_LIFT_SIGN question
      {
        // AGENTS.md forbids resolving the swing direction by argument: it has
        // to be watched on an unloaded leg. This drives ONE leg slowly through
        // the REAL footTrajectory() -- the same code the robot walks with, not
        // a copy -- so what you see is exactly what walking will do.
        //
        // Fore/aft motion is deliberately suppressed (foot held at its rest
        // X/Y). Only the vertical part of the swing runs, so "up" or "down" is
        // unambiguous rather than being mixed with a forward sweep.
        robotMode = MODE_OFF;
        motionEnabled = false;
        deenergizeAllServos();

        out.println("\n=== SINGLE LEG SWING TEST ===");
        out.println("Answers the one question blocking walking: does the swing");
        out.println("foot LIFT, or press DOWN into the ground?");
        out.println();
        out.println("SUPPORT THE CHASSIS. The foot must hang clear of the ground");
        out.println("or you will not be able to see which way it moves.");
        out.println();
        out.print("Z_LIFT_SIGN is currently ");
        out.println(Z_LIFT_SIGN, 0);
        out.println("  +1 means the code intends to LIFT the foot 30mm");
        out.println("  -1 means the code intends to push it DOWN 30mm");
        out.println("This is now a REGRESSION CHECK, not an open question: with");
        out.println("invertFemur/invertTibia set, +1 must lift. If it presses");
        out.println("down, the joint direction fix is wrong -- do NOT just flip");
        out.println("the sign back, that recreates the old cancelling-errors bug.");
        out.println();
        out.println("Select leg: 0=LF 1=LM 2=LR 3=RF 4=RM 5=RR (any other key aborts)");

        int legIdx = takeOperatorKey() - '0';
        if (legIdx < 0 || legIdx > 5) { out.println("Aborted."); break; }

        out.print("Testing ");
        const char* nm[] = {"LF","LM","LR","RF","RM","RR"};
        out.println(nm[legIdx]);
        out.println("Press 'y' when the chassis is supported and feet are clear.");

        if ((char)takeOperatorKey() != 'y') { out.println("Aborted."); break; }

        Leg &L = legs[legIdx];
        energizeServos();
        out.println("\nMoving slowly through one swing. Watch the foot.\n");

        const unsigned long DUR_MS = 12000;   // slow enough to watch properly
        const float swingFrac = 1.0 - STANCE_FRAC;
        unsigned long t0 = millis();
        unsigned long lastPrint = 0;
        float zMin = REST_Z, zMax = REST_Z;
        bool aborted = false;

        dtSec = 0.02;   // writeLeg()'s slew limiter needs a sane step here
        while (millis() - t0 < DUR_MS) {
          float u = (float)(millis() - t0) / (float)DUR_MS;
          float localPhase = u * swingFrac;      // stay within the swing portion

          float strideS, footZ;
          footTrajectory(localPhase, 1.0, strideS, footZ);
          if (footZ < zMin) zMin = footZ;
          if (footZ > zMax) zMax = footZ;

          // Rest X/Y: vertical motion only, so the direction is unmistakable.
          // Uses the active gait's foot radius and lift height.
          float alpha, thetaF, thetaT;
          computeIK(restRadius, 0.0, footZ, alpha, thetaF, thetaT);
          if (!isnan(alpha) && !isnan(thetaF) && !isnan(thetaT)) {
            writeLeg(L,
                     90.0 + (alpha  - L.alphaNeutral),
                     90.0 + (thetaF - L.fNeutral),
                     90.0 + (thetaT - L.tNeutral));
          }

          if (millis() - lastPrint >= 750) {
            lastPrint = millis();
            float d = footZ - REST_Z;
            out.print("  footZ ");
            out.print(footZ, 1);
            out.print("  (rest ");
            out.print(REST_Z, 1);
            out.print(", offset ");
            out.print(d, 1);
            out.print("mm ");
            out.print(d > 0.5 ? "UP" : (d < -0.5 ? "DOWN" : "--"));
            out.println(")");
          }
          if (!diagnosticWait(20)) {
            aborted = true;
            break;
          }
        }

        // Settle back to the rest pose before releasing, so the leg is not left
        // mid-swing when it goes limp.
        {
          float alpha, thetaF, thetaT;
          computeIK(restRadius, 0.0, REST_Z, alpha, thetaF, thetaT);
          writeLeg(L,
                   90.0 + (alpha  - L.alphaNeutral),
                   90.0 + (thetaF - L.fNeutral),
                   90.0 + (thetaT - L.tNeutral));
          if (!aborted) diagnosticWait(400);
        }
        deenergizeAllServos();

        if (aborted) break;

        out.println("\n=== SWING TEST COMPLETE (servos unpowered) ===");
        out.print("Commanded foot height ranged ");
        out.print(zMin, 1);
        out.print(" to ");
        out.print(zMax, 1);
        out.print(" mm (rest is ");
        out.print(REST_Z, 1);
        out.println(")");
        out.println();
        out.println("WHAT DID YOU SEE?");
        out.println("  Foot LIFTED  -> correct. Joint directions and Z_LIFT_SIGN");
        out.println("     now agree with each other AND with the hardware.");
        out.println("  Foot PRESSED DOWN -> the joint direction fix is wrong.");
        out.println("     Recheck invertFemur/invertTibia with mode 5. Do NOT");
        out.println("     flip Z_LIFT_SIGN back on its own: -1 with corrected");
        out.println("     joints drives the foot into the ground, and -1 with");
        out.println("     uncorrected joints is the old bug where two errors");
        out.println("     cancelled and no doc matched the robot.");
        out.println();
        out.println("Record the answer in HARDWARE_LOG.md step 4.");
      }
      break;

    case '8':  // SELECT WAVE GAIT - the only gait this robot can actually hold
      if (robotMode == MODE_WALK || robotMode == MODE_AUTO) {
        out.println("GAIT BLOCKED: select OFF or STANCE first");
        break;
      }
      applyGait(GAIT_WAVE, true);
      break;

    case '9':  // SELECT TRIPOD GAIT - gated, exceeds servo stall torque
      {
        if (robotMode == MODE_WALK || robotMode == MODE_AUTO) {
          out.println("GAIT BLOCKED: select OFF or STANCE first");
          break;
        }
        // Not a formality. At the measured 1.34 kg this gait stands on three
        // feet for 40% of every cycle and asks the femur for 162% of MG90S
        // stall. A stalled MG90S pulls about an amp and heats until something
        // gives; this robot has already lost coxa servos that way.
        out.println("\n*** TRIPOD GAIT WARNING ***");
        out.println("Measured mass 1.34 kg. Three feet down for 40% of the cycle:");
        out.println("  femur 0.351 N.m vs 0.216 N.m stall  = 162%");
        out.println("  femur 385 deg/s vs 220 deg/s cap    = will not track");
        out.println("  tibia 304 deg/s vs 260 deg/s cap");
        out.println("The servos cannot hold this. Expect stall heating.");
        out.println("Press 'y' to select it anyway, any other key to cancel.");
        if ((char)takeOperatorKey() != 'y') {
          out.println("Cancelled - staying on the current gait.");
          break;
        }
        applyGait(GAIT_TRIPOD, true);
      }
      break;
  }
}

void loop() {
  handleSerial();

  // Before anything acts on cmdX/Y/W: if a controller was talking to us and has
  // gone quiet, stop. Runs ahead of MODE_OFF's early return so a stale link is
  // caught even while parked.
  checkLink();
  
  // Compute dtSec first so filters use current value
  unsigned long now = millis();
  dtSec = (now - lastTime) / 1000.0;
  dtSec = constrain(dtSec, 0.001, 0.05);
  lastTime = now;
  
  // Read IMU
  if (imuOK) {
    if (imu.wasReset()) {
      imu.enableRotationVector(20);
    }
    if (imu.getSensorEvent() && imu.getSensorEventID() == SENSOR_REPORTID_ROTATION_VECTOR) {
      float rawRoll = imu.getRoll() * RAD_TO_DEG;
      float rawPitch = imu.getPitch() * RAD_TO_DEG;
      
      // Correct for IMU mounting orientation
      // Roll is offset by ~180°, normalize to -180 to +180
      if (rawRoll > 90) rawRoll -= 180;
      else if (rawRoll < -90) rawRoll += 180;
      
      // Store raw values
      imuRoll = rawRoll;
      imuPitch = rawPitch;
      imuLastUpdateMs = now;  // Freshness stamp -- see imuFresh()
      
      // Update filtered values
      if (!imuFiltInit) {
        imuRollFilt = imuRoll;
        imuPitchFilt = imuPitch;
        imuFiltInit = true;
      } else {
        imuRollFilt = lpfUpdate(imuRoll, imuRollFilt, IMU_LPF_TAU_SEC, dtSec);
        imuPitchFilt = lpfUpdate(imuPitch, imuPitchFilt, IMU_LPF_TAU_SEC, dtSec);
      }
    }
  }

  // Keep the asynchronous range sensors warm even while servo power is off.
  // AUTO admission can then decide from current measurements instead of either
  // accepting stale boot values or waiting blind after the mode key is pressed.
  tofUpdate();
  
  if (robotMode == MODE_OFF) {
    // Do nothing - servos are disabled
    delay(50);
    return;
  }
  
  // ==================== COMMAND PIPELINE ====================
  // (cmdX,cmdY,cmdW)_user  [set by serial or prior auto-state update]
  //         |
  //         v
  //   applyGovernor()       [scale by IMU stability, panic hold]
  //         |
  //         v
  // (cmdX_g,cmdY_g,cmdW_g)  [governed commands]
  //         |
  //         v
  //  tofModifyCommands()    [apply braking & yaw avoidance]
  //         |
  //         v
  // (cmdXsafe,cmdYsafe,cmdWsafe)
  //         |
  //         v
  // updateExecutedMotion()  [ramp command and settle gait to six-foot stance]
  //         |
  //         v
  //    updateLeg()          [planar stride -> body->leg -> IMU dZ -> IK -> servos]
  // ===========================================================
  
  // Apply IMU stability governor (scales commands based on tilt)
  applyGovernor();

  // Modify commands based on obstacles
  tofModifyCommands();

  // Consume obstacle decisions only after tofModifyCommands() has classified
  // the newly completed sensor frame. Commands selected here enter the safety
  // pipeline on the next 12 ms loop; hard braking above already applies now.
  if (robotMode == MODE_AUTO) {
    runAutoMode();
  }

  updateExecutedMotion();
  
  if (robotMode == MODE_STANCE || robotMode == MODE_WALK || robotMode == MODE_AUTO) {
    // Phase keeps running while gaitBlend falls. Freezing three planted feet at
    // displaced stride targets, or dropping amplitude to zero in one frame,
    // makes them scrape or jerk. A zero command now smoothly brings all six
    // targets back to their common rest pose and removes swing lift.
    unsigned long elapsed = now - startTime;
    float globalPhase = (float)(elapsed % GAIT_PERIOD_MS) / GAIT_PERIOD_MS;
    float amp = gaitBlend;
    
    // Update all legs every cycle for smooth motion
    for (int i = 0; i < 6; i++) {
      updateLeg(legs[i], globalPhase, amp);
    }
  }
  
  delay(12);  // ~80Hz update rate for smoother motion
}
