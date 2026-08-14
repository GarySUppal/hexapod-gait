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

// Freshness tracking. Without this, a sensor that stops responding keeps its
// last value forever and a sensor that never initialised keeps its 2000 mm
// startup value — either way a dead sensor reads as open road.
unsigned long tofLastReadMs[4] = {0, 0, 0, 0};
const unsigned long TOF_STALE_MS = 200;  // ~6 missed samples at the 33 ms rate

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
int singleSensorCount = 0;  // Consecutive frames with only 1 sensor in stop zone

// Consecutive frames with a trusted sensor inside the stop zone. Auto mode uses
// this instead of the stop latch, so a one-frame glitch cannot trigger an avoid
// but a real obstacle still does within a few frames.
int obstacleFrames = 0;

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

const float REST_Y_MAG = 140.0;
float REST_Z = -75.0;  // Lower body for better ground contact (adjustable with U/J)

const float STEP_LENGTH = 65.0;  // Reduced to prevent front feet getting trapped
const float STEP_HEIGHT = 30.0;  // Increased base height
const float STANCE_FRAC = 0.75;
unsigned long GAIT_PERIOD_MS = 2200;  // Mutable for tuning
const float Z_LIFT_SIGN = -1.0;

const unsigned long RAMP_MS = 2000;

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
// Nearest trusted forward distance. This used to hold the SECOND-nearest, which
// made a narrow object seen by a single sensor invisible to auto mode.
float lastDmin = 999.0;

// IMU Stability Governor constants
const float T_OK = 5.0;         // Tilt below this = full speed (deg)
const float T_MAX = 12.0;       // Tilt above this = zero speed (deg)
const float T_PANIC = 16.0;     // Tilt above this = panic hold (deg)
const unsigned long PANIC_HOLD_MS = 600;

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

// Command-loss watchdog. A latched command must not outlive the link that set
// it: a serial or Bluetooth disconnect would otherwise leave the robot walking
// indefinitely. Any received byte refreshes the timer.
unsigned long lastCmdMs = 0;
const unsigned long CMD_TIMEOUT_MS = 2000;
bool cmdTimedOut = false;

// Body-height limits for the U/J keys. Leg reach is L_FEMUR + L_TIBIA =
// 166.18 mm; at the nominal 80 mm stance radius the leg is dead straight at
// 145.7 mm below the pivot, where knee torque peaks and control authority
// vanishes. Stay inside ~90% of full reach.
const float REST_Z_MIN = -125.0;
const float REST_Z_MAX = -40.0;

// Tibia trim limit for the +/- keys, kept well inside the 20-160 servo range.
const float TRIM_TIBIA_LIMIT = 45.0;
const float TURN_GAIN = 0.6; // Yaw contribution scale
const float TURN_SIGN = 1.0; // Flip if turning direction is reversed
const float CMD_X_SIGN = -1.0; // Flip X direction at command layer

// Forward declarations
float clamp1(float v);
void printCmds();
void applyGovernor();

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
};

Leg legs[6];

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

float ampScale() {
  unsigned long elapsed = millis() - startTime;
  if (elapsed >= RAMP_MS) return 1.0;
  return smooth5((float)elapsed / RAMP_MS);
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

void tofInit() {
  Serial.println("ToF init starting on Wire1...");
  
  // Set all XSHUT pins LOW to disable all sensors
  for (int i = 0; i < 4; i++) {
    pinMode(TOF_XSHUT[i], OUTPUT);
    digitalWrite(TOF_XSHUT[i], LOW);
  }
  delay(10);
  
  // Enable and initialize each sensor one at a time
  for (int i = 0; i < 4; i++) {
    Serial.print("  T"); Serial.print(i+1); Serial.print(" XSHUT pin "); Serial.print(TOF_XSHUT[i]); Serial.print("...");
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
      Serial.print(" OK @ 0x"); Serial.println(TOF_ADDR[i], HEX);
    } else {
      Serial.println(" FAIL");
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
    tofLastReadMs[i] = 0;
  }
  Serial.println("ToF init complete.");
}

void tofUpdate() {
  for (int i = 0; i < 4; i++) {
    if (!tofOK[i]) continue;
    
    if (tof[i].dataReady()) {
      uint16_t raw = tof[i].read(false);
      tofReadCount[i]++;  // Track successful reads
      tofLastReadMs[i] = millis();  // Freshness stamp — see tofValid()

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
}

// A sensor is trusted only if it initialised, has been seeded with a real
// sample, and has reported recently. Anything else contributes no information
// at all — it must never be able to claim the path ahead is clear.
bool tofValid(int i) {
  return tofOK[i] && tofFilterSeeded[i] &&
         (millis() - tofLastReadMs[i] < TOF_STALE_MS);
}

int tofValidCount() {
  int n = 0;
  for (int i = 0; i < 4; i++) if (tofValid(i)) n++;
  return n;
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
  
  // Collect the forward projections, but only from sensors we trust. An
  // untrusted sensor is dropped entirely rather than contributing its stale
  // "2000 mm, all clear": being blind in one direction is survivable, being
  // falsely confident is not.
  const float COS_A[4] = {COS_A1, COS_A2, COS_A3, COS_A4};
  const float SIN_A[4] = {SIN_A1, SIN_A2, SIN_A3, SIN_A4};

  float dFwd[4];
  bool  valid[4];
  int nValid = 0;
  for (int i = 0; i < 4; i++) {
    valid[i] = tofValid(i);
    dFwd[i] = valid[i] ? (tofFilt[i] * COS_A[i]) : 0.0;
    if (valid[i]) nValid++;
  }

  // ==================== BRAKE ON THE NEAREST OBSTACLE ====================
  // This used to discard the closest reading as an "outlier" whenever it was
  // under half the second-closest, then brake on the second-closest instead.
  // That made a narrow object seen by a single sensor — a chair or table leg —
  // invisible. Glitch rejection now lives entirely in the median-of-5 and the
  // persistence counters, which filter in time rather than across sensors that
  // are deliberately aimed in different directions.
  float d_min1 = 1e6;
  for (int i = 0; i < 4; i++) {
    if (valid[i] && dFwd[i] < d_min1) d_min1 = dFwd[i];
  }

  // Count trusted sensors inside the stop zone
  int N_stop = 0;
  for (int i = 0; i < 4; i++) {
    if (valid[i] && dFwd[i] <= D_STOP) N_stop++;
  }

  // With no trusted sensor the ToF system has no opinion: it neither brakes nor
  // claims clearance. Manual walking stays possible with dead sensors and a
  // human watching; auto mode refuses to run at all (see handleSerial and loop).
  float s = 1.0;
  if (nValid > 0) {
    s = constrain((d_min1 - D_STOP) / (D_SLOW - D_STOP), 0.0, 1.0);
  }

  // Persistence counter for the auto state machine
  if (nValid > 0 && d_min1 <= D_STOP) obstacleFrames++;
  else obstacleFrames = 0;
  
  // ==================== STOP LATCH ====================
  // Latch if: (N_stop >= 2) OR (N_stop == 1 persists for PERSIST_FRAMES)
  // Skip latching in AUTO mode - auto state machine handles avoidance
  if (!stopLatched && robotMode != MODE_AUTO) {
    if (N_stop >= 2) {
      stopLatched = true;
      singleSensorCount = 0;
    } else if (N_stop == 1) {
      singleSensorCount++;
      if (singleSensorCount >= PERSIST_FRAMES) {
        stopLatched = true;
        singleSensorCount = 0;
      }
    } else {
      singleSensorCount = 0;
    }
  }
  
  // Clear the latch only on positive evidence from trusted sensors: the nearest
  // trusted reading must itself be clear. A sensor that has gone stale cannot
  // vote to release a stop.
  // d_min1 is the nearest trusted reading, so requiring it to exceed D_CLEAR
  // already means every trusted sensor is clear. If all sensors have gone stale
  // the latch deliberately holds: having lost sight of the obstacle that caused
  // the stop is not evidence that it has gone away.
  if (stopLatched && nValid > 0 && d_min1 >= D_CLEAR) {
    stopLatched = false;
    singleSensorCount = 0;
  }
  
  // ==================== COMPUTE SIDE (always, for logging) ====================
  // side = sum of wi * sin(ai), over trusted sensors only. An untrusted sensor
  // sits at dFwd = 0, which would otherwise carry full weight and steer the
  // robot away from an obstacle that was never measured.
  float side = 0.0;
  for (int i = 0; i < 4; i++) {
    if (!valid[i]) continue;
    float w = constrain((D_SLOW - dFwd[i]) / (D_SLOW - D_STOP), 0.0, 1.0);
    side += w * SIN_A[i];
  }

  // Positive side = obstacle on left, negative = obstacle on right
  if (fabs(side) < SIDE_DEADBAND) side = 0.0;

  // Store for auto mode state machine
  lastSide = side;
  lastDmin = (nValid > 0) ? d_min1 : 999.0;
  
  // ==================== APPLY COMMANDS ====================
  // Use governed commands (cmdX_g, cmdY_g, cmdW_g) which have already been scaled by governor
  // In MODE_AUTO, don't let stopLatched zero commands - auto state machine handles recovery
  bool shouldStop = (stopLatched || panicHold) && (robotMode != MODE_AUTO);
  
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
    Serial.print("auto:"); Serial.print(autoStr);
    Serial.print(" nOK:"); Serial.print(nValid);
    Serial.print(" dmin:"); Serial.print((nValid > 0) ? (int)d_min1 : -1);
    Serial.print(" s:"); Serial.print(s, 2);
    Serial.print(" side:"); Serial.print(side, 2);
    Serial.print(" latch:"); Serial.print(stopLatched ? "Y" : "N");
    Serial.print(" usr:"); Serial.print(cmdX, 2); Serial.print(","); Serial.print(cmdY, 2); Serial.print(","); Serial.print(cmdW, 2);
    Serial.print(" saf:"); Serial.print(cmdXsafe, 2); Serial.print(","); Serial.print(cmdYsafe, 2); Serial.print(","); Serial.println(cmdWsafe, 2);
    
    if (millis() >= tofDebugEndTime || tofDebugLineCount >= DEBUG_MAX_LINES) {
      tofDebugEndTime = 0;
      Serial.println("--- DEBUG CAPTURE END ---");
    }
  }
}

void computeIK(float X, float Y, float Z, float &alpha, float &thetaF, float &thetaT) {
  alpha = atan2(Y, X) * RAD_TO_DEG;
  float r = hypot(X, Y) - L_COXA;
  if (r < 0) r = 0;
  float D = hypot(r, Z);
  float reach_min = fabs(L_FEMUR - L_TIBIA) + 0.01;
  float reach_max = L_FEMUR + L_TIBIA - 0.01;
  D = constrain(D, reach_min, reach_max);
  float cT = (sq(L_FEMUR) + sq(L_TIBIA) - sq(D)) / (2.0 * L_FEMUR * L_TIBIA);
  cT = constrain(cT, -1.0, 1.0);
  thetaT = 180.0 - acos(cT) * RAD_TO_DEG;
  float cF = (sq(L_FEMUR) + sq(D) - sq(L_TIBIA)) / (2.0 * L_FEMUR * D);
  cF = constrain(cF, -1.0, 1.0);
  thetaF = (atan2(Z, r) + acos(cF)) * RAD_TO_DEG;
}

// Returns stride scalar strideS in [-0.5, +0.5] and footZ
// strideS drives both strideX and strideY uniformly
// Swing: strideS goes -0.5 -> +0.5 (reset direction)
// Stance: strideS goes +0.5 -> -0.5 (push direction)
void footTrajectory(float localPhase, float amp, float &strideS, float &footZ) {
  float swingFrac = 1.0 - STANCE_FRAC;
  
  if (localPhase < swingFrac) {
    // Swing phase: strideS increases from -0.5 to +0.5
    float u = localPhase / swingFrac;
    strideS = -0.5 + smooth5(u);
    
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

void writeServo(Adafruit_PWMServoDriver &pca, uint8_t ch, float deg) {
  deg = constrain(deg, SERVO_MIN_SAFE, SERVO_MAX_SAFE);
  float pulseUs = SERVO_MIN_US + (deg / 180.0) * (SERVO_MAX_US - SERVO_MIN_US);
  uint16_t pulse = (uint16_t)((pulseUs * 4096.0) / 20000.0);
  pca.setPWM(ch, 0, pulse);
}

float applySlew(float target, float current, float maxRate, float dt) {
  float delta = target - current;
  float maxChange = maxRate * dt;
  if (fabs(delta) <= maxChange) return target;
  return current + (delta > 0 ? maxChange : -maxChange);
}

void writeLeg(Leg &leg, float coxa, float femur, float tibia) {
  if (!leg.enabled) return;
  
  Adafruit_PWMServoDriver &pca = leg.isLeft ? pcaLeft : pcaRight;
  
  float coxaCmd = leg.invertCoxa ? (180.0 - coxa) : coxa;
  coxaCmd += leg.trimCoxa;
  float femurCmd = femur + leg.trimFemur;
  float tibiaCmd = tibia + leg.trimTibia;
  
  // Apply safety limits
  coxaCmd = constrain(coxaCmd, SERVO_MIN_SAFE, SERVO_MAX_SAFE);
  femurCmd = constrain(femurCmd, SERVO_MIN_SAFE, SERVO_MAX_SAFE);
  tibiaCmd = constrain(tibiaCmd, SERVO_MIN_SAFE, SERVO_MAX_SAFE);
  
  // Apply slew rate limiting for smooth motion
  coxaCmd = applySlew(coxaCmd, leg.cmdCoxa, SLEW_COXA, dtSec);
  femurCmd = applySlew(femurCmd, leg.cmdFemur, SLEW_FEMUR, dtSec);
  tibiaCmd = applySlew(tibiaCmd, leg.cmdTibia, SLEW_TIBIA, dtSec);
  
  // Dead-band filter - only write if changed significantly
  if (fabs(coxaCmd - leg.cmdCoxa) > DEAD_BAND) {
    leg.cmdCoxa = coxaCmd;
    writeServo(pca, leg.ch[J_COXA], coxaCmd);
  }
  if (fabs(femurCmd - leg.cmdFemur) > DEAD_BAND) {
    leg.cmdFemur = femurCmd;
    writeServo(pca, leg.ch[J_FEMUR], femurCmd);
  }
  if (fabs(tibiaCmd - leg.cmdTibia) > DEAD_BAND) {
    leg.cmdTibia = tibiaCmd;
    writeServo(pca, leg.ch[J_TIBIA], tibiaCmd);
  }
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
  leg.trimTibia = 25.0;  // Angle feet outward
  leg.stepHeightMult = 1.0;
  leg.invertCoxa = false;
  
  float mountRad = mountAngle * DEG_TO_RAD;
  leg.mountCos = cos(mountRad);
  leg.mountSin = sin(mountRad);
  leg.restX = REST_Y_MAG * leg.mountCos;
  leg.restY = REST_Y_MAG * leg.mountSin;
  leg.restZ = REST_Z;
  
  // Body position of coxa pivot (for IMU leveling)
  leg.bodyX = BODY_RADIUS * leg.mountCos;
  leg.bodyY = BODY_RADIUS * leg.mountSin;
  
  // Compute neutral IK in leg frame (at rest: footX_leg=REST_Y_MAG, footY_leg=0)
  computeIK(REST_Y_MAG, 0.0, REST_Z, leg.alphaNeutral, leg.fNeutral, leg.tNeutral);
  
  leg.cmdCoxa = 90.0;
  leg.cmdFemur = 90.0;
  leg.cmdTibia = 90.0;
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
  float vx = cmdXsafe + cmdWsafe * TURN_SIGN * TURN_GAIN * (-leg.bodyY / BODY_RADIUS);
  float vy = cmdYsafe + cmdWsafe * TURN_SIGN * TURN_GAIN * ( leg.bodyX / BODY_RADIUS);
  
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
  float gainUsed = 0.0;
  float deltaZApplied = 0.0;
  if (imuOK && motionEnabled) {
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
    
    gainUsed = gain;
    deltaZApplied = deltaZ;
    footZ_leg += deltaZ;
  }
  
  // Solve IK in leg frame
  float alpha, thetaF, thetaT;
  computeIK(footX_leg, footY_leg, footZ_leg, alpha, thetaF, thetaT);
  
  // Check for NaN (invalid IK solution)
  if (isnan(alpha) || isnan(thetaF) || isnan(thetaT)) {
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
  delay(500);
  
  // Initialize IMU FIRST on Wire1
  Wire1.begin();
  Wire1.setClock(400000);
  delay(100);
  
  Serial.print("IMU init... ");
  if (imu.begin(0x4A, Wire1)) {
    imu.enableRotationVector(20);
    imuOK = true;
    Serial.println("OK");
  } else {
    Serial.println("FAILED (continuing without leveling)");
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
  Serial.println("ToF init...");
  tofInit();
  
  Serial.println("\n=== HEXAPOD v2.0 + IMU + ToF ===");
  
  // Phase offsets: front legs lead by 0.05 to lift before body pushes forward
  initLeg(legs[0], true,  CH_LF, FRONT,  -0.05, -30.0);   // LF - leads tripod A
  initLeg(legs[1], true,  CH_LM, MIDDLE, 0.5,   -90.0);   // LM
  initLeg(legs[2], true,  CH_LR, REAR,   0.0,   -150.0);  // LR
  initLeg(legs[3], false, CH_RF, FRONT,  0.45,  30.0);    // RF - leads tripod B
  initLeg(legs[4], false, CH_RM, MIDDLE, 0.0,   90.0);    // RM
  initLeg(legs[5], false, CH_RR, REAR,   0.5,   150.0);   // RR
  
  legs[4].enabled = true;   // RM - re-enabled with new servo
  legs[2].enabled = true;   // LR - re-enabled with new servo
  
  // Front legs lift higher to clear during forward motion
  legs[0].stepHeightMult = 1.5;  // LF
  legs[3].stepHeightMult = 1.5;  // RF
  
  for (int i = 0; i < 6; i++) {
    if (!legs[i].enabled) continue;  // Skip disabled legs
    Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
    
    writeServo(pca, legs[i].ch[J_COXA], 90.0);
    writeServo(pca, legs[i].ch[J_FEMUR], 90.0);
    writeServo(pca, legs[i].ch[J_TIBIA], 90.0);
    
    legs[i].cmdCoxa = 90.0;
    legs[i].cmdFemur = 90.0;
    legs[i].cmdTibia = 90.0;
  }
  
  Serial.println("Commands: 0=Off 1=Stance 2=Walk 3=LevelTest 4=LegID 5=JointTest 6=Auto");
  Serial.println("          R=Reset D=Diag +/-=Tibia U/J=Height");
  Serial.println("          w/s=Fwd/Back a/f=Strafe q/e=Turn x=Zero p=Print .=Heartbeat");
  Serial.println("          v=VxVy L=DebugCapture g=TofStatus G=TofTest T=TofReinit");
  
  // Initialize safe commands
  cmdXsafe = cmdX;
  cmdYsafe = cmdY;
  cmdWsafe = cmdW;
  
  startTime = millis();
  lastTime = startTime;
  lastCmdMs = startTime;
  dtSec = 0.01;
}

void printCmds() {
  Serial.print("cmd X:"); Serial.print(cmdX, 2);
  Serial.print(" Y:"); Serial.print(cmdY, 2);
  Serial.print(" W:"); Serial.println(cmdW, 2);
}

// IMU Stability Governor - scales commands based on tilt
void applyGovernor() {
  // Compute tilt magnitude from filtered IMU
  float theta = sqrt(imuRollFilt * imuRollFilt + imuPitchFilt * imuPitchFilt);
  
  // Check for panic condition
  unsigned long now = millis();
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
  
  if (autoState == AUTO_CRUISE) {
    // Set cruise commands
    cmdX = AUTO_FWD;
    cmdY = 0.0;
    cmdW = 0.0;
    
    // Check if we should transition to AVOID
    // Require minimum cruise time after last avoid to prevent oscillation at walls
    bool cruiseTimeOk = (now - lastAvoidEndMs >= 300);
    // Trigger on the NEAREST obstacle, once it has persisted for a few frames.
    // The persistence requirement replaces the old cross-sensor outlier test,
    // which discarded exactly the narrow obstacles that matter here.
    if (obstacleFrames >= PERSIST_FRAMES && cruiseTimeOk) {
      autoState = AUTO_AVOID;
      avoidStartMs = now;
      
      // Choose turn direction based on side (turn away from obstacle)
      // side > 0 means obstacle on left, so turn right (avoidDir = -1)
      // side < 0 means obstacle on right, so turn left (avoidDir = +1)
      if (fabs(lastSide) < 0.05) {
        avoidDir = (millis() & 2) ? 1 : -1;  // Alternate instead of always left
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
    
    if (lastDmin >= D_CLEAR) {
      clearFrameCount++;
    } else {
      clearFrameCount = 0;
    }
    
    bool clearOk = (clearFrameCount >= CLEAR_FRAMES);
    
    if (timeOk && clearOk) {
      autoState = AUTO_CRUISE;
      clearFrameCount = 0;
      lastAvoidEndMs = now;
    }
  }
}

// Auto mode writes into the same cmdX/cmdY/cmdW the keyboard uses, so leaving
// auto for walk used to inherit the cruise throttle and walk off with no
// keypress. Zeroing on every mode change closes that path.
void zeroCommands() {
  cmdX = 0.0;
  cmdY = 0.0;
  cmdW = 0.0;
}

void handleSerial() {
  if (!Serial.available()) return;
  char cmd = Serial.read();

  // Any received byte proves the link is alive and refreshes the watchdog.
  lastCmdMs = millis();
  if (cmdTimedOut) {
    cmdTimedOut = false;
    Serial.println("link restored");
  }

  switch (cmd) {
    case '.':  // Heartbeat - does nothing except refresh the watchdog above
      break;
    case '0':  // OFF - servos disabled
      robotMode = MODE_OFF;
      motionEnabled = false;
      zeroCommands();
      // Disable all servos (set to neutral and stop updating)
      for (int i = 0; i < 6; i++) {
        if (legs[i].enabled) {
          Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
          pca.setPWM(legs[i].ch[J_COXA], 0, 0);
          pca.setPWM(legs[i].ch[J_FEMUR], 0, 0);
          pca.setPWM(legs[i].ch[J_TIBIA], 0, 0);
        }
      }
      Serial.println("MODE: OFF (servos disabled)");
      break;
    case '1':  // STANCE - hold position with IMU leveling
      robotMode = MODE_STANCE;
      motionEnabled = true;
      zeroCommands();
      Serial.println("MODE: STANCE (hold position)");
      break;
    case '2':  // WALK - full gait
      robotMode = MODE_WALK;
      motionEnabled = true;
      zeroCommands();
      // Release any latched obstacle stop. Safe because commands are zeroed
      // above, so the operator has to re-command motion deliberately; without
      // this a latch taken just before the sensors died would wedge permanently.
      stopLatched = false;
      singleSensorCount = 0;
      obstacleFrames = 0;
      startTime = millis();
      Serial.println("MODE: WALK (tap any key at least every 2 s while moving)");
      break;
    case '6':  // AUTO - autonomous navigation
      // Autonomy runs with nobody in the loop, so it requires every distance
      // sensor to be live. A stale or missing sensor is not "probably fine".
      if (tofValidCount() < 4) {
        Serial.print("AUTO REFUSED - only ");
        Serial.print(tofValidCount());
        Serial.println(" of 4 ToF sensors live. 'g' for status, 'T' to reinit.");
        break;
      }
      robotMode = MODE_AUTO;
      motionEnabled = true;
      zeroCommands();
      autoState = AUTO_CRUISE;
      clearFrameCount = 0;
      stopLatched = false;
      singleSensorCount = 0;
      obstacleFrames = 0;
      startTime = millis();
      Serial.println("MODE: AUTO (autonomous navigation)");
      break;
    case '3':
      // Leveling test mode - no gait, just IMU compensation
      motionEnabled = false;
      zeroCommands();
      Serial.println("LEVEL TEST MODE - tilt robot to see compensation");
      Serial.print("IMU OK: "); Serial.println(imuOK ? "YES" : "NO");
      Serial.println("Press any key to exit");
      
      // Clear serial buffer thoroughly
      delay(50);
      while (Serial.available()) Serial.read();
      delay(500);  // Wait for any trailing characters
      while (Serial.available()) Serial.read();  // Clear again
      
      Serial.println("Starting level loop...");
      
      {
        unsigned long lastPrint = 0;  // Local variable, not static
        while (!Serial.available()) {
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
            deltaZ *= 0.5;  // 50% response
            deltaZ = constrain(deltaZ, -20.0, 20.0);
            footZ += deltaZ;
            if (i == 0) debugDeltaZ = deltaZ;  // Save LF deltaZ for debug
            
            // IK at rest X/Y position
            float alpha, thetaF, thetaT;
            computeIK(REST_Y_MAG, 0.0, footZ, alpha, thetaF, thetaT);
            
            if (!isnan(alpha) && !isnan(thetaF) && !isnan(thetaT)) {
              float coxaDeg = 90.0 + (alpha - legs[i].alphaNeutral);
              float femurDeg = 90.0 + (thetaF - legs[i].fNeutral);
              float tibiaDeg = 90.0 + (thetaT - legs[i].tNeutral);
              
              // Direct write - bypass slew and deadband for testing
              Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
              float coxaCmd = legs[i].invertCoxa ? (180.0 - coxaDeg) : coxaDeg;
              writeServo(pca, legs[i].ch[J_COXA], coxaCmd + legs[i].trimCoxa);
              writeServo(pca, legs[i].ch[J_FEMUR], femurDeg + legs[i].trimFemur);
              writeServo(pca, legs[i].ch[J_TIBIA], tibiaDeg + legs[i].trimTibia);
              
              legs[i].cmdCoxa = coxaCmd;
              legs[i].cmdFemur = femurDeg;
              legs[i].cmdTibia = tibiaDeg;
            }
          }
          
          // Print status with deltaZ
          if (now - lastPrint > 200) {
            lastPrint = now;
            Serial.print("P:"); Serial.print(imuPitch, 1);
            Serial.print(" R:"); Serial.print(imuRoll, 1);
            Serial.print(" dZ:"); Serial.print(debugDeltaZ, 1);
            Serial.print(" | LF F:"); Serial.print(legs[0].cmdFemur, 1);
            Serial.print(" LR F:"); Serial.print(legs[2].cmdFemur, 1);
            Serial.print(" | RF F:"); Serial.print(legs[3].cmdFemur, 1);
            Serial.print(" RR F:"); Serial.println(legs[5].cmdFemur, 1);
          }
          delay(20);
        }
      }
      Serial.read();  // Clear the exit key
      Serial.println("EXIT LEVEL TEST");
      break;
    case 'r':
    case 'R':
      // Smooth reset to 90 degrees
      motionEnabled = false;
      Serial.println("RESET (smooth)");
      {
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
          delay(20);
        }
        // Set final values
        for (int i = 0; i < 6; i++) {
          legs[i].cmdCoxa = 90.0;
          legs[i].cmdFemur = 90.0;
          legs[i].cmdTibia = 90.0 + legs[i].trimTibia;
        }
      }
      break;
    case 'd':
    case 'D':
      {
        Serial.println("\n=== DIAG ===");
        const char* names[] = {"LF", "LM", "LR", "RF", "RM", "RR"};
        for (int i = 0; i < 6; i++) {
          Serial.print(names[i]);
          Serial.print(" C:"); Serial.print(legs[i].cmdCoxa, 1);
          Serial.print(" F:"); Serial.print(legs[i].cmdFemur, 1);
          Serial.print(" T:"); Serial.println(legs[i].cmdTibia, 1);
        }
      }
      break;
    case '+':
      // Increase tibia trim (feet outward), bounded so repeated presses cannot
      // walk the joint into its mechanical stop.
      for (int i = 0; i < 6; i++) {
        legs[i].trimTibia = constrain(legs[i].trimTibia + 5.0,
                                      -TRIM_TIBIA_LIMIT, TRIM_TIBIA_LIMIT);
        if (legs[i].enabled) {
          Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
          writeServo(pca, legs[i].ch[J_TIBIA], 90.0 + legs[i].trimTibia);
        }
      }
      Serial.print("Tibia trim: "); Serial.println(legs[0].trimTibia);
      break;
    case '-':
      // Decrease tibia trim (feet inward), bounded as above.
      for (int i = 0; i < 6; i++) {
        legs[i].trimTibia = constrain(legs[i].trimTibia - 5.0,
                                      -TRIM_TIBIA_LIMIT, TRIM_TIBIA_LIMIT);
        if (legs[i].enabled) {
          Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
          writeServo(pca, legs[i].ch[J_TIBIA], 90.0 + legs[i].trimTibia);
        }
      }
      Serial.print("Tibia trim: "); Serial.println(legs[0].trimTibia);
      break;
    case 'u':
    case 'U':
      // Raise body (less negative REST_Z), bounded — see REST_Z_MIN/MAX.
      REST_Z = constrain(REST_Z + 5.0, REST_Z_MIN, REST_Z_MAX);
      Serial.print("REST_Z: "); Serial.println(REST_Z);
      break;
    case 'j':
    case 'J':
      // Lower body (more negative REST_Z). Bounded well short of the height at
      // which the leg goes dead straight and the knee loses all authority.
      REST_Z = constrain(REST_Z - 5.0, REST_Z_MIN, REST_Z_MAX);
      Serial.print("REST_Z: "); Serial.println(REST_Z);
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
    case 'x':  // Zero all commands
      cmdX = 0.0; cmdY = 0.0; cmdW = 0.0;
      Serial.println("cmd ZERO");
      break;
    case 'p':  // Print current commands
      printCmds();
      break;
    case 'v':  // Snapshot: print vx/vy for all 6 legs
      {
        Serial.println("=== VX/VY SNAPSHOT ===");
        printCmds();
        const char* names[] = {"LF", "LM", "LR", "RF", "RM", "RR"};
        for (int i = 0; i < 6; i++) {
          float vx = cmdX + cmdW * TURN_SIGN * TURN_GAIN * (-legs[i].bodyY / BODY_RADIUS);
          float vy = cmdY + cmdW * TURN_SIGN * TURN_GAIN * ( legs[i].bodyX / BODY_RADIUS);
          float mag = sqrt(vx * vx + vy * vy);
          if (mag > 1.0) { vx /= mag; vy /= mag; }
          Serial.print(names[i]);
          Serial.print(" mount:"); Serial.print(legs[i].mountAngle, 0);
          Serial.print(" bX:"); Serial.print(legs[i].bodyX, 1);
          Serial.print(" bY:"); Serial.print(legs[i].bodyY, 1);
          Serial.print(" vx:"); Serial.print(vx, 2);
          Serial.print(" vy:"); Serial.println(vy, 2);
        }
        Serial.println("Expected for cmdW=1 only:");
        Serial.println("  RF(-0.30,+0.52) RM(-0.60,0) RR(-0.30,-0.52)");
        Serial.println("  LF(+0.30,+0.52) LM(+0.60,0) LR(+0.30,-0.52)");
      }
      break;
    case 'L':  // Bounded debug capture (5s or 200 lines) - ToF + stride info
      tofDebugEndTime = millis() + DEBUG_WINDOW_MS;
      tofDebugLineCount = 0;
      Serial.println("--- DEBUG CAPTURE START (5s/200 lines) ---");
      break;
    case 'g':  // Print ToF status snapshot
      {
        Serial.println("=== TOF STATUS ===");
        const char* tnames[] = {"T1(inR)", "T2(outR)", "T3(inL)", "T4(outL)"};
        for (int i = 0; i < 4; i++) {
          Serial.print(tnames[i]); Serial.print(": ");
          if (tofOK[i]) {
            Serial.print("raw="); Serial.print((int)tofRaw[i]);
            Serial.print(" filt="); Serial.print((int)tofFilt[i]);
            Serial.print(" reads="); Serial.println(tofReadCount[i]);
          } else {
            Serial.println("FAIL");
          }
        }
        float dF = min(min(tofFilt[0], tofFilt[1]), min(tofFilt[2], tofFilt[3]));
        Serial.print("dF="); Serial.print((int)dF);
        Serial.print(" cmdX:"); Serial.print(cmdX, 2);
        Serial.print("->"); Serial.print(cmdXsafe, 2);
        Serial.print(" cmdW:"); Serial.print(cmdW, 2);
        Serial.print("->"); Serial.println(cmdWsafe, 2);
        Serial.println("Press G for blocking read test, T to reinit sensors");
      }
      break;
    case 'G':  // ToF BLOCKING READ TEST - verify sensors work
      {
        Serial.println("=== TOF BLOCKING READ TEST ===");
        Serial.println("Reading each sensor with blocking read...");
        const char* tnames[] = {"T1(inR)", "T2(outR)", "T3(inL)", "T4(outL)"};
        for (int i = 0; i < 4; i++) {
          Serial.print(tnames[i]); Serial.print(": ");
          if (tofOK[i]) {
            // Do a blocking read (wait for data)
            uint16_t dist = tof[i].read();  // Blocking read
            Serial.print(dist); Serial.println(" mm");
          } else {
            Serial.println("NOT INITIALIZED");
          }
        }
        Serial.println("Place hand over sensors and press G again to compare.");
      }
      break;
    case 'T':  // ToF REINIT - restart sensors
      {
        Serial.println("=== TOF REINIT ===");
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
        Serial.println("ToF reinit complete. Press G to test.");
      }
      break;
    case '4':  // LEG ID TEST - cycle each leg one at a time
      {
        robotMode = MODE_OFF;
        motionEnabled = false;
        zeroCommands();
        Serial.println("\n=== LEG ID TEST ===");
        Serial.println("Each leg lifts for 1s. Verify physical leg matches name.\n");
        
        const char* names[] = {"LF", "LM", "LR", "RF", "RM", "RR"};
        
        // First, center all legs
        for (int i = 0; i < 6; i++) {
          Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
          writeServo(pca, legs[i].ch[J_COXA], 90.0);
          writeServo(pca, legs[i].ch[J_FEMUR], 90.0);
          writeServo(pca, legs[i].ch[J_TIBIA], 90.0);
        }
        delay(500);
        
        // Test each leg
        for (int i = 0; i < 6; i++) {
          Adafruit_PWMServoDriver &pca = legs[i].isLeft ? pcaLeft : pcaRight;
          
          Serial.print(">>> "); Serial.print(names[i]);
          Serial.print(" | PCA:0x"); Serial.print(legs[i].isLeft ? 0x41 : 0x40, HEX);
          Serial.print(" | CH: C="); Serial.print(legs[i].ch[J_COXA]);
          Serial.print(" F="); Serial.print(legs[i].ch[J_FEMUR]);
          Serial.print(" T="); Serial.print(legs[i].ch[J_TIBIA]);
          Serial.print(" | mount="); Serial.print(legs[i].mountAngle, 0);
          Serial.println("°");
          
          // Lift: move femur to raise leg (smaller angle = leg up for typical mounting)
          writeServo(pca, legs[i].ch[J_FEMUR], 60.0);
          delay(1000);
          
          // Return to neutral
          writeServo(pca, legs[i].ch[J_FEMUR], 90.0);
          delay(500);
        }
        
        Serial.println("\n=== LEG ID TEST COMPLETE ===");
        Serial.println("Did each leg name match the physical leg that moved?");
      }
      break;
    case '5':  // JOINT CHANNEL TEST - jog individual joints on selected leg
      {
        robotMode = MODE_OFF;
        motionEnabled = false;
        zeroCommands();
        Serial.println("\n=== JOINT CHANNEL TEST ===");
        Serial.println("Select leg: 0=LF 1=LM 2=LR 3=RF 4=RM 5=RR");
        Serial.println("Waiting for input...");
        
        // Wait for leg selection
        while (!Serial.available()) delay(10);
        char legChar = Serial.read();
        int legIdx = legChar - '0';
        
        if (legIdx < 0 || legIdx > 5) {
          Serial.println("Invalid leg. Aborting.");
          break;
        }
        
        const char* names[] = {"LF", "LM", "LR", "RF", "RM", "RR"};
        const char* jointNames[] = {"COXA", "FEMUR", "TIBIA"};
        
        Adafruit_PWMServoDriver &pca = legs[legIdx].isLeft ? pcaLeft : pcaRight;
        
        Serial.print("\nTesting leg: "); Serial.println(names[legIdx]);
        Serial.print("PCA: 0x"); Serial.println(legs[legIdx].isLeft ? 0x41 : 0x40, HEX);
        
        // Center all joints first
        writeServo(pca, legs[legIdx].ch[J_COXA], 90.0);
        writeServo(pca, legs[legIdx].ch[J_FEMUR], 90.0);
        writeServo(pca, legs[legIdx].ch[J_TIBIA], 90.0);
        delay(500);
        
        // Test each joint
        for (int j = 0; j < 3; j++) {
          Serial.print("\n>>> "); Serial.print(jointNames[j]);
          Serial.print(" (channel "); Serial.print(legs[legIdx].ch[j]);
          Serial.println(") +15° for 1s");
          
          writeServo(pca, legs[legIdx].ch[j], 105.0);  // +15 from neutral
          delay(1000);
          
          writeServo(pca, legs[legIdx].ch[j], 90.0);   // back to neutral
          delay(500);
        }
        
        Serial.println("\n=== JOINT CHANNEL TEST COMPLETE ===");
        Serial.println("Verify:");
        Serial.println("  COXA  -> leg swings forward/back (horizontal)");
        Serial.println("  FEMUR -> leg lifts up/down (raises knee)");
        Serial.println("  TIBIA -> foot extends in/out (lower leg)");
        Serial.println("If wrong joint moved, channels are swapped.");
      }
      break;
  }
}

void loop() {
  handleSerial();
  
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
  
  if (robotMode == MODE_OFF) {
    // Do nothing - servos are disabled
    delay(50);
    return;
  }
  
  // ==================== COMMAND PIPELINE ====================
  // MODE_AUTO: runAutoMode() sets cmdX/cmdY/cmdW based on state machine
  // (cmdX,cmdY,cmdW)_user  [set by serial or auto state machine]
  //         |
  //         v
  //   applyGovernor()       [scale by IMU stability, panic hold]
  //         |
  //         v
  // (cmdX_g,cmdY_g,cmdW_g)  [governed commands]
  //         |
  //         v
  //    tofUpdate()          [read & filter ToF sensors]
  //         |
  //         v
  //  tofModifyCommands()    [apply braking & yaw avoidance]
  //         |
  //         v
  // (cmdXsafe,cmdYsafe,cmdWsafe)
  //         |
  //         v
  //    updateLeg()          [planar stride -> body->leg -> IMU dZ -> IK -> servos]
  // ===========================================================
  
  // Command-loss watchdog. A latched command must not outlive the link that set
  // it, so a disconnect cannot leave the robot walking. Auto mode generates its
  // own commands and is exempt; it has the sensor-dropout check below instead.
  if (robotMode == MODE_WALK &&
      (cmdX != 0.0 || cmdY != 0.0 || cmdW != 0.0) &&
      (now - lastCmdMs > CMD_TIMEOUT_MS)) {
    zeroCommands();
    if (!cmdTimedOut) {
      cmdTimedOut = true;
      Serial.println("!! COMMAND TIMEOUT - motion zeroed (tap '.' to keep walking)");
    }
  }

  // Autonomy must not continue on sensors that have stopped reporting.
  if (robotMode == MODE_AUTO && tofValidCount() < 4) {
    Serial.print("!! AUTO ABORT - ToF sensors live: ");
    Serial.print(tofValidCount());
    Serial.println("/4. Dropping to STANCE.");
    robotMode = MODE_STANCE;
    zeroCommands();
    autoState = AUTO_CRUISE;
    obstacleFrames = 0;
  }

  // Auto mode state machine (sets cmdX/cmdY/cmdW BEFORE governor/ToF)
  if (robotMode == MODE_AUTO) {
    runAutoMode();
  }
  
  // Apply IMU stability governor (scales commands based on tilt)
  applyGovernor();
  
  // Read and filter ToF sensors
  tofUpdate();
  
  // Modify commands based on obstacles
  tofModifyCommands();
  
  if (robotMode == MODE_STANCE || robotMode == MODE_WALK || robotMode == MODE_AUTO) {
    float globalPhase = 0.0;
    float amp = 0.0;
    
    // Static variable to hold phase when latched
    static float latchedPhase = 0.0;
    
    if (robotMode == MODE_WALK) {
      if (stopLatched || panicHold) {
        // Hold stance: freeze phase at latch point, zero amplitude
        globalPhase = latchedPhase;
        amp = 0.0;
      } else {
        unsigned long elapsed = now - startTime;
        globalPhase = (float)(elapsed % GAIT_PERIOD_MS) / GAIT_PERIOD_MS;
        amp = ampScale();
        // Save current phase in case we latch
        latchedPhase = globalPhase;
      }
    }
    else if (robotMode == MODE_AUTO) {
      // AUTO mode: always walk, never freeze (state machine handles recovery)
      // Panic hold still freezes for safety
      if (panicHold) {
        globalPhase = latchedPhase;
        amp = 0.0;
      } else {
        unsigned long elapsed = now - startTime;
        globalPhase = (float)(elapsed % GAIT_PERIOD_MS) / GAIT_PERIOD_MS;
        amp = ampScale();
        latchedPhase = globalPhase;
      }
    }
    // MODE_STANCE: amp=0 means no stride, just hold position with IMU leveling
    
    // Update all legs every cycle for smooth motion
    for (int i = 0; i < 6; i++) {
      updateLeg(legs[i], globalPhase, amp);
    }
  }
  
  delay(12);  // ~80Hz update rate for smoother motion
}
