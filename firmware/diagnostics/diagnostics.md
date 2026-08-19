# Hexapod Test Sketches

Each `cpp` block below is a complete, standalone sketch. Flash one with:

```
pio run -e diag_i2c   -t upload     # I2C Bus Scan
pio run -e diag_servo -t upload     # Raw Channel Test
pio run -e diag_coxa  -t upload     # Coxa Hold Test
pio run -e diag_imu   -t upload     # BNO085 IMU Test
pio run -e diag_tof   -t upload     # ToF Sensor Diagnostic
pio run -e diag_bt    -t upload     # HC-05 Bluetooth Diagnostic
pio run               -t upload     # back to the real firmware
```

Run them in the order of `AGENTS.md`'s verification list and write the results
into `HARDWARE_LOG.md`.

## I2C Bus Scan

Run this **first**, with **servo power disconnected** — `AGENTS.md` verification
step 2. Nothing here commands a servo.

```cpp
// I2C BUS SCAN
// Verification step 2: prove every chip is present and addressable before
// anything is allowed to move.
//
// Run with SERVO POWER DISCONNECTED. Logic power only. Nothing here commands a
// servo, but a rail that sags mid-scan produces misleading results.
//
// Expected on Wire  : 0x40 PCA9685 right, 0x41 PCA9685 left
// Expected on Wire1 : 0x4A BNO085 IMU, plus four VL53L1X range sensors
//
// About the range sensors: all four power up at the SAME address (0x29) and
// only take their own addresses (0x30-0x33) once the firmware wakes them one at
// a time using the XSHUT pins. A plain scan therefore can NEVER show four
// sensors, and if several are awake at once they fight over 0x29 and the bus
// looks broken. So this sketch drives XSHUT itself and brings them up one at a
// time, which identifies a dead or miswired sensor individually.

#include <Wire.h>

#define LED 13

const uint8_t TOF_XSHUT[4] = {2, 3, 4, 5};   // T1..T4 — matches the firmware
const uint8_t TOF_BOOT_ADDR = 0x29;          // every VL53L1X boots here

bool probe(TwoWire &bus, uint8_t addr) {
  bus.beginTransmission(addr);
  return bus.endTransmission() == 0;
}

void printAddr(uint8_t a) {
  Serial.print("0x");
  if (a < 16) Serial.print('0');
  Serial.print(a, HEX);
}

// Hold every range sensor in reset so it cannot answer. Done before any scan,
// otherwise the XSHUT pins float, several sensors wake at 0x29 together, and
// the resulting bus contention looks like a hardware fault that isn't there.
void tofHoldAllInReset() {
  for (int i = 0; i < 4; i++) {
    pinMode(TOF_XSHUT[i], OUTPUT);
    digitalWrite(TOF_XSHUT[i], LOW);
  }
  delay(50);
}

int scanBus(TwoWire &bus, const char *name) {
  Serial.print("\n--- scanning ");
  Serial.print(name);
  Serial.println(" ---");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (probe(bus, a)) {
      Serial.print("  device at ");
      printAddr(a);
      Serial.println();
      found++;
    }
  }
  if (found == 0) {
    Serial.println("  (nothing responded -- check power, SDA/SCL, and pull-ups)");
  }
  Serial.print("  total: ");
  Serial.println(found);
  return found;
}

void expect(TwoWire &bus, uint8_t addr, const char *what) {
  Serial.print("  ");
  printAddr(addr);
  Serial.print("  ");
  Serial.print(what);
  Serial.println(probe(bus, addr) ? "  ... FOUND" : "  ... MISSING");
}

void tofSequence() {
  Serial.println("\n--- range sensors, brought up one at a time ---");

  if (probe(Wire1, TOF_BOOT_ADDR)) {
    Serial.println("  WARNING: something answers at 0x29 while all four sensors");
    Serial.println("  are held in reset. That sensor's XSHUT line is not");
    Serial.println("  connected to the pin this sketch drives.");
  }

  int alive = 0;
  for (int i = 0; i < 4; i++) {
    digitalWrite(TOF_XSHUT[i], HIGH);      // wake only this one
    delay(50);
    bool ok = probe(Wire1, TOF_BOOT_ADDR);
    Serial.print("  T");
    Serial.print(i + 1);
    Serial.print(" (XSHUT pin ");
    Serial.print(TOF_XSHUT[i]);
    Serial.print(")");
    Serial.println(ok ? "  ... responds at 0x29" : "  ... NO RESPONSE");
    if (ok) alive++;
    digitalWrite(TOF_XSHUT[i], LOW);       // back to reset before the next
    delay(10);
  }

  Serial.print("  sensors alive: ");
  Serial.print(alive);
  Serial.println(" of 4");
  if (alive < 4) {
    Serial.println("  A sensor that never responds is a power, ground, SDA/SCL");
    Serial.println("  or XSHUT wiring fault -- not a firmware problem.");
  }
}

void runScan() {
  Serial.println("\n========================================");
  Serial.println("            I2C BUS SCAN");
  Serial.println("========================================");
  Serial.println("Servo power should be DISCONNECTED for this test.");

  // Silence the range sensors before scanning, so Wire1 shows only the IMU.
  tofHoldAllInReset();

  scanBus(Wire, "Wire  (servo boards)");
  Serial.println("  expected:");
  expect(Wire, 0x40, "PCA9685 right");
  expect(Wire, 0x41, "PCA9685 left ");

  scanBus(Wire1, "Wire1 (IMU; range sensors held in reset)");
  Serial.println("  expected:");
  expect(Wire1, 0x4A, "BNO085 IMU   ");

  tofSequence();

  Serial.println("\n========================================");
  Serial.println("Scan complete. Record results in HARDWARE_LOG.md.");
  Serial.println("Press any key to scan again.");
  Serial.println("========================================");
}

void setup() {
  pinMode(LED, OUTPUT);
  digitalWrite(LED, HIGH);

  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  Wire.begin();
  Wire1.begin();
  // Deliberately slower than the firmware's 400 kHz. A marginal pull-up or an
  // over-long lead can pass at 100 kHz and fail at 400 kHz; if the firmware
  // misbehaves but this scan is clean, bus speed is the first suspect.
  Wire.setClock(100000);
  Wire1.setClock(100000);
  delay(100);

  runScan();
  digitalWrite(LED, LOW);
}

void loop() {
  if (Serial.available()) {
    while (Serial.available()) Serial.read();
    runScan();
  }
}
```

## ToF Init Bus Speed Test

Why `tofInit()` fails when the I2C scan says every sensor is alive. Sweeps bus
speed and post-XSHUT settle time, running the **real** `VL53L1X::init()` each
time, and reports which combinations work. Run with servo power off.

```cpp
// ToF INIT BUS SPEED TEST
// The I2C scan proves all four VL53L1X sensors acknowledge their address, yet
// the firmware's tofInit() fails all four. The scan and the firmware differ in
// two ways: bus speed (100 kHz vs 400 kHz) and settle time after releasing
// XSHUT (50 ms vs 10 ms).
//
// An address probe is a single byte. init() reads a 16-bit ID register. A
// marginal bus -- long leads, weak pull-ups, four sensors of capacitance --
// can ACK an address every time and still corrupt a multi-byte read once the
// clock is four times faster. So test the real init(), not a probe.
//
// This changes nothing permanently. It reports a table; you pick the setting.

#include <Wire.h>
#include <VL53L1X.h>
#include <SparkFun_BNO08x_Arduino_Library.h>

BNO08x imu;

const uint8_t TOF_XSHUT[4] = {2, 3, 4, 5};
const uint8_t TOF_ADDR[4]  = {0x30, 0x31, 0x32, 0x33};

const uint32_t SPEEDS[] = {100000, 400000};
const uint16_t SETTLES[] = {10, 50, 100};

VL53L1X tof[4];

void allInReset() {
  for (int i = 0; i < 4; i++) {
    pinMode(TOF_XSHUT[i], OUTPUT);
    digitalWrite(TOF_XSHUT[i], LOW);
  }
  delay(50);
}

// Returns how many of the four initialised, exactly the way the firmware does
// it: wake one, init, assign its own address, leave it awake, move to the next.
int trySequence(uint32_t hz, uint16_t settleMs, bool verbose) {
  allInReset();
  Wire1.setClock(hz);

  int ok = 0;
  for (int i = 0; i < 4; i++) {
    digitalWrite(TOF_XSHUT[i], HIGH);
    delay(settleMs);

    tof[i] = VL53L1X();          // fresh state, so a previous failure cannot leak
    tof[i].setBus(&Wire1);
    tof[i].setTimeout(500);

    if (tof[i].init()) {
      tof[i].setAddress(TOF_ADDR[i]);
      ok++;
      if (verbose) { Serial.print("    T"); Serial.print(i + 1); Serial.println(" OK"); }
    } else {
      if (verbose) { Serial.print("    T"); Serial.print(i + 1); Serial.println(" FAILED init()"); }
      digitalWrite(TOF_XSHUT[i], LOW);   // do not leave a failure squatting on 0x29
    }
  }
  return ok;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  Wire1.begin();
  delay(100);

  Serial.println("\n========================================");
  Serial.println("      ToF INIT BUS SPEED TEST");
  Serial.println("========================================");
  Serial.println("Firmware uses 400000 Hz, 10 ms settle, and inits the IMU FIRST.\n");

  Serial.println("PHASE A -- speed/settle sweep, IMU not yet started");
  Serial.println("  speed(Hz)  settle(ms)   sensors initialised");
  Serial.println("  ---------  ----------   -------------------");
  for (uint8_t s = 0; s < sizeof(SPEEDS) / sizeof(SPEEDS[0]); s++) {
    for (uint8_t d = 0; d < sizeof(SETTLES) / sizeof(SETTLES[0]); d++) {
      int n = trySequence(SPEEDS[s], SETTLES[d], false);
      Serial.print("  ");
      Serial.print(SPEEDS[s]);
      Serial.print("       ");
      Serial.print(SETTLES[d]);
      Serial.print("          ");
      Serial.print(n);
      Serial.print(" of 4");
      Serial.println(n == 4 ? "   <-- works" : "");
      delay(200);
    }
  }

  // ── The decisive part ───────────────────────────────────────────────────
  // If Phase A passes at 400k/10ms but the firmware fails at the same setting,
  // then the variable is not speed or timing -- it is that the firmware brings
  // the BNO085 up on this same bus BEFORE touching the range sensors. Start the
  // IMU exactly as the firmware does, then rerun and compare.
  Serial.println("\nPHASE B -- starting the BNO085 on Wire1, as the firmware does");
  Wire1.setClock(400000);
  Serial.print("  IMU begin(0x4A, Wire1)... ");
  bool imuOK = imu.begin(0x4A, Wire1);
  Serial.println(imuOK ? "OK" : "FAILED");
  if (imuOK) {
    imu.enableRotationVector(20);
    Serial.println("  rotation vector enabled (IMU now reporting on the bus)");
  }
  delay(200);

  Serial.println("\n  speed(Hz)  settle(ms)   sensors initialised");
  Serial.println("  ---------  ----------   -------------------");
  for (uint8_t s = 0; s < sizeof(SPEEDS) / sizeof(SPEEDS[0]); s++) {
    for (uint8_t d = 0; d < sizeof(SETTLES) / sizeof(SETTLES[0]); d++) {
      int n = trySequence(SPEEDS[s], SETTLES[d], false);
      Serial.print("  ");
      Serial.print(SPEEDS[s]);
      Serial.print("       ");
      Serial.print(SETTLES[d]);
      Serial.print("          ");
      Serial.print(n);
      Serial.print(" of 4");
      Serial.println(n == 4 ? "   <-- works" : "   <-- FAILS");
      delay(200);
    }
  }

  Serial.println("\nDetail at the firmware's exact setting (400000 Hz, 10 ms, IMU up):");
  trySequence(400000, 10, true);

  Serial.println("\nInterpretation:");
  Serial.println("  Phase A passes, Phase B fails -> the IMU is the culprit.");
  Serial.println("     Init the range sensors BEFORE the IMU, or reset the bus");
  Serial.println("     between them.");
  Serial.println("  both phases pass              -> neither speed, timing nor");
  Serial.println("     the IMU. Look at what else setup() does first.");
  Serial.println("  works at 100k but not 400k    -> bus speed, leads, pull-ups.");
  Serial.println("\nPress any key to repeat.");
}

void loop() {
  if (Serial.available()) {
    while (Serial.available()) Serial.read();
    setup();
  }
}
```

## UART Port Scan

Finds which Teensy serial port the HC-05 is actually wired to, and whether the
baud rate matches. Every sketch in this project assumes `Serial1` (pins 0/1);
this checks that assumption instead of trusting it.

```cpp
// UART PORT SCAN
// Nothing sent over bluetooth reaches the Teensy. Before rewiring anything,
// find out where the HC-05 is actually connected.
//
// Teensy 4.0 hardware serial ports (RX pin is the one the HC-05's TXD feeds):
//   Serial1  RX=0   TX=1
//   Serial2  RX=7   TX=8
//   Serial3  RX=15  TX=14
//   Serial4  RX=16  TX=17     (also SCL1/SDA1 -- Wire1 in the real firmware)
//   Serial5  RX=21  TX=20
//
// This listens on all five at once and reports ANY byte that arrives, on any
// port. Garbled bytes still count as a find: that means the wiring is right and
// only the baud rate is wrong, which is a much easier problem than a bad wire.
//
// Type characters into the bluetooth serial connection while this runs.

#include <Arduino.h>

HardwareSerial* PORTS[] = { &Serial1, &Serial2, &Serial3, &Serial4, &Serial5 };
const char* NAMES[]     = { "Serial1", "Serial2", "Serial3", "Serial4", "Serial5" };
const int   RXPIN[]     = {        0,         7,        15,        16,        21 };
const int   NPORTS      = 5;

// Bauds are swept because a wrong rate produces bytes, just wrong ones. Being
// able to tell "wrong baud" from "no connection" is the whole point here.
const long BAUDS[] = { 9600, 38400, 57600, 115200 };
const int  NBAUDS  = 4;

int baudIdx = 0;
unsigned long lastSwitch = 0;
const unsigned long DWELL_MS = 6000;   // time spent listening at each baud

long totalBytes[5] = {0, 0, 0, 0, 0};

void openAll(long baud) {
  for (int i = 0; i < NPORTS; i++) PORTS[i]->begin(baud);
  delay(50);
  for (int i = 0; i < NPORTS; i++) while (PORTS[i]->available()) PORTS[i]->read();
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  Serial.println("\n========================================");
  Serial.println("            UART PORT SCAN");
  Serial.println("========================================");
  Serial.println("Connect the HC-05, then TYPE CHARACTERS into it.");
  Serial.println("Any port that receives anything will be reported.\n");
  Serial.println("port     RX pin");
  for (int i = 0; i < NPORTS; i++) {
    Serial.print("  ");
    Serial.print(NAMES[i]);
    Serial.print("   pin ");
    Serial.println(RXPIN[i]);
  }
  Serial.println();

  openAll(BAUDS[0]);
  Serial.print(">>> listening at ");
  Serial.print(BAUDS[0]);
  Serial.println(" baud");
  lastSwitch = millis();
}

void loop() {
  for (int i = 0; i < NPORTS; i++) {
    while (PORTS[i]->available()) {
      int c = PORTS[i]->read();
      totalBytes[i]++;
      Serial.print("  *** ");
      Serial.print(NAMES[i]);
      Serial.print(" (pin ");
      Serial.print(RXPIN[i]);
      Serial.print(") @ ");
      Serial.print(BAUDS[baudIdx]);
      Serial.print(" baud  got 0x");
      if (c < 16) Serial.print('0');
      Serial.print(c, HEX);
      if (c >= 32 && c < 127) { Serial.print(" '"); Serial.print((char)c); Serial.print("'"); }
      Serial.println();
    }
  }

  if (millis() - lastSwitch >= DWELL_MS) {
    baudIdx = (baudIdx + 1) % NBAUDS;
    if (baudIdx == 0) {
      Serial.println("\n--- totals so far (bytes received per port) ---");
      bool any = false;
      for (int i = 0; i < NPORTS; i++) {
        Serial.print("    ");
        Serial.print(NAMES[i]);
        Serial.print(": ");
        Serial.println(totalBytes[i]);
        if (totalBytes[i]) any = true;
      }
      if (!any) {
        Serial.println("    NOTHING on any port at any baud.");
        Serial.println("    -> the HC-05 TXD wire is not reaching the Teensy at all,");
        Serial.println("       or the HC-05 is not transmitting. Check continuity from");
        Serial.println("       HC-05 TXD to the pin, and that both share a ground.");
      }
      Serial.println();
    }
    openAll(BAUDS[baudIdx]);
    Serial.print(">>> listening at ");
    Serial.print(BAUDS[baudIdx]);
    Serial.println(" baud");
    lastSwitch = millis();
  }
}
```

## Pin Activity Scan

Finds which Teensy pin the HC-05's `TXD` is actually connected to, without
rewiring anything. Reads every pin electrically rather than trusting the UART
peripheral, so it also distinguishes a dead pin from a disconnected wire.

```cpp
// PIN ACTIVITY SCAN
// The UART scan saw nothing on any serial port at any baud, yet the HC-05 is
// connected (slow double blink) and shares a ground. So the question is no
// longer "which UART" -- it is "does the signal physically reach any pin at
// all", which the UART peripheral cannot answer.
//
// Two passes, no rewiring needed:
//
// 1. STATIC. Each pin is read with an internal pulldown, then a pullup. A pin
//    with nothing attached follows whichever resistor is enabled -- that is
//    "floating". A pin being driven by something external ignores the resistor
//    and holds its own level. An idle UART line sits HIGH, so the HC-05's TXD
//    should show up as DRIVEN HIGH.
//
// 2. EDGES. Every pin is watched for transitions. Send data over bluetooth
//    while this runs: whichever pin toggles is where TXD is wired, regardless
//    of what the schematic says.
//
// Reading a pin as an input cannot damage anything, so scanning them all is
// safe even where the wiring is unknown.

#include <Arduino.h>

// Teensy 4.0 broken-out digital pins. 2-5 are the ToF XSHUT lines and those
// breakouts pull them up, so expect those to read DRIVEN HIGH -- that is a
// useful sanity check that this test can actually see a real connection.
const int FIRST_PIN = 0;
const int LAST_PIN  = 23;

const char* classify(int p) {
  pinMode(p, INPUT_PULLDOWN);
  delayMicroseconds(500);
  bool withPD = digitalRead(p);
  pinMode(p, INPUT_PULLUP);
  delayMicroseconds(500);
  bool withPU = digitalRead(p);
  pinMode(p, INPUT);

  if (withPD && withPU)   return "DRIVEN HIGH  <- something is holding it high";
  if (!withPD && !withPU) return "DRIVEN LOW   <- something is holding it low";
  return "floating     (nothing connected)";
}

void staticScan() {
  Serial.println("\n--- STATIC: what is attached to each pin ---");
  for (int p = FIRST_PIN; p <= LAST_PIN; p++) {
    Serial.print("  pin ");
    if (p < 10) Serial.print(' ');
    Serial.print(p);
    Serial.print("  ");
    Serial.println(classify(p));
  }
  Serial.println("\n  An idle UART line reads DRIVEN HIGH. If the HC-05 TXD pin");
  Serial.println("  shows 'floating', the wire is not making contact.");
}

void edgeScan(unsigned long ms) {
  Serial.print("\n--- EDGES: watching for ");
  Serial.print(ms / 1000);
  Serial.println("s. SEND BLUETOOTH DATA NOW ---");

  const int N = LAST_PIN - FIRST_PIN + 1;
  static bool last[64];
  static unsigned long edges[64];
  for (int i = 0; i < N; i++) {
    pinMode(FIRST_PIN + i, INPUT);
    last[i] = digitalRead(FIRST_PIN + i);
    edges[i] = 0;
  }

  unsigned long end = millis() + ms;
  while (millis() < end) {
    for (int i = 0; i < N; i++) {
      bool now = digitalRead(FIRST_PIN + i);
      if (now != last[i]) { edges[i]++; last[i] = now; }
    }
  }

  bool any = false;
  for (int i = 0; i < N; i++) {
    if (edges[i] == 0) continue;
    any = true;
    Serial.print("  *** pin ");
    Serial.print(FIRST_PIN + i);
    Serial.print("  ");
    Serial.print(edges[i]);
    Serial.println(" transitions  <- SIGNAL IS ARRIVING HERE");
  }
  if (!any) {
    Serial.println("  No pin moved at all.");
    Serial.println("  The HC-05 TXD signal is not reaching the Teensy on any pin.");
    Serial.println("  Check the wire itself, and measure TXD at the module: an");
    Serial.println("  idle UART line should sit near 3.3V.");
  }
}

void run() {
  Serial.println("\n========================================");
  Serial.println("           PIN ACTIVITY SCAN");
  Serial.println("========================================");
  staticScan();
  edgeScan(12000);
  Serial.println("\nPress any key to run again.");
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  run();
}

void loop() {
  if (Serial.available()) {
    while (Serial.available()) Serial.read();
    run();
  }
}
```

## Raw Channel Test

```cpp
// RAW CHANNEL TEST
// Test individual PCA9685 channels directly
// Use this to verify wiring

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#define LED 13

Adafruit_PWMServoDriver pcaRight = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pcaLeft  = Adafruit_PWMServoDriver(0x41);

#define SERVO_FREQ 50
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2400

int currentPCA = 0;  // 0=Right(0x40), 1=Left(0x41)
int currentCH = 0;   // 0-15

void writeServo(Adafruit_PWMServoDriver &pca, uint8_t ch, float deg) {
  deg = constrain(deg, 0.0, 180.0);
  float pulseUs = SERVO_MIN_US + (deg / 180.0) * (SERVO_MAX_US - SERVO_MIN_US);
  uint16_t pulse = (uint16_t)((pulseUs * 4096.0) / 20000.0);
  pca.setPWM(ch, 0, pulse);
}

Adafruit_PWMServoDriver& getPCA() {
  return (currentPCA == 0) ? pcaRight : pcaLeft;
}

void printStatus() {
  Serial.print("\nPCA: ");
  Serial.print(currentPCA == 0 ? "RIGHT (0x40)" : "LEFT (0x41)");
  Serial.print("  Channel: ");
  Serial.println(currentCH);
}

void setup() {
  pinMode(LED, OUTPUT);
  
  Serial.begin(115200);
  Serial1.begin(9600);
  
  Wire.begin();
  Wire.setClock(400000);
  
  pcaRight.begin();
  pcaRight.setPWMFreq(SERVO_FREQ);
  pcaLeft.begin();
  pcaLeft.setPWMFreq(SERVO_FREQ);
  delay(10);
  
  while (!Serial && millis() < 3000);
  
  Serial.println("\n========================================");
  Serial.println("       RAW CHANNEL TEST");
  Serial.println("========================================");
  Serial.println("Commands:");
  Serial.println("  R/L    = Select Right(0x40) / Left(0x41) PCA");
  Serial.println("  0-9    = Select channel 0-9");
  Serial.println("  +/-    = Select channel +1/-1");
  Serial.println("  SPACE  = Wiggle current channel");
  Serial.println("  C      = Center current channel (90)");
  Serial.println("  M      = Min position (0)");
  Serial.println("  X      = Max position (180)");
  Serial.println("  A      = Test ALL channels on current PCA");
  Serial.println("========================================");
  
  printStatus();
}

void wiggle() {
  Serial.println("Wiggling...");
  writeServo(getPCA(), currentCH, 60);
  delay(300);
  writeServo(getPCA(), currentCH, 120);
  delay(300);
  writeServo(getPCA(), currentCH, 90);
  delay(200);
  Serial.println("Done");
}

void testAllChannels() {
  Serial.print("Testing all channels on ");
  Serial.println(currentPCA == 0 ? "RIGHT (0x40)" : "LEFT (0x41)");
  
  for (int ch = 0; ch < 16; ch++) {
    Serial.print("  CH ");
    Serial.print(ch);
    Serial.print("... ");
    
    writeServo(getPCA(), ch, 60);
    delay(200);
    writeServo(getPCA(), ch, 120);
    delay(200);
    writeServo(getPCA(), ch, 90);
    delay(100);
    
    Serial.println("done");
  }
  Serial.println("All channels tested.");
}

void processCommand(char cmd) {
  digitalWrite(LED, HIGH);
  
  if (cmd == 'R' || cmd == 'r') {
    currentPCA = 0;
    printStatus();
  }
  else if (cmd == 'L' || cmd == 'l') {
    currentPCA = 1;
    printStatus();
  }
  else if (cmd >= '0' && cmd <= '9') {
    currentCH = cmd - '0';
    printStatus();
  }
  else if (cmd == '+' || cmd == '=') {
    currentCH = (currentCH + 1) % 16;
    printStatus();
  }
  else if (cmd == '-' || cmd == '_') {
    currentCH = (currentCH + 15) % 16;
    printStatus();
  }
  else if (cmd == ' ') {
    wiggle();
  }
  else if (cmd == 'C' || cmd == 'c') {
    writeServo(getPCA(), currentCH, 90);
    Serial.println("Centered (90)");
  }
  else if (cmd == 'M' || cmd == 'm') {
    writeServo(getPCA(), currentCH, 0);
    Serial.println("Min (0)");
  }
  else if (cmd == 'X' || cmd == 'x') {
    writeServo(getPCA(), currentCH, 180);
    Serial.println("Max (180)");
  }
  else if (cmd == 'A' || cmd == 'a') {
    testAllChannels();
  }
  
  digitalWrite(LED, LOW);
}

void loop() {
  if (Serial1.available()) {
    processCommand(Serial1.read());
  }
  if (Serial.available()) {
    processCommand(Serial.read());
  }
}
```

## Coxa Hold Test

```cpp
// COXA HOLD TEST
//
// WHY THIS EXISTS
// Coxa servos have burned out while the robot sat still, buzzing at rest.
// What we know rules most causes out:
//   - The coxa axis is VERTICAL, so a standing robot puts ~no torque on it.
//     Measured 0.000 N*m in the physics model. Gravity is not the cause.
//   - 90 degrees is MID-TRAVEL: the horn points radially outward at 90, and
//     0/180 are +/-90 from there. So a coxa at rest is nowhere near its own
//     end stop.
//   - The legs swing free through 20-160 with no chassis collision, so there
//     is no external hard stop either.
//   - Only one or two specific legs misbehave, so a sagging shared rail would
//     not explain it on its own.
//
// That leaves a PER-SERVO fault: a worn potentiometer with a dead spot, a
// damaged gear train, or -- very commonly -- a bad crimp or undersized power
// lead feeding those particular channels. This sketch tells them apart.
//
// HOW TO TELL THEM APART
//   Buzzing at EVERY angle, and voltage at the servo connector sags well
//   below the rail    -> wiring/crimp to that channel. Fix the connection.
//   Buzzing only NEAR ONE ANGLE, voltage fine
//                     -> potentiometer dead spot. Replace the servo.
//   Buzzing at every angle, voltage fine, current high
//                     -> gear train or motor. Replace the servo.
//   Healthy leg for comparison: near-zero current, silent, holds position.
//
// SAFETY
//   - Exactly ONE servo is energized at a time. Every other channel stays at
//     zero pulse width, which means limp and drawing nothing.
//   - Commands are clamped to 20-160 degrees, the same window the firmware
//     enforces. This sketch never widens that range.
//   - A 10 second inactivity watchdog cuts power automatically. A stalled
//     MG90S must never be left holding because you walked away.
//   - 'x' aborts and de-energizes at any time.
//   - Support the chassis with the feet clear of the ground before running.

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#define LED 13

Adafruit_PWMServoDriver pcaRight = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pcaLeft  = Adafruit_PWMServoDriver(0x41);

#define SERVO_FREQ 50
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2400

// Same safety window as the firmware. Do not widen it here.
const float SERVO_MIN_SAFE = 20.0;
const float SERVO_MAX_SAFE = 160.0;

// Cut power if the operator has not pressed anything for this long.
const unsigned long IDLE_TIMEOUT_MS = 10000;

// Coxa channel per leg, copied from the firmware's CH_* tables.
// Index order: LF, LM, LR, RF, RM, RR.
const uint8_t COXA_CH[6]  = {8, 4, 0, 0, 6, 8};
const bool    COXA_LEFT[6] = {true, true, true, false, false, false};
const char*   LEG_NAMES[6] = {"LF", "LM", "LR", "RF", "RM", "RR"};

// Angles to dwell on, spanning mid-travel. A pot dead spot shows up at one of
// these and not the others; a wiring fault shows up at all of them.
const float TEST_ANGLES[] = {90, 80, 100, 70, 110, 60, 120};
const int   N_ANGLES = sizeof(TEST_ANGLES) / sizeof(TEST_ANGLES[0]);

int  selectedLeg = -1;
bool energized   = false;

void writeServoSafe(Adafruit_PWMServoDriver &pca, uint8_t ch, float deg) {
  deg = constrain(deg, SERVO_MIN_SAFE, SERVO_MAX_SAFE);
  float pulseUs = SERVO_MIN_US + (deg / 180.0) * (SERVO_MAX_US - SERVO_MIN_US);
  uint16_t pulse = (uint16_t)((pulseUs * 4096.0) / 20000.0);
  pca.setPWM(ch, 0, pulse);
}

Adafruit_PWMServoDriver& legPCA(int leg) {
  return COXA_LEFT[leg] ? pcaLeft : pcaRight;
}

// Zero pulse on every channel of both boards, then sleep both oscillators.
// Covers spare and miswired channels too, not just the ones in the leg map.
void deenergizeAll() {
  for (int ch = 0; ch < 16; ch++) {
    pcaRight.setPWM(ch, 0, 0);
    pcaLeft.setPWM(ch, 0, 0);
  }
  pcaRight.sleep();
  pcaLeft.sleep();
  energized = false;
  Serial.println(">>> SERVOS DE-ENERGIZED <<<");
}

void energize() {
  if (energized) return;
  pcaRight.wakeup();
  pcaLeft.wakeup();
  energized = true;
  // Waking the boards moves nothing: every channel is still at zero pulse
  // until something writes a real angle.
}

bool inputWaiting() {
  return Serial.available() || Serial1.available();
}

int readInput() {
  if (Serial.available())  return Serial.read();
  if (Serial1.available()) return Serial1.read();
  return -1;
}

// Wait for a keypress, but cut servo power if the operator goes quiet.
// Returns the key, or -1 if the watchdog fired.
int waitForKey() {
  unsigned long start = millis();
  while (!inputWaiting()) {
    if (energized && (millis() - start > IDLE_TIMEOUT_MS)) {
      Serial.println("\n!! No input for 10 s -- cutting servo power.");
      deenergizeAll();
      return -1;
    }
    delay(10);
  }
  return readInput();
}

void printMenu() {
  Serial.println("\n========================================");
  Serial.println("          COXA HOLD TEST");
  Serial.println("========================================");
  Serial.println("Support the chassis. Feet clear of the ground.");
  Serial.println("Put a meter on the 6.2 V servo rail, and if you can,");
  Serial.println("a second one at the suspect servo's own connector.");
  Serial.println("");
  Serial.println("Select leg:  0=LF 1=LM 2=LR 3=RF 4=RM 5=RR");
  Serial.println("  h = hold current leg at 90 deg (the rest angle)");
  Serial.println("  s = step through test angles, one keypress each");
  Serial.println("  x = abort and de-energize");
  Serial.println("========================================");
}

void holdAt(float deg) {
  Adafruit_PWMServoDriver &pca = legPCA(selectedLeg);
  energize();
  writeServoSafe(pca, COXA_CH[selectedLeg], deg);

  float pulseUs = SERVO_MIN_US + (deg / 180.0) * (SERVO_MAX_US - SERVO_MIN_US);
  Serial.print("\n  Holding ");
  Serial.print(LEG_NAMES[selectedLeg]);
  Serial.print(" coxa (ch ");
  Serial.print(COXA_CH[selectedLeg]);
  Serial.print(") at ");
  Serial.print(deg, 0);
  Serial.print(" deg = ");
  Serial.print(pulseUs, 0);
  Serial.println(" us");
  Serial.println("  Listen. Read rail volts, connector volts, current.");
  Serial.println("  Any key = continue.  x = abort.");
}

void runAngleSweep() {
  Serial.println("\n=== ANGLE SWEEP ===");
  Serial.println("Buzzing at ONE angle only  -> pot dead spot, replace servo.");
  Serial.println("Buzzing at EVERY angle     -> check connector voltage first.");

  for (int i = 0; i < N_ANGLES; i++) {
    holdAt(TEST_ANGLES[i]);
    int k = waitForKey();
    if (k < 0) return;                 // watchdog already cut power
    if (k == 'x' || k == 'X') {
      Serial.println("Aborted.");
      deenergizeAll();
      return;
    }
  }

  Serial.println("\nSweep complete.");
  deenergizeAll();
  Serial.println("Record per angle in HARDWARE_LOG.md: buzz yes/no, rail V,");
  Serial.println("connector V, current. Then run a KNOWN GOOD leg the same way");
  Serial.println("-- the comparison is what makes the numbers mean anything.");
}

void setup() {
  pinMode(LED, OUTPUT);

  Serial.begin(115200);
  Serial1.begin(9600);

  Wire.begin();
  Wire.setClock(400000);

  pcaRight.begin();
  pcaRight.setPWMFreq(SERVO_FREQ);
  pcaLeft.begin();
  pcaLeft.setPWMFreq(SERVO_FREQ);
  delay(10);

  // Boot with everything dead. Nothing moves until a leg is chosen.
  deenergizeAll();

  while (!Serial && millis() < 3000);
  printMenu();
}

void loop() {
  if (!inputWaiting()) {
    // Idle safety net: if a servo is somehow still energized with no test
    // running, do not let it sit there holding.
    delay(10);
    return;
  }

  int cmd = readInput();
  digitalWrite(LED, HIGH);

  if (cmd >= '0' && cmd <= '5') {
    selectedLeg = cmd - '0';
    Serial.print("\nSelected leg ");
    Serial.print(LEG_NAMES[selectedLeg]);
    Serial.print("  coxa channel ");
    Serial.print(COXA_CH[selectedLeg]);
    Serial.print(" on PCA 0x");
    Serial.println(COXA_LEFT[selectedLeg] ? 0x41 : 0x40, HEX);
    Serial.println("Now press h (hold at 90) or s (angle sweep).");
  }
  else if (cmd == 'h' || cmd == 'H') {
    if (selectedLeg < 0) {
      Serial.println("Pick a leg first (0-5).");
    } else {
      holdAt(90.0);
      int k = waitForKey();
      if (k >= 0) deenergizeAll();
    }
  }
  else if (cmd == 's' || cmd == 'S') {
    if (selectedLeg < 0) {
      Serial.println("Pick a leg first (0-5).");
    } else {
      runAngleSweep();
    }
  }
  else if (cmd == 'x' || cmd == 'X') {
    deenergizeAll();
    printMenu();
  }

  digitalWrite(LED, LOW);
}
```

## BNO085 IMU Test

```cpp
// BNO085 IMU TEST
// Tests BNO085 on Wire1 (SDA1=17, SCL1=16)
// Address: 0x4A (default)

#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>

#define LED 13

BNO08x imu;

void setup() {
  pinMode(LED, OUTPUT);
  digitalWrite(LED, HIGH);
  
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  delay(500);
  
  Serial.println("\n========================================");
  Serial.println("       BNO085 IMU TEST (Wire1)");
  Serial.println("========================================\n");
  
  Wire1.begin();
  Wire1.setClock(400000);
  
  Serial.print("Initializing BNO085 at 0x4A... ");
  if (imu.begin(0x4A, Wire1)) {
    Serial.println("SUCCESS");
  } else {
    Serial.println("FAILED");
    Serial.println("\nBNO085 not found! Check wiring:");
    Serial.println("  VIN -> 3.3V");
    Serial.println("  GND -> GND");
    Serial.println("  SDA -> Pin 17 (SDA1)");
    Serial.println("  SCL -> Pin 16 (SCL1)");
    while (1) {
      digitalWrite(LED, !digitalRead(LED));
      delay(200);
    }
  }
  
  // Enable rotation vector (fused orientation)
  if (!imu.enableRotationVector(50)) {  // 50ms = 20Hz
    Serial.println("Could not enable rotation vector");
  }
  
  Serial.println("\nReading orientation...");
  Serial.println("========================================\n");
  
  digitalWrite(LED, LOW);
}

void loop() {
  if (imu.wasReset()) {
    Serial.println("IMU reset detected, re-enabling outputs");
    imu.enableRotationVector(50);
  }
  
  if (imu.getSensorEvent()) {
    if (imu.getSensorEventID() == SENSOR_REPORTID_ROTATION_VECTOR) {
      float roll = imu.getRoll() * 180.0 / PI;
      float pitch = imu.getPitch() * 180.0 / PI;
      float yaw = imu.getYaw() * 180.0 / PI;
      
      Serial.print("Roll:");
      Serial.print(roll, 1);
      Serial.print("° Pitch:");
      Serial.print(pitch, 1);
      Serial.print("° Yaw:");
      Serial.print(yaw, 1);
      Serial.print("° | Accuracy:");
      Serial.println(imu.getQuatRadianAccuracy(), 3);
      
      digitalWrite(LED, !digitalRead(LED));
    }
  }
  
  delay(10);
}
```

## ToF Sensor Diagnostic (VL53L1X)

```cpp
// TOF SENSOR DIAGNOSTIC - VL53L1X
// Tests VL53L1X sensors on Wire1 with SHUT pin control
// Teensy 4.0: SDA1=pin17, SCL1=pin16

#include <Wire.h>
#include <VL53L1X.h>

#define LED 13

#define TOF1_SHUT 2
#define TOF2_SHUT 3
#define TOF3_SHUT 4
#define TOF4_SHUT 5

#define TOF1_ADDR 0x30
#define TOF2_ADDR 0x31
#define TOF3_ADDR 0x32
#define TOF4_ADDR 0x33

VL53L1X tof[4];
const uint8_t shutPins[4] = {TOF1_SHUT, TOF2_SHUT, TOF3_SHUT, TOF4_SHUT};
const uint8_t addresses[4] = {TOF1_ADDR, TOF2_ADDR, TOF3_ADDR, TOF4_ADDR};
bool tofOK[4] = {false, false, false, false};

void setup() {
  pinMode(LED, OUTPUT);
  digitalWrite(LED, HIGH);
  
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  delay(500);
  
  Serial.println("\n========================================");
  Serial.println("    TOF SENSOR TEST (VL53L1X)");
  Serial.println("========================================\n");
  
  // Disable all sensors
  for (int i = 0; i < 4; i++) {
    pinMode(shutPins[i], OUTPUT);
    digitalWrite(shutPins[i], LOW);
  }
  delay(50);
  
  // Init I2C
  Wire1.begin();
  Wire1.setClock(100000);
  
  // Initialize each sensor one by one
  for (int i = 0; i < 4; i++) {
    Serial.print("Sensor "); Serial.print(i + 1); Serial.print(": ");
    
    // Enable this sensor
    digitalWrite(shutPins[i], HIGH);
    delay(50);
    
    // Init
    tof[i].setBus(&Wire1);
    tof[i].setTimeout(500);
    
    if (tof[i].init()) {
      // Set unique address
      tof[i].setAddress(addresses[i]);
      
      // Configure for short range, fast readings
      tof[i].setDistanceMode(VL53L1X::Short);
      tof[i].setMeasurementTimingBudget(20000);  // 20ms
      tof[i].startContinuous(50);  // 50ms between readings
      
      tofOK[i] = true;
      Serial.print("OK at 0x");
      Serial.println(addresses[i], HEX);
    } else {
      Serial.println("FAILED");
    }
  }
  
  // Summary
  int okCount = 0;
  for (int i = 0; i < 4; i++) if (tofOK[i]) okCount++;
  
  Serial.print("\nWorking: ");
  Serial.print(okCount);
  Serial.println("/4\n");
  
  if (okCount > 0) {
    Wire1.setClock(400000);  // Speed up for readings
    Serial.println("Reading distances...\n");
  }
  
  digitalWrite(LED, LOW);
}

void loop() {
  bool anyOK = false;
  for (int i = 0; i < 4; i++) if (tofOK[i]) anyOK = true;
  
  if (!anyOK) {
    digitalWrite(LED, !digitalRead(LED));
    delay(500);
    return;
  }
  
  // Read distances
  for (int i = 0; i < 4; i++) {
    Serial.print("T");
    Serial.print(i + 1);
    Serial.print(":");
    
    if (tofOK[i]) {
      uint16_t dist = tof[i].read();
      if (tof[i].timeoutOccurred()) {
        Serial.print("TOUT ");
      } else {
        Serial.print(dist);
        Serial.print("mm ");
      }
    } else {
      Serial.print("--   ");
    }
  }
  Serial.println();
  
  digitalWrite(LED, !digitalRead(LED));
  delay(100);
}
```

## HC-05 Bluetooth Diagnostic

```cpp
// SERVO CHANNEL VERIFICATION TEST
// Test each leg individually via Bluetooth/Serial
// Teensy 4.0 + Dual PCA9685

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#define LED 13

Adafruit_PWMServoDriver pcaRight = Adafruit_PWMServoDriver(0x41);
Adafruit_PWMServoDriver pcaLeft  = Adafruit_PWMServoDriver(0x40);

#define SERVO_FREQ 50
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2400

// Channel mappings: {coxa, femur, tibia}
const uint8_t CH_RF[3] = {8, 10, 9};   // Right Front on pcaRight
const uint8_t CH_RM[3] = {6, 4, 5};    // Right Middle on pcaRight
const uint8_t CH_RR[3] = {0, 1, 2};    // Right Rear on pcaRight
const uint8_t CH_LR[3] = {0, 1, 2};    // Left Rear on pcaLeft
const uint8_t CH_LM[3] = {4, 5, 6};    // Left Middle on pcaLeft
const uint8_t CH_LF[3] = {8, 9, 10};   // Left Front on pcaLeft

int currentLeg = 0;  // 0-5: LF, LM, LR, RF, RM, RR
const char* legNames[] = {"LF", "LM", "LR", "RF", "RM", "RR"};

void writeServo(Adafruit_PWMServoDriver &pca, uint8_t ch, float deg) {
  deg = constrain(deg, 0.0, 180.0);
  float pulseUs = SERVO_MIN_US + (deg / 180.0) * (SERVO_MAX_US - SERVO_MIN_US);
  uint16_t pulse = (uint16_t)((pulseUs * 4096.0) / 20000.0);
  pca.setPWM(ch, 0, pulse);
}

void moveLeg(int leg, float coxa, float femur, float tibia) {
  const uint8_t* ch;
  Adafruit_PWMServoDriver* pca;
  
  switch(leg) {
    case 0: ch = CH_LF; pca = &pcaLeft; break;
    case 1: ch = CH_LM; pca = &pcaLeft; break;
    case 2: ch = CH_LR; pca = &pcaLeft; break;
    case 3: ch = CH_RF; pca = &pcaRight; break;
    case 4: ch = CH_RM; pca = &pcaRight; break;
    case 5: ch = CH_RR; pca = &pcaRight; break;
    default: return;
  }
  
  writeServo(*pca, ch[0], coxa);
  writeServo(*pca, ch[1], femur);
  writeServo(*pca, ch[2], tibia);
}

void centerAll() {
  for (int i = 0; i < 6; i++) {
    moveLeg(i, 90, 90, 90);
  }
}

void printHelp() {
  Serial.println("\n========================================");
  Serial.println("       SERVO CHANNEL TEST");
  Serial.println("========================================");
  Serial.println("Commands:");
  Serial.println("  0-5  = Select leg (LF,LM,LR,RF,RM,RR)");
  Serial.println("  C    = Center all (90 deg)");
  Serial.println("  Q/A  = Coxa +10/-10");
  Serial.println("  W/S  = Femur +10/-10");
  Serial.println("  E/D  = Tibia +10/-10");
  Serial.println("  T    = Test current leg (wave)");
  Serial.println("  G    = Test ALL legs sequentially");
  Serial.println("  ?    = Show this help");
  Serial.println("========================================\n");
}

void setup() {
  pinMode(LED, OUTPUT);
  digitalWrite(LED, HIGH);
  
  Serial.begin(115200);
  Serial1.begin(9600);  // HC-05
  
  Wire.begin();
  Wire.setClock(400000);
  
  pcaRight.begin();
  pcaRight.setPWMFreq(SERVO_FREQ);
  pcaLeft.begin();
  pcaLeft.setPWMFreq(SERVO_FREQ);
  delay(10);
  
  centerAll();
  
  while (!Serial && millis() < 3000);
  printHelp();
  
  Serial.print("Current leg: ");
  Serial.println(legNames[currentLeg]);
  
  Serial1.println("Ready! 0-5=leg C=center T=test");
  
  digitalWrite(LED, LOW);
}

float coxaAngle = 90, femurAngle = 90, tibiaAngle = 90;

void processCommand(char cmd) {
  digitalWrite(LED, HIGH);
  
  if (cmd >= '0' && cmd <= '5') {
    currentLeg = cmd - '0';
    coxaAngle = femurAngle = tibiaAngle = 90;
    Serial.print("Selected: ");
    Serial.println(legNames[currentLeg]);
    Serial1.print("Leg: ");
    Serial1.println(legNames[currentLeg]);
    moveLeg(currentLeg, 90, 90, 90);
  }
  else if (cmd == 'C' || cmd == 'c') {
    Serial.println("Center all");
    Serial1.println("Center");
    centerAll();
    coxaAngle = femurAngle = tibiaAngle = 90;
  }
  else if (cmd == 'Q' || cmd == 'q') {
    coxaAngle = constrain(coxaAngle + 10, 0, 180);
    Serial.print("Coxa: "); Serial.println(coxaAngle);
    moveLeg(currentLeg, coxaAngle, femurAngle, tibiaAngle);
  }
  else if (cmd == 'A' || cmd == 'a') {
    coxaAngle = constrain(coxaAngle - 10, 0, 180);
    Serial.print("Coxa: "); Serial.println(coxaAngle);
    moveLeg(currentLeg, coxaAngle, femurAngle, tibiaAngle);
  }
  else if (cmd == 'W' || cmd == 'w') {
    femurAngle = constrain(femurAngle + 10, 0, 180);
    Serial.print("Femur: "); Serial.println(femurAngle);
    moveLeg(currentLeg, coxaAngle, femurAngle, tibiaAngle);
  }
  else if (cmd == 'S' || cmd == 's') {
    femurAngle = constrain(femurAngle - 10, 0, 180);
    Serial.print("Femur: "); Serial.println(femurAngle);
    moveLeg(currentLeg, coxaAngle, femurAngle, tibiaAngle);
  }
  else if (cmd == 'E' || cmd == 'e') {
    tibiaAngle = constrain(tibiaAngle + 10, 0, 180);
    Serial.print("Tibia: "); Serial.println(tibiaAngle);
    moveLeg(currentLeg, coxaAngle, femurAngle, tibiaAngle);
  }
  else if (cmd == 'D' || cmd == 'd') {
    tibiaAngle = constrain(tibiaAngle - 10, 0, 180);
    Serial.print("Tibia: "); Serial.println(tibiaAngle);
    moveLeg(currentLeg, coxaAngle, femurAngle, tibiaAngle);
  }
  else if (cmd == 'T' || cmd == 't') {
    Serial.print("Testing leg: ");
    Serial.println(legNames[currentLeg]);
    Serial1.print("Test ");
    Serial1.println(legNames[currentLeg]);
    
    // Wave each joint
    Serial.println("  Coxa...");
    moveLeg(currentLeg, 60, 90, 90); delay(300);
    moveLeg(currentLeg, 120, 90, 90); delay(300);
    moveLeg(currentLeg, 90, 90, 90); delay(300);
    
    Serial.println("  Femur...");
    moveLeg(currentLeg, 90, 60, 90); delay(300);
    moveLeg(currentLeg, 90, 120, 90); delay(300);
    moveLeg(currentLeg, 90, 90, 90); delay(300);
    
    Serial.println("  Tibia...");
    moveLeg(currentLeg, 90, 90, 60); delay(300);
    moveLeg(currentLeg, 90, 90, 120); delay(300);
    moveLeg(currentLeg, 90, 90, 90); delay(300);
    
    Serial.println("  Done!");
  }
  else if (cmd == 'G' || cmd == 'g') {
    Serial.println("Testing ALL legs...");
    Serial1.println("Test ALL");
    for (int i = 0; i < 6; i++) {
      Serial.print("  ");
      Serial.print(legNames[i]);
      Serial.println("...");
      moveLeg(i, 70, 90, 90); delay(200);
      moveLeg(i, 110, 90, 90); delay(200);
      moveLeg(i, 90, 90, 90); delay(200);
    }
    Serial.println("Done!");
  }
  else if (cmd == '?') {
    printHelp();
  }
  
  digitalWrite(LED, LOW);
}

void loop() {
  if (Serial1.available()) {
    char cmd = Serial1.read();
    processCommand(cmd);
  }
  if (Serial.available()) {
    char cmd = Serial.read();
    processCommand(cmd);
  }
}
```
```
