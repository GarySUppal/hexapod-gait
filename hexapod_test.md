# Hexapod Test Sketches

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
