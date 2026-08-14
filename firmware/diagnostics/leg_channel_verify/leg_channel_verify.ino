// LEG CHANNEL VERIFICATION TEST
// Drives one leg at a time so you can confirm channel, centre and direction.
// Commands arrive over USB Serial or an HC-05 on Serial1 (9600 baud).
//
// !!! UNRESOLVED WIRING CONFLICT - CHECK BEFORE POWERING SERVOS
// This sketch declares pcaRight = 0x41 and pcaLeft = 0x40.
// The main controller, raw_channel_test and AGENTS.md all use the opposite:
// right = 0x40, left = 0x41.
// One of the two is wrong, so this sketch may drive the opposite side of the
// robot from the leg name it prints. Scan the I2C bus and confirm which board
// answers at which address before trusting any result from this sketch.
// Left as-is deliberately: the correct mapping is a hardware fact to be
// measured, not guessed from a file.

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
