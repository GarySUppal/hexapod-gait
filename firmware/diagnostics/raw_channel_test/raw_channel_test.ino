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
