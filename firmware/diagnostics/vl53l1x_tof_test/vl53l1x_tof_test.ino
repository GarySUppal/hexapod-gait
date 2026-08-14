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
