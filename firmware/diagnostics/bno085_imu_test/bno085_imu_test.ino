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
