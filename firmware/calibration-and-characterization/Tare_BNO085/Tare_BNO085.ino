#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <sh2.h>
#include <sh2_util.h>

#define BNO08X_RESET 15 
#define BNO08X_INT   19 // Uses Wire1 on Pins 16 (SCL1) & 17 (SDA1)

Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  Wire1.begin();
  if (!bno08x.begin_I2C(0x4A, &Wire1, BNO08X_INT)) {
    Serial.println("Error: BNO085 not found on Wire1 (0x4A)!");
    while (1);
  }

  // Enable Game Rotation Vector at 100 Hz (10,000 us)
  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 10000);

  Serial.println("--- BNO085 Vertical Setup Ready ---");
  Serial.println("  Send 't'     -> Tare upright position to 0 deg & save to Flash");
  Serial.println("  Send 'clear' -> Clear saved Tare back to factory default");
}

void loop() {
  // 1. Check for Serial Commands
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd == "t") {
      // Tare all axes (0x07) using Game Rotation Vector (1) and save to Flash
      if (sh2_setTareNow(0x07, 1) == SH2_OK) {
        sh2_persistTare();
        Serial.println(">>> TARED & SAVED TO FLASH PERMANENTLY <<<");
      }
    } 
    else if (cmd == "clear") {
      sh2_clearTare();
      sh2_persistTare();
      Serial.println(">>> FACTORY TARE RESTORED <<<");
    }
  }

  // 2. Read & Convert IMU Data
  if (bno08x.wasReset()) {
    bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 10000);
  }

  if (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      
      float qr = sensorValue.un.gameRotationVector.real;
      float qi = sensorValue.un.gameRotationVector.i;
      float qj = sensorValue.un.gameRotationVector.j;
      float qk = sensorValue.un.gameRotationVector.k;

      // Remap sensor quaternion (X=Down, Y=Right, Z=Out) so -X is treated as Up (+Z):
      // New Up    = -X_sensor (-qi)
      // New Pitch = +Y_sensor (+qj)
      // New Yaw   = +Z_sensor (+qk)
      float w =  qr;
      float x =  qj; // Rotation about Y-axis (Pitch)
      float y =  qk; // Rotation about Z-axis (Yaw)
      float z = -qi; // Rotation about -X-axis (Vertical Roll)

      // Standard Euler conversion on the remapped vertical frame (0 deg when upright)
      float pitch = atan2(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * 57.2958f;
      
      float sinYaw = 2.0f * (w * y - z * x);
      sinYaw = constrain(sinYaw, -1.0f, 1.0f);
      float yaw = asin(sinYaw) * 57.2958f;

      float roll = atan2(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * 57.2958f;

      // Print at 10 Hz
      if (millis() - lastPrint >= 100) {
        lastPrint = millis();
        Serial.print("Pitch (Y): "); Serial.print(pitch, 2);
        Serial.print("° | Yaw (Z): "); Serial.print(yaw, 2);
        Serial.print("° | Roll (X): "); Serial.print(roll, 2);
        Serial.println("°");
      }
    }
  }
}