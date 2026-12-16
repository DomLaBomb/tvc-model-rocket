// BNO085 + BMP388 on Wire1 (shared bus)
#include <Adafruit_BNO08x.h>
#include <Adafruit_BMP3XX.h>

#define BNO08X_INT 19
#define BNO08X_RESET 15
#define SEALEVELPRESSURE_HPA (1013.25)

Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

Adafruit_BMP3XX bmp;

unsigned long lastBmpRead = 0;

void setup(void) {
  Serial.begin(115200);
  while (!Serial) delay(10);

  Serial.println("BNO085 + BMP388 shared bus test");

  Wire1.begin();

  // --- BNO085 init ---
  bool found = false;
  for (int attempt = 1; attempt <= 5; attempt++) {
    Serial.print("Attempt "); Serial.print(attempt); Serial.println(" to find BNO08x...");
    if (bno08x.begin_I2C(BNO08x_I2CADDR_DEFAULT, &Wire1)) {
      found = true;
      break;
    }
    delay(200);
  }

  if (!found) {
    Serial.println("Failed to find BNO08x chip after 5 attempts");
    while (1) { delay(10); }
  }
  Serial.println("BNO08x Found!");
  setReports();

  // --- BMP388 init ---
  if (!bmp.begin_I2C(0x76, &Wire1)) {
    Serial.println("Failed to find BMP388 chip");
  } else {
    Serial.println("BMP388 Found!");
    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);
  }

  Serial.println("Reading events");
  delay(100);
}

void setReports(void) {
  Serial.println("Setting desired reports");
  if (!bno08x.enableReport(SH2_GAME_ROTATION_VECTOR)) {
    Serial.println("Could not enable game vector");
  }
}

void loop() {
  delay(10);

  if (bno08x.wasReset()) {
    Serial.print("sensor was reset ");
    setReports();
  }

  if (bno08x.getSensorEvent(&sensorValue)) {
    switch (sensorValue.sensorId) {
      case SH2_GAME_ROTATION_VECTOR:
        Serial.print("Game Rotation Vector - r: ");
        Serial.print(sensorValue.un.gameRotationVector.real);
        Serial.print(" i: ");
        Serial.print(sensorValue.un.gameRotationVector.i);
        Serial.print(" j: ");
        Serial.print(sensorValue.un.gameRotationVector.j);
        Serial.print(" k: ");
        Serial.println(sensorValue.un.gameRotationVector.k);
        break;
    }
  }

  // Read BMP388 every 500ms (it's much slower than the IMU)
  if (millis() - lastBmpRead > 500) {
    lastBmpRead = millis();
    if (bmp.performReading()) {
      Serial.print("Temp: "); Serial.print(bmp.temperature);
      Serial.print(" C, Pressure: "); Serial.print(bmp.pressure / 100.0);
      Serial.print(" hPa, Alt: "); Serial.print(bmp.readAltitude(SEALEVELPRESSURE_HPA));
      Serial.println(" m");
    } else {
      Serial.println("BMP388 read failed");
    }
  }
}