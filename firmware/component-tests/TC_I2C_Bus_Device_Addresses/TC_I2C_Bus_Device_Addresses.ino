#include <Wire.h>

void setup() {
  Wire1.begin(); // Initializes the I2C bus on Pins 18 and 19
  Serial.begin(9600);
  delay(2000); // Wait for Serial Monitor to open
  Serial.println("I2C Scanner Initialized.");
}

void loop() {
  byte error, address;
  int nDevices = 0;

  Serial.println("Scanning I2C Bus...");

  for(address = 1; address < 127; address++ ) {
    Wire1.beginTransmission(address);
    error = Wire1.endTransmission();

    if (error == 0) {
      Serial.print("Success! Device found at address 0x");
      if (address < 16) {
        Serial.print("0");
      }
      Serial.println(address, HEX);
      nDevices++;
    }
  }
  
  if (nDevices == 0) {
    Serial.println("No I2C devices found. Check your wiring!");
  } else {
    Serial.println("Scan complete.");
  }
  
  delay(5000); // Wait 5 seconds before scanning again
}