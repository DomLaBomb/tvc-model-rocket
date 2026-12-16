// Define the analog pin connected to the 22k/10k voltage divider
const int VBAT_PIN = A9; 

// Hardware and math constants
const float TEENSY_LOGIC_VOLTAGE = 3.292; 
const float DIVIDER_RATIO = 3.17;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  
  // Set the analog resolution to 10-bit (0-1023) 
  analogReadResolution(10);
  
  Serial.println("--- Voltage Detection Telemetry Test ---");
}

void loop() {
  // 1. Read the raw analog value (0 to 1023)
  int rawADC = analogRead(VBAT_PIN);
  
  // 2. Convert the raw value into the actual voltage seen at the pin (0V to 3.3V)
  float pinVoltage = (rawADC / 1023.0) * TEENSY_LOGIC_VOLTAGE;
  
  // 3. Multiply by the divider ratio to calculate the real 2S LiPo battery voltage
  float batteryVoltage = pinVoltage * DIVIDER_RATIO;
  
  // 4. Output the data
  Serial.print("Raw ADC: ");
  Serial.print(rawADC);
  Serial.print(" | Pin Voltage: ");
  Serial.print(pinVoltage, 3);
  Serial.print("V | True Battery Voltage: ");
  Serial.print(batteryVoltage, 2);
  Serial.println("V");
  
  delay(500); // Read twice a second for testing
}