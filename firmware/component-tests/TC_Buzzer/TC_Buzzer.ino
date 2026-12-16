// Define the Teensy pin connected to the 1k ohm resistor on the 2N2222A Base
const int BUZZER_PIN = 8; 

void setup() {
  pinMode(BUZZER_PIN, OUTPUT);
  Serial.begin(9600);
  
  // Wait a moment for serial monitor to open
  delay(2000); 
  Serial.println("Passive Buzzer Audio Telemetry Test Initialized.");
}

void loop() {
  // Test 1: Low-frequency pulse (Simulating a Low Battery Warning)
  Serial.println("Playing Low Tone...");
  tone(BUZZER_PIN, 1000); // 1000 Hz
  delay(1000);            // Play for 1 second
  noTone(BUZZER_PIN);     // Stop the sound
  delay(1000);
  
  // Test 2: Rapid high-frequency chirps (Simulating TVC Armed Status)
  Serial.println("Playing High-Frequency Chirps...");
  tone(BUZZER_PIN, 4000); // 4000 Hz (near resonant max volume)
  delay(150);
  noTone(BUZZER_PIN);
  delay(100);
  tone(BUZZER_PIN, 4000);
  delay(150);
  noTone(BUZZER_PIN);
  
  // Wait 3 seconds before restarting the diagnostic loop
  delay(3000); 
}