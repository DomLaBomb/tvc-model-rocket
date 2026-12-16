// Assign these to the specific digital pins on your Teensy 4.0
const int LED_R = 0; 
const int LED_G = 2;
const int LED_B = 1;

void setup() {
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  
  // Start with all LEDs turned OFF (Active-Low logic)
  digitalWrite(LED_R, HIGH);
  digitalWrite(LED_G, HIGH);
  digitalWrite(LED_B, HIGH);
}

void loop() {
  // Test Red
  digitalWrite(LED_R, LOW);
  delay(1000);
  digitalWrite(LED_R, HIGH);
  
  // Test Green
  digitalWrite(LED_G, LOW);
  delay(1000);
  digitalWrite(LED_G, HIGH);
  
  // Test Blue
  digitalWrite(LED_B, LOW);
  delay(1000);
  digitalWrite(LED_B, HIGH);
  
  delay(1000); // Brief pause before restarting
}