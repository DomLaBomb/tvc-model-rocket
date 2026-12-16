const int PYRO_1 = 18; // pyro 2 is pin 14

void setup() {
  pinMode(PYRO_1, OUTPUT);
  digitalWrite(PYRO_1, LOW); // Force it safe immediately on boot
  
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  
  Serial.println("--- Pyro Channel Test ---");
  Serial.println("Type 'f' and press Enter to FIRE the deployment charge.");
}

void loop() {
  if (Serial.available() > 0) {
    char command = Serial.read();
    
    if (command == 'f') {
      Serial.println("FIRING IN 3...");
      delay(1000);
      Serial.println("2...");
      delay(1000);
      Serial.println("1...");
      delay(1000);
      
      Serial.println("BOOM! (Pyro ON)");
      digitalWrite(PYRO_1, HIGH);
      
      delay(2000); // Hold the charge on for 2 seconds
      
      digitalWrite(PYRO_1, LOW);
      Serial.println("Charge Complete. (Pyro OFF)");
    }
  }
}