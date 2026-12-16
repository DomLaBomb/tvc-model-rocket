const int PYRO_1 = 18; 
const int BUZZER_PIN = 8;
const int LED_R = 0;
const int LED_G = 2;
const int LED_B = 1;

void setup() {
  // 1. Initialize Pyro and force it safe immediately
  pinMode(PYRO_1, OUTPUT);
  digitalWrite(PYRO_1, LOW); 

  // 2. Initialize Indicators
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);

  // Force all LEDs OFF on boot (Active-Low Logic)
  digitalWrite(LED_R, HIGH);
  digitalWrite(LED_G, HIGH);
  digitalWrite(LED_B, HIGH);

  // 3. Autonomous 15-Second Safety Countdown
  for (int i = 15; i > 0; i--) {
    if (i > 3) {
      // T-15 to T-4: Slow Warning (1 flash/beep per second at 2000Hz)
      digitalWrite(LED_R, LOW); 
      tone(BUZZER_PIN, 2000);   
      delay(200);               
      
      digitalWrite(LED_R, HIGH); 
      noTone(BUZZER_PIN);
      delay(800);               
    } else {
      // T-3 to T-1: Rapid Warning (4 flashes/beeps per second at 4000Hz)
      for (int j = 0; j < 4; j++) {
        digitalWrite(LED_R, LOW);
        tone(BUZZER_PIN, 4000); 
        delay(100);
        
        digitalWrite(LED_R, HIGH);
        noTone(BUZZER_PIN);
        delay(150);
      }
    }
  }

  // 4. Ignition Sequence
  digitalWrite(PYRO_1, HIGH);
  delay(350); // 350ms pulse
  digitalWrite(PYRO_1, LOW);
  
  // 5. Post-Ignition Safe State
  digitalWrite(LED_G, LOW); // Turn Green LED ON to indicate the board is safe to approach
}

void loop() {
  // The board stays here indefinitely doing nothing.
}