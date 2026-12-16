// TVC Pitch Axis Slew Rate Test - Teensy 4.0
// On power up: servo goes to -5 deg, 15 s countdown (LED + buzzer), then
// servo snaps to +5 deg as fast as it can and holds there.

#include <Servo.h>

// ---------- Pins ----------
const int SERVO_PIN  = 7;   // Pitch
const int LED_R      = 0;
const int LED_G      = 2;
const int LED_B      = 1;
const int BUZZER_PIN = 8;

// ---------- Servo positions (servo degrees) ----------
const int POS_NEG5 = 56;    // motor at -5 deg
const int POS_POS5 = 110;   // motor at +5 deg

// ---------- Timing ----------
const int COUNTDOWN_SECONDS = 15;
const int BEEP_FREQ_HZ      = 2500;

// Set to true if your RGB LED is common-anode (LOW = on)
const bool LED_ACTIVE_LOW = true;

Servo servo;

void setLED(bool r, bool g, bool b) {
  digitalWrite(LED_R, (r != LED_ACTIVE_LOW));
  digitalWrite(LED_G, (g != LED_ACTIVE_LOW));
  digitalWrite(LED_B, (b != LED_ACTIVE_LOW));
}

// Blink blue + beep for onMs
void beep(int onMs) {
  setLED(false, false, true);
  tone(BUZZER_PIN, BEEP_FREQ_HZ);
  delay(onMs);
  noTone(BUZZER_PIN);
  setLED(false, false, false);
}

void setup() {
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  setLED(true, false, false);            // red = armed / waiting

  servo.attach(SERVO_PIN);
  servo.write(POS_NEG5);                 // go to -5 deg immediately

  delay(1000);                           // let the servo settle (counted in the 1st second below)

  // Countdown: 15 -> 1, each loop iteration is exactly 1 second
  for (int s = COUNTDOWN_SECONDS; s >= 1; s--) {
    unsigned long start = millis();

    if (s > 5) {
      // 15..6: one slow beep per second
      beep(100);
    } else if (s > 3) {
      // 5..4: two beeps per second
      beep(100); delay(150); beep(100);
    } else {
      // 3..1: four rapid beeps per second
      for (int i = 0; i < 4; i++) { beep(60); delay(90); }
    }

    setLED(true, false, false);          // back to red between beeps
    while (millis() - start < 1000) { }  // pad out to exactly 1 s
  }

  // ---------- GO ----------
  servo.write(POS_POS5);                 // snap to +5 deg
  setLED(false, true, false);            // green = fired

  // Confirmation beep (after the move command, so it doesn't add delay)
  tone(BUZZER_PIN, BEEP_FREQ_HZ);
  delay(700);
  noTone(BUZZER_PIN);
}

void loop() {
  // Hold at +5 deg. Nothing else to do.
}
