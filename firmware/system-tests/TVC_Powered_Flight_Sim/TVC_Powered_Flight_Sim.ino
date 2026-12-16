// ============================================================================
// TVC POWERED-FLIGHT BENCH SIMULATOR - TEENSY 4.0
// ----------------------------------------------------------------------------
// Uses the same sensor decoding, gain schedule, PID law and servo mapping as the
// flight sketch, and nothing else: no state machine, no flash, no SD, no
// barometer, and the pyro outputs are held LOW.
//
// Commands (Serial Monitor, 115200 baud, any line-ending setting):
//   S  Start / stop the simulated burn.
//        RUN = servos are driven by the gain-scheduled controller. The schedule
//              restarts from burn_frac = 0 at every start and holds the END
//              gains after T_BURN_SEC.
//        PRV = (preview) servos stay centered, but the controller command is
//              still computed from the live sensors, so you can tilt the
//              rocket by hand and watch what it WOULD command.
//   P  Pause / resume the printout.
//
// LED: green = PRV (servos centered), blue = RUN (servos active).
// RUN stops itself after AUTO_STOP_SEC to protect the servos (0 = never).
// ============================================================================

#include <Arduino.h>
#include <ctype.h>
#include <Wire.h>
#include <Servo.h>
#include <Adafruit_BNO08x.h>

// ============================================================================
// PINS (same as the flight sketch)
// ============================================================================
const int LED_R        = 0;
const int LED_B        = 1;
const int LED_G        = 2;
const int YAW_SERVO    = 6;
const int PITCH_SERVO  = 7;
const int BUZZER_PIN   = 8;
const int PYRO_2       = 14;
const int BNO08X_RESET = 15;
const int PYRO_1       = 18;
const int BNO08X_INT   = 19;

const bool LED_ACTIVE_LOW = true;   // common-anode RGB LED

// ============================================================================
// SETTINGS
// ============================================================================
const uint32_t AUTO_STOP_SEC   = 0;    // RUN shuts itself off after this long (0 = never)
const uint32_t PRINT_PERIOD_MS = 100;   // 10 Hz printout
const bool     USE_BNO_INT     = true;  // only poll the BNO when its INT pin is low (50 ms fail-safe)

// ============================================================================
// SERVO & LINKAGE CONSTANTS (copied from the flight sketch)
// ============================================================================
const float DELTA_MAX_DEG     = 5.0f;
const float PITCH_GIMBAL_SIGN =  1.0f;
const float YAW_GIMBAL_SIGN   = -1.0f;   // yaw servo is mounted upside down

const float PITCH_CENTER = 84.0f;
const float PITCH_MIN    = 56.0f;
const float PITCH_MAX    = 110.0f;

const float YAW_CENTER   = 102.0f;
const float YAW_MIN      = 83.0f;
const float YAW_MAX      = 127.0f;

const float SERVO_MIN_US = 544.0f;
const float SERVO_MAX_US = 2400.0f;

// ============================================================================
// GAIN SCHEDULE (copied from the flight sketch)
// ============================================================================
const float T_BURN_SEC     = 3.45f;

const float KP_PITCH_START = 0.85f;
const float KP_PITCH_END   = 0.70f;
const float KI_PITCH_START = 0.00f;
const float KI_PITCH_END   = 0.00f;
const float KD_PITCH_START = 0.22f;
const float KD_PITCH_END   = 0.18f;

const float KP_YAW_START   = 0.88f;
const float KP_YAW_END     = 0.72f;
const float KI_YAW_START   = 0.00f;
const float KI_YAW_END     = 0.00f;
const float KD_YAW_START   = 0.23f;
const float KD_YAW_END     = 0.19f;

const float INTEGRAL_LIMIT_DEG = 2.0f;
const float ALPHA_GYRO         = 0.50f;   // EMA low-pass on gyro rates

// ============================================================================
// STATE
// ============================================================================
Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

Servo servoPitch;
Servo servoYaw;

float pitch_deg = 0.0f, yaw_deg = 0.0f, roll_deg = 0.0f;
float pitch_rad = 0.0f, yaw_rad = 0.0f;
float raw_gyro_pitch_rps  = 0.0f, raw_gyro_yaw_rps  = 0.0f;
float filt_gyro_pitch_rps = 0.0f, filt_gyro_yaw_rps = 0.0f;
float accel_vertical_mps2 = 0.0f;

float err_sum_pitch = 0.0f, err_sum_yaw = 0.0f;
float cmd_pitch_deg = 0.0f, cmd_yaw_deg = 0.0f;
float servo_pitch_out = PITCH_CENTER, servo_yaw_out = YAW_CENTER;

bool     running        = true;   // true = RUN, false = PRV
uint32_t runStartMs     = 0;
bool     printEnabled   = true;
uint32_t lastBnoEventMs = 0;
uint32_t lastLoopMicros = 0;
uint32_t prevPassMicros = 0;

// ============================================================================
// HELPERS
// ============================================================================
void setRGB(bool r, bool g, bool b) {
  if (LED_ACTIVE_LOW) {
    digitalWrite(LED_R, !r);
    digitalWrite(LED_G, !g);
    digitalWrite(LED_B, !b);
  } else {
    digitalWrite(LED_R, r);
    digitalWrite(LED_G, g);
    digitalWrite(LED_B, b);
  }
}

int angleToMicroseconds(float angle_deg) {
  angle_deg = constrain(angle_deg, 0.0f, 180.0f);
  float pulse_us = SERVO_MIN_US + (angle_deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
  return (int)round(pulse_us);
}

// Identical to the flight sketch: sign flip first, then the piecewise-linear mapping
void writeGimbalServos(float delta_pitch_deg, float delta_yaw_deg) {
  float dp = constrain(PITCH_GIMBAL_SIGN * delta_pitch_deg, -DELTA_MAX_DEG, DELTA_MAX_DEG);
  float dy = constrain(YAW_GIMBAL_SIGN   * delta_yaw_deg,   -DELTA_MAX_DEG, DELTA_MAX_DEG);

  if (dp >= 0.0f) {
    servo_pitch_out = PITCH_CENTER + (dp / 5.03f) * (PITCH_MAX - PITCH_CENTER);
  } else {
    servo_pitch_out = PITCH_CENTER + (dp / 5.02f) * (PITCH_CENTER - PITCH_MIN);
  }
  servo_pitch_out = constrain(servo_pitch_out, PITCH_MIN, PITCH_MAX);

  if (dy >= 0.0f) {
    servo_yaw_out = YAW_CENTER + (dy / 5.16f) * (YAW_MAX - YAW_CENTER);
  } else {
    servo_yaw_out = YAW_CENTER + (dy / 5.02f) * (YAW_CENTER - YAW_MIN);
  }
  servo_yaw_out = constrain(servo_yaw_out, YAW_MIN, YAW_MAX);

  servoPitch.writeMicroseconds(angleToMicroseconds(servo_pitch_out));
  servoYaw.writeMicroseconds(angleToMicroseconds(servo_yaw_out));
}

void configureBNO085Reports() {
  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 10000);   // 100 Hz
  bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 10000);   // 100 Hz
  bno08x.enableReport(SH2_LINEAR_ACCELERATION,  10000);   // 100 Hz
}

void pollSensors() {
  if (bno08x.wasReset()) {
    configureBNO085Reports();
  }

  // Poll when INT is low, or at least every 50 ms as a fail-safe if the INT line is silent
  bool bnoReady = !USE_BNO_INT || (digitalRead(BNO08X_INT) == LOW) || (millis() - lastBnoEventMs > 50);
  while (bnoReady && bno08x.getSensorEvent(&sensorValue)) {
    lastBnoEventMs = millis();
    switch (sensorValue.sensorId) {
      case SH2_GAME_ROTATION_VECTOR: {
        float qr = sensorValue.un.gameRotationVector.real;
        float qi = sensorValue.un.gameRotationVector.i;
        float qj = sensorValue.un.gameRotationVector.j;
        float qk = sensorValue.un.gameRotationVector.k;

        // Tilt of the long axis (same math as the flight sketch)
        float vx = 2.0f * (qi * qk - qr * qj);
        float vy = 2.0f * (qr * qi + qj * qk);
        float vz = 1.0f - 2.0f * (qi * qi + qj * qj);
        pitch_deg = atan2f(vx, vz) * RAD_TO_DEG;
        yaw_deg   = atan2f(vy, vz) * RAD_TO_DEG;
        pitch_rad = pitch_deg * DEG_TO_RAD;
        yaw_rad   = yaw_deg   * DEG_TO_RAD;

        // Roll = rotation about the long axis (sensor +Z), right-hand rule.
        // Display only: the controller does not use it. The Game Rotation Vector has
        // no magnetometer, so roll is relative to the tare/boot heading and can creep.
        roll_deg = atan2f(2.0f * (qr * qk + qi * qj),
                          1.0f - 2.0f * (qj * qj + qk * qk)) * RAD_TO_DEG;
        break;
      }

      case SH2_GYROSCOPE_CALIBRATED: {
        // Body-frame gyro: pitch = -Y, yaw = +X, roll = Z (matches the flight sketch)
        raw_gyro_pitch_rps = -sensorValue.un.gyroscope.y;
        raw_gyro_yaw_rps   =  sensorValue.un.gyroscope.x;
        break;
      }

      case SH2_LINEAR_ACCELERATION: {
        // Long axis is sensor Z (+Z = toward the nose when upright)
        accel_vertical_mps2 = sensorValue.un.linearAcceleration.z;
        break;
      }
    }
  }
}

// Same control law as STATE_POWERED_FLIGHT. In PRV it runs with burn_frac = 0 and
// does not integrate, so the command shown is what the controller would output.
void computeControl(float dtCtl) {
  float burn_frac = 0.0f;
  if (running) {
    float runSec = (millis() - runStartMs) * 0.001f;
    burn_frac = constrain(runSec / T_BURN_SEC, 0.0f, 1.0f);
  }

  float Kp_p = KP_PITCH_START + burn_frac * (KP_PITCH_END - KP_PITCH_START);
  float Ki_p = KI_PITCH_START + burn_frac * (KI_PITCH_END - KI_PITCH_START);
  float Kd_p = KD_PITCH_START + burn_frac * (KD_PITCH_END - KD_PITCH_START);

  float Kp_y = KP_YAW_START   + burn_frac * (KP_YAW_END   - KP_YAW_START);
  float Ki_y = KI_YAW_START   + burn_frac * (KI_YAW_END   - KI_YAW_START);
  float Kd_y = KD_YAW_START   + burn_frac * (KD_YAW_END   - KD_YAW_START);

  float err_p = 0.0f - pitch_rad;
  float err_y = 0.0f - yaw_rad;

  if (running) {
    err_sum_pitch += err_p * dtCtl;
    err_sum_yaw   += err_y * dtCtl;
    if (Ki_p > 0.0f) {
      float max_sum = (INTEGRAL_LIMIT_DEG * DEG_TO_RAD) / Ki_p;
      err_sum_pitch = constrain(err_sum_pitch, -max_sum, max_sum);
    }
    if (Ki_y > 0.0f) {
      float max_sum = (INTEGRAL_LIMIT_DEG * DEG_TO_RAD) / Ki_y;
      err_sum_yaw = constrain(err_sum_yaw, -max_sum, max_sum);
    }
  }

  float raw_cmd_p_rad = (Kp_p * err_p) + (Ki_p * err_sum_pitch) - (Kd_p * filt_gyro_pitch_rps);
  float raw_cmd_y_rad = (Kp_y * err_y) + (Ki_y * err_sum_yaw)   - (Kd_y * filt_gyro_yaw_rps);
  cmd_pitch_deg = constrain(raw_cmd_p_rad * RAD_TO_DEG, -DELTA_MAX_DEG, DELTA_MAX_DEG);
  cmd_yaw_deg   = constrain(raw_cmd_y_rad * RAD_TO_DEG, -DELTA_MAX_DEG, DELTA_MAX_DEG);
}

void startRun() {
  err_sum_pitch = 0.0f;
  err_sum_yaw   = 0.0f;
  runStartMs    = millis();
  running       = true;
  Serial.println(F(">>> RUN: servos active, gain schedule restarted at burn_frac = 0"));
  tone(BUZZER_PIN, 3000, 120);
}

void stopRun(const __FlashStringHelper *why) {
  running = false;
  writeGimbalServos(0.0f, 0.0f);
  Serial.print(F(">>> STOPPED ("));
  Serial.print(why);
  Serial.println(F("): servos centered, preview mode"));
  tone(BUZZER_PIN, 1500, 120);
}

void handleCommands() {
  while (Serial.available()) {
    char c = (char)toupper(Serial.read());
    if (c == 'S') {
      if (running) stopRun(F("manual"));
      else         startRun();
    } else if (c == 'P') {
      printEnabled = !printEnabled;
      Serial.println(printEnabled ? F("Printout ON") : F("Printout PAUSED"));
    }
  }
}

void printStatus() {
  if (!printEnabled) return;
  static uint32_t lastMs = 0;
  static uint8_t  rowCount = 0;
  uint32_t t = millis();
  if (t - lastMs < PRINT_PERIOD_MS) return;
  lastMs = t;

  char line[128];

  // Column header on the first row and every 20 rows after that
  if (rowCount == 0) {
    snprintf(line, sizeof(line), "%4s %7s %7s %7s %8s %8s %7s %7s %7s",
             "Mode", "Pitch", "Yaw", "Roll", "GyroP", "GyroY", "Acc", "CmdP", "CmdY");
    Serial.println(line);
  }
  rowCount = (rowCount + 1) % 20;

  snprintf(line, sizeof(line), "%4s %7.1f %7.1f %7.1f %8.1f %8.1f %7.2f %7.2f %7.2f",
           running ? "RUN" : "PRV",
           pitch_deg, yaw_deg, roll_deg,
           filt_gyro_pitch_rps * RAD_TO_DEG, filt_gyro_yaw_rps * RAD_TO_DEG,
           accel_vertical_mps2,
           cmd_pitch_deg, cmd_yaw_deg);
  Serial.println(line);
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000);

  // Pyro outputs: this sketch never fires anything, so hold both LOW first thing
  pinMode(PYRO_1, OUTPUT);
  pinMode(PYRO_2, OUTPUT);
  digitalWrite(PYRO_1, LOW);
  digitalWrite(PYRO_2, LOW);

  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  setRGB(true, true, false);   // yellow while starting up

  servoPitch.attach(PITCH_SERVO);
  servoYaw.attach(YAW_SERVO);
  writeGimbalServos(0.0f, 0.0f);

  Wire1.begin();
  Wire1.setClock(400000);
  delay(100);   // let the BNO085 finish its power-on reset

  pinMode(BNO08X_INT, INPUT_PULLUP);
  Serial.println(F("Initializing BNO085 on Wire1..."));
  bool bnoFound = false;
  for (int attempt = 1; attempt <= 5 && !bnoFound; attempt++) {
    bnoFound = bno08x.begin_I2C(0x4A, &Wire1) || bno08x.begin_I2C(0x4B, &Wire1);
    if (!bnoFound) delay(200);
  }
  if (!bnoFound) {
    Serial.println(F("ERROR: BNO085 not found on Wire1 (pins 16/17). Check power and SDA1/SCL1."));
    while (1) {
      setRGB(true, false, false); tone(BUZZER_PIN, 1200); delay(150);
      setRGB(false, false, false); noTone(BUZZER_PIN);    delay(150);
    }
  }
  Serial.println(F("BNO085 initialized."));
  configureBNO085Reports();

  Wire1.setClock(400000);   // re-apply: the library begin() calls can reset the bus speed

  Serial.println();
  Serial.println(F("TVC powered-flight simulator ready."));
  Serial.println(F("  S = start/stop simulated burn   P = pause/resume printout"));
  Serial.println(F("  PRV = servos centered, command previewed   RUN = servos active"));
  if (AUTO_STOP_SEC > 0) {
    Serial.print(F("  RUN auto-stops after ")); Serial.print(AUTO_STOP_SEC); Serial.println(F(" s"));
  }
  Serial.println();

  setRGB(false, true, false);
  lastLoopMicros = micros();
  prevPassMicros = lastLoopMicros;
}

// ============================================================================
// MAIN LOOP (fixed 100 Hz schedule, same as the flight sketch)
// ============================================================================
void loop() {
  handleCommands();
  pollSensors();

  uint32_t nowMicros = micros();
  if (nowMicros - lastLoopMicros < 10000) return;
  float dt = (nowMicros - prevPassMicros) * 1e-6f;   // actual time since the previous pass
  prevPassMicros = nowMicros;
  lastLoopMicros += 10000;                           // fixed schedule so lateness doesn't accumulate
  if (nowMicros - lastLoopMicros >= 10000) lastLoopMicros = nowMicros;   // fell a full period behind: resync
  float dtCtl = fminf(dt, 0.025f);

  // Gyro low-pass filter (same as flight)
  filt_gyro_pitch_rps = (ALPHA_GYRO * raw_gyro_pitch_rps) + ((1.0f - ALPHA_GYRO) * filt_gyro_pitch_rps);
  filt_gyro_yaw_rps   = (ALPHA_GYRO * raw_gyro_yaw_rps)   + ((1.0f - ALPHA_GYRO) * filt_gyro_yaw_rps);

  // Auto-stop to protect the servos
  if (running && AUTO_STOP_SEC > 0 && (millis() - runStartMs) >= AUTO_STOP_SEC * 1000UL) {
    stopRun(F("auto-stop timer"));
  }

  computeControl(dtCtl);

  if (running) {
    writeGimbalServos(cmd_pitch_deg, cmd_yaw_deg);
    setRGB(false, false, true);      // blue
  } else {
    writeGimbalServos(0.0f, 0.0f);   // hold center; cmd_* above is preview only
    setRGB(false, true, false);      // green
  }

  printStatus();
}
