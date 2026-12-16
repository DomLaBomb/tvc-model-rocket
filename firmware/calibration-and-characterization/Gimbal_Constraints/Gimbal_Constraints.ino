// --- FINAL CALIBRATED SERVO CONSTANTS (Degrees) ---
const float PITCH_CENTER = 84.0f;
const float PITCH_MIN    = 56.0f;  // Corresponds to -5.02 deg gimbal
const float PITCH_MAX    = 110.0f; // Corresponds to +5.03 deg gimbal

const float YAW_CENTER   = 102.0f;
const float YAW_MIN      = 83.0f;  // Corresponds to -5.02 deg gimbal
const float YAW_MAX      = 127.0f; // Corresponds to +5.16 deg gimbal

// Teensy Servo.h default pulse width bounds (0 deg = 544 us, 180 deg = 2400 us)
const float SERVO_MIN_US = 544.0f;
const float SERVO_MAX_US = 2400.0f;

// Helper function: Converts a floating-point servo angle (0.0 to 180.0) to microseconds
int angleToMicroseconds(float angle_deg) {
  angle_deg = constrain(angle_deg, 0.0f, 180.0f);
  float micros = SERVO_MIN_US + (angle_deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
  return (int)round(micros);
}

// Converts PID gimbal angle (in degrees) to high-resolution Servo microsecond pulses
void writeGimbalServos(float delta_pitch_deg, float delta_yaw_deg) {
  // 1. Clamp PID gimbal commands to +/- 5.0 degrees
  delta_pitch_deg = constrain(delta_pitch_deg, -5.0f, 5.0f);
  delta_yaw_deg   = constrain(delta_yaw_deg,   -5.0f, 5.0f);

  // 2. Piecewise Linear Map for PITCH (keeps full floating-point precision)
  float pitchServoDeg;
  if (delta_pitch_deg >= 0.0f) {
    // Positive Pitch: +5.03 deg gimbal = +26 deg servo (84 -> 110)
    pitchServoDeg = PITCH_CENTER + (delta_pitch_deg / 5.03f) * (PITCH_MAX - PITCH_CENTER);
  } else {
    // Negative Pitch: -5.02 deg gimbal = -28 deg servo (84 -> 56)
    pitchServoDeg = PITCH_CENTER + (delta_pitch_deg / 5.02f) * (PITCH_CENTER - PITCH_MIN);
  }
  pitchServoDeg = constrain(pitchServoDeg, PITCH_MIN, PITCH_MAX);

  // 3. Piecewise Linear Map for YAW (keeps full floating-point precision)
  float yawServoDeg;
  if (delta_yaw_deg >= 0.0f) {
    // Positive Yaw: +5.16 deg gimbal = +25 deg servo (102 -> 127)
    yawServoDeg = YAW_CENTER + (delta_yaw_deg / 5.16f) * (YAW_MAX - YAW_CENTER);
  } else {
    // Negative Yaw: -5.02 deg gimbal = -19 deg servo (102 -> 83)
    yawServoDeg = YAW_CENTER + (delta_yaw_deg / 5.02f) * (YAW_CENTER - YAW_MIN);
  }
  yawServoDeg = constrain(yawServoDeg, YAW_MIN, YAW_MAX);

  // 4. Convert exact float angles to microseconds and actuate servos
  servoPitch.writeMicroseconds(angleToMicroseconds(pitchServoDeg));
  servoYaw.writeMicroseconds(angleToMicroseconds(yawServoDeg));
}