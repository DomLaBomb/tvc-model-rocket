// ============================================================================
// TVC MODEL ROCKET FLIGHT SOFTWARE - TEENSY 4.0
// Sensors: BNO085 (Wire1: SDA1=17, SCL1=16) + BMP388 Barometer (0x76)
// Storage: Direct GD25Q16 SPI Flash (CS=10) -> Post-Flight Offload to MicroSD (CS=9)
// ============================================================================

#include <Arduino.h>
#include <stddef.h>
#include <Wire.h>
#include <SPI.h>
#include <Servo.h>
#include <SD.h>
#include <Adafruit_BNO08x.h>
#include <Adafruit_BMP3XX.h>

// ============================================================================
// 1. PIN DEFINITIONS
// ============================================================================

const int LED_R        = 0;
const int LED_B        = 1;
const int LED_G        = 2;
const int YAW_SERVO    = 6;
const int PITCH_SERVO  = 7;
const int BUZZER_PIN   = 8;
const int SD_CS        = 9;
const int FLASH_CS     = 10;
const int PYRO_2       = 14;  // Backup Apogee Charge
const int BNO08X_RESET = 15;
const int SCL_PIN      = 16;  // Teensy 4.0 Wire1 SCL1
const int SDA_PIN      = 17;  // Teensy 4.0 Wire1 SDA1
const int PYRO_1       = 18;  // Primary Apogee Charge
const int BNO08X_INT   = 19;
const int VBAT_PIN     = 23;  // Analog Voltage Divider Pin (A9)

// Common-Anode RGB LED uses Active-Low logic (LOW = ON, HIGH = OFF)
const bool LED_ACTIVE_LOW = true;
uint16_t currentTone = 0;

// ============================================================================
// 2. CALIBRATED SERVO & LINKAGE CONSTANTS (FROM BENCH TESTS)
// ============================================================================

const float DELTA_MAX_DEG  = 5.0f;  // Software gimbal clamp (+/- 5.0 deg)
const float PITCH_GIMBAL_SIGN =  1.0f;   // +1 = servo direction matches controller convention
const float YAW_GIMBAL_SIGN   = -1.0f;   // yaw servo is mounted upside down, so its direction is reversed

// Pitch Servo Endpoints (Pin 7)
const float PITCH_CENTER   = 84.0f;
const float PITCH_MIN      = 56.0f; // Corresponds to -5.02 deg gimbal
const float PITCH_MAX      = 110.0f;// Corresponds to +5.03 deg gimbal

// Yaw Servo Endpoints (Pin 6)
const float YAW_CENTER     = 102.0f;
const float YAW_MIN        = 83.0f; // Corresponds to -5.02 deg gimbal
const float YAW_MAX        = 127.0f;// Corresponds to +5.16 deg gimbal

const float SERVO_MIN_US   = 544.0f;
const float SERVO_MAX_US   = 2400.0f;

// ============================================================================
// 3. MATLAB TUNED PID GAINS & MOTOR TIMELINE (ESTES F15)
// ============================================================================

const float T_BURN_SEC     = 3.45f; // Estes F15 burn time (seconds)

// Pitch Axis (Inner Gimbal) Gain Schedule
const float KP_PITCH_START = 0.85f;
const float KP_PITCH_END   = 0.70f;
const float KI_PITCH_START = 0.00f;
const float KI_PITCH_END   = 0.00f;
const float KD_PITCH_START = 0.22f;
const float KD_PITCH_END   = 0.18f;

// Yaw Axis (Outer Gimbal) Gain Schedule
const float KP_YAW_START   = 0.88f;
const float KP_YAW_END     = 0.72f;
const float KI_YAW_START   = 0.00f;
const float KI_YAW_END     = 0.00f;
const float KD_YAW_START   = 0.23f;
const float KD_YAW_END     = 0.19f;

const float INTEGRAL_LIMIT_DEG = 2.0f;
const float ALPHA_GYRO         = 0.50f; // EMA Low-Pass Filter for Gyro Rates

// ============================================================================
// 4. STATE MACHINE & BATTERY THRESHOLDS
// ============================================================================

const bool FLIGHT_MODE                = false; // true for flight, forces every bench feature off 
const bool TEST_BYPASS_BATTERY        = !FLIGHT_MODE && true;
const bool ENABLE_SERIAL_COMMANDS     = !FLIGHT_MODE && true;
const float TEENSY_LOGIC_VOLTAGE      = 3.292f;// Measured from my board
const float VBAT_CALIB_MULTIPLIER     = 3.17f; // Calibrated by dividing 7.4V rail voltage by pin 23(VBAT_SENSE) voltage
const float VBAT_MIN_THRESHOLD        = 7.20f; // 2S LiPo minimum safe launch voltage
const float VBAT_CLEAR_THRESHOLD      = 7.40f; // must rise above this to clear the alarm
const uint32_t VBAT_LOW_CONFIRM_MS    = 1000;  // Voltage must stay low this long
const float VBAT_FILTER_ALPHA         = 0.10f; // ~100 ms smoothing for the check

const float LIFTOFF_ACCEL_MPS2        = 6.0f;  // > 0.6G linear vertical acceleration
const float BURNOUT_ACCEL_MPS2        = -1.5f; // Drag deceleration backup trigger
const uint32_t APOGEE_CONFIRM_MS      = 250;   // Continuous altitude drop to confirm apogee
const uint32_t PYRO_DURATION_MS       = 350;   // MOSFET firing pulse duration
const uint32_t PYRO2_DELAY_MS         = 500;   // Backup charge delay after Primary
const uint32_t LANDING_STABLE_MS      = 5000;  // 5s of stable altitude (< +/- 0.5m)
const uint32_t LANDING_MIN_TIME_MS    = 10000; // no landing declared sooner than this after chute deploy
const uint32_t LANDING_NOBARO_MS      = 20000; // fallback landing time if baro is missing
const uint32_t APOGEE_MIN_TIME_MS     = 2000;  // no apogee detection before this time after liftoff
const float    APOGEE_DROP_M          = 0.35f; // how far below peak counts as "dropping"
uint8_t liftoffCount                  = 0;
const uint8_t LIFTOFF_CONFIRM_SAMPLES = 5;   // 5 x 10 ms = 50 ms sustained
const float    MIN_DEPLOY_ALT_M       = 5.0f;
const uint32_t APOGEE_BACKUP_MS       = 6500;  // drag-free apogee is ~5.2-5.4 s; tune to flight data
const float    BURN_CONFIRM_VEL_MPS   = 3.0f;  // integrated velocity that proves a real burn
const float    BURN_CONFIRM_TIME_S    = 1.5f;  // abort if flight isn't confirmed by this time
const bool     REQUIRE_BARO           = true;  // set true for flight, false only for bench tests without a baro
const uint32_t BARO_PERIOD_MS         = 40;     // 25 Hz baro reads
const bool DEBUG_LOOP_TIMING          = !FLIGHT_MODE && true;
const bool DEBUG_SENSOR_PRINT         = !FLIGHT_MODE && true;
const bool     USE_BNO_INT            = true;   // only poll the BNO when its INT pin is low
uint32_t       lastBnoEventMs         = 0;      // 
bool           streamEnabled          = true;   // toggled by the 'P' command

enum FlightState : uint8_t {
  STATE_GROUND_IDLE       = 0,
  STATE_POWERED_FLIGHT    = 1,
  STATE_UNPOWERED_FLIGHT  = 2,
  STATE_BALLISTIC_DESCENT = 3,
  STATE_CHUTE_DESCENT     = 4,
  STATE_LANDING_SAFE      = 5
};

FlightState currentState = STATE_GROUND_IDLE;
bool lowBatteryLockout   = false; // true = pad alarm on, TVC disabled in flight (liftoff/recovery NOT blocked)

// ============================================================================
// 5. TELEMETRY DATA STRUCTURE (64 BYTES - EXACTLY 4 PACKETS PER 256B FLASH PAGE)
// ============================================================================

struct __attribute__((packed)) TelemetryPacket {
  int32_t timestamp_ms;
  uint8_t  flight_state;
  uint8_t  pyro_flags;      // Bit 0: Pyro1 Fired, Bit 1: Pyro2 Fired
  uint16_t reserved;
  float    pitch_deg;
  float    yaw_deg;
  float    gyro_pitch_dps;
  float    gyro_yaw_dps;
  float    cmd_pitch_deg;
  float    cmd_yaw_deg;
  float    servo_pitch_deg;
  float    servo_yaw_deg;
  float    accel_z_mps2;
  float    altitude_m;
  float    max_altitude_m;
  float    vbat_volts;
  uint32_t padding;
  uint32_t magic_marker;    // 0xA55A1234 validates recorded packet in Flash
}; // Total size: 64 bytes

static_assert(sizeof(TelemetryPacket) == 64, "TelemetryPacket size mismatch");

const uint32_t PACKET_MAGIC         = 0xA55A1234;
const uint32_t GD25Q16_JEDEC_ID     = 0xC84015; // 0xC84015 <-- Change to "0x000000" to test flash fault detection
const uint32_t FLASH_CAPACITY_BYTES = 2UL * 1024UL * 1024UL; // 2 MB (GD25Q16)
uint32_t flashWriteAddr             = 0;
uint32_t flashLogStartAddr          = 0;      // where THIS flight's log begins
uint32_t flashPriorEndAddr          = 0;      // end of old data preserved at boot
bool     priorOffloaded             = false;
const uint32_t FLASH_SECTOR_BYTES   = 4096;
bool flashOffloadComplete           = false;
bool     flashOK                    = true;   // false = logging disabled after a flash failure
const uint16_t RING_SIZE            = 200;    // 2 s at 100 Hz (12.8 KB of RAM)
const uint8_t  DRAIN_PER_PASS       = 3;      // packets written to flash per loop pass
TelemetryPacket ring[RING_SIZE];              //
uint16_t ringHead                   = 0;      // next slot to write
uint16_t ringCount                  = 0;      // packets waiting to go to flash
const uint32_t SD_RETRY_INTERVAL_MS = 5000;   // wait between offload attempts
const uint8_t  SD_MAX_ATTEMPTS      = 10;     // give up retrying after this many
uint8_t  offloadAttempts            = 0;      // 
uint32_t lastOffloadAttemptMs       = 0;      // 
bool offloadFlashToSD(uint32_t startAddr, uint32_t endAddr);  // forward declaration

// ============================================================================
// 6. HARDWARE OBJECTS & GLOBAL STATE VARIABLES
// ============================================================================

Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

Adafruit_BMP3XX bmp;
bool bmpAvailable = false;

Servo servoPitch;
Servo servoYaw;

// Measured Sensor Values
float pitch_rad = 0.0f, yaw_rad = 0.0f;
float pitch_deg = 0.0f, yaw_deg = 0.0f;
float raw_gyro_pitch_rps = 0.0f, raw_gyro_yaw_rps = 0.0f;
float filt_gyro_pitch_rps = 0.0f, filt_gyro_yaw_rps = 0.0f;
float accel_vertical_mps2 = 0.0f;

// Barometer Altitude Variables
float groundPressure_hPa = 1013.25f;
float currentAltitude_m  = 0.0f;
float filteredAltitude_m = 0.0f;
float maxAltitude_m      = 0.0f;
float landingRefAlt_m    = 0.0f;

// PID State Variables
float err_sum_pitch = 0.0f, err_sum_yaw = 0.0f;
float cmd_pitch_deg = 0.0f, cmd_yaw_deg = 0.0f;
float servo_pitch_out = PITCH_CENTER, servo_yaw_out = YAW_CENTER;

// Timers
uint32_t lastLoopMicros   = 0;
uint32_t prevPassMicros   = 0;      // actual time of the previous pass (for dt)
uint32_t liftoffTimeMs    = 0;
uint32_t apogeeStartMs    = 0;
uint32_t ballisticEntryMs = 0;
uint32_t landingStableMs  = 0;
uint32_t chuteEntryMs     = 0;
bool     pyro1Fired       = false;
bool     pyro2Fired       = false;
float    vbatVolts        = 8.4f;
float    vbatFiltered     = 8.4f;   // smoothed copy used only for the lockout check
float    vertVel_mps      = 0.0f;   // velocity integrated from accel_vertical_mps2 during the burn
bool     burnConfirmed    = false;  // IMU says the rocket is really flying
uint32_t lastBaroMs       = 0;
uint32_t baroMaxUs        = 0;      // longest performReading() seen (diagnostic)
uint32_t lowVoltStartMs   = 0;      // when the voltage first dropped below the threshold

// Real flight is confirmed by EITHER the IMU (integrated velocity) OR the baro (altitude gain).
// A pad bump would have to fool both.
bool flightConfirmed() {
  return burnConfirmed || maxAltitude_m > MIN_DEPLOY_ALT_M;
}

// ============================================================================
// HELPER: DIRECT GD25Q16 SPI FLASH DRIVER (NO EXTERNAL LIBRARY CONFLICT)
// ============================================================================

SPISettings flashSPI(20000000, MSBFIRST, SPI_MODE0); // 20 MHz SPI

bool flashWaitReady(uint32_t timeoutMs = 500) {
  uint32_t start = millis();
  SPI.beginTransaction(flashSPI);
  digitalWrite(FLASH_CS, LOW);
  SPI.transfer(0x05);
  bool ok = true;
  while (SPI.transfer(0x00) & 0x01) {
    if (millis() - start > timeoutMs) { ok = false; break; }
  }
  digitalWrite(FLASH_CS, HIGH);
  SPI.endTransaction();
  return ok;
}

void flashWriteEnable() {
  SPI.beginTransaction(flashSPI);
  digitalWrite(FLASH_CS, LOW);
  SPI.transfer(0x06); // Write Enable (WREN)
  digitalWrite(FLASH_CS, HIGH);
  SPI.endTransaction();
}

uint32_t flashReadJEDECID() {
  SPI.beginTransaction(flashSPI);
  digitalWrite(FLASH_CS, LOW);
  SPI.transfer(0x9F); // Read JEDEC ID
  uint32_t id  = (uint32_t)SPI.transfer(0) << 16;
  id          |= (uint32_t)SPI.transfer(0) << 8;
  id          |= (uint32_t)SPI.transfer(0);
  digitalWrite(FLASH_CS, HIGH);
  SPI.endTransaction();
  return id;
}

void flashEraseSector4K(uint32_t addr) {
  flashWaitReady();
  flashWriteEnable();
  SPI.beginTransaction(flashSPI);
  digitalWrite(FLASH_CS, LOW);
  SPI.transfer(0x20); // Sector Erase (4KB)
  SPI.transfer((addr >> 16) & 0xFF);
  SPI.transfer((addr >> 8)  & 0xFF);
  SPI.transfer(addr & 0xFF);
  digitalWrite(FLASH_CS, HIGH);
  SPI.endTransaction();
  flashWaitReady();
}

void flashReadBytes(uint32_t addr, uint8_t *buf, size_t len) {
  flashWaitReady();
  SPI.beginTransaction(flashSPI);
  digitalWrite(FLASH_CS, LOW);
  SPI.transfer(0x03); // Standard Read Data
  SPI.transfer((addr >> 16) & 0xFF);
  SPI.transfer((addr >> 8)  & 0xFF);
  SPI.transfer(addr & 0xFF);
  for (size_t i = 0; i < len; i++) {
    buf[i] = SPI.transfer(0x00);
  }
  digitalWrite(FLASH_CS, HIGH);
  SPI.endTransaction();
}

// Writes a 64-byte TelemetryPacket (aligned within a 256-byte page)
// Returns false if the flash never became ready (nothing was written)
bool flashWritePacket(uint32_t addr, const uint8_t *buf, size_t len) {
  if (!flashWaitReady(20)) return false;
  flashWriteEnable();
  SPI.beginTransaction(flashSPI);
  digitalWrite(FLASH_CS, LOW);
  SPI.transfer(0x02); // Page Program (0x02)
  SPI.transfer((addr >> 16) & 0xFF);
  SPI.transfer((addr >> 8)  & 0xFF);
  SPI.transfer(addr & 0xFF);
  for (size_t i = 0; i < len; i++) {
    SPI.transfer(buf[i]);
  }
  digitalWrite(FLASH_CS, HIGH);
  SPI.endTransaction();
  return true;
}

// A slot is "valid" if its magic marker (last 4 bytes of the packet) is present.
// The marker is written last in each packet, so a torn write reads as invalid.
bool flashSlotValid(uint32_t slot) {
  uint32_t marker = 0;
  uint32_t addr = slot * sizeof(TelemetryPacket) + offsetof(TelemetryPacket, magic_marker);
  flashReadBytes(addr, (uint8_t*)&marker, sizeof(marker));
  return marker == PACKET_MAGIC;
}

// Logging is sequential, so valid packets form a prefix. Binary search finds the
// first empty slot in ~15 reads instead of scanning 32,768 slots.
uint32_t flashFindWriteAddr() {
  const uint32_t total = FLASH_CAPACITY_BYTES / sizeof(TelemetryPacket);
  if (!flashSlotValid(0)) return 0;
  uint32_t lo = 0, hi = total;      // slot lo is valid; slot hi is invalid (or past the end)
  while (hi - lo > 1) {
    uint32_t mid = lo + (hi - lo) / 2;
    if (flashSlotValid(mid)) lo = mid; else hi = mid;
  }
  return hi * sizeof(TelemetryPacket);
}

void flashEraseRange(uint32_t startAddr, uint32_t endAddr) {
  for (uint32_t a = startAddr & ~(FLASH_SECTOR_BYTES - 1); a < endAddr; a += FLASH_SECTOR_BYTES) {
    flashEraseSector4K(a);
  }
}

void startBenchFlight() {               // shared by the 'F' command and the flip trigger
  Serial.println(F("BENCH: forcing liftoff"));
  liftoffTimeMs = millis();
  vertVel_mps   = 0.0f;
  burnConfirmed = true;
  err_sum_pitch = 0.0f;
  err_sum_yaw   = 0.0f;
  currentState  = STATE_POWERED_FLIGHT;
}

void dumpFlightFile(int n) {
  char name[16];
  snprintf(name, sizeof(name), "FLIGHT%02d.CSV", n);
  if (!SD.begin(SD_CS)) { Serial.println(F("SD init failed")); return; }
  File f = SD.open(name, FILE_READ);
  if (!f) { Serial.print(F("Not found: ")); Serial.println(name); return; }
  Serial.print(F("BEGIN ")); Serial.print(name); Serial.print(' ');
  Serial.println((uint32_t)f.size());
  uint8_t buf[512];
  int got;
  while ((got = f.read(buf, sizeof(buf))) > 0) Serial.write(buf, got);
  f.close();
  Serial.println(F("\nEND"));
}

void deleteFlightFile(int n) {
  char name[16];
  snprintf(name, sizeof(name), "FLIGHT%02d.CSV", n);
  if (!SD.begin(SD_CS)) { Serial.println(F("SD init failed")); return; }
  if (!SD.exists(name)) { Serial.print(F("Not found: ")); Serial.println(name); return; }
  if (SD.remove(name)) { Serial.print(F("Deleted ")); Serial.println(name); }
  else                 { Serial.println(F("Delete failed")); }
}

void deleteAllFlightFiles() {
  if (!SD.begin(SD_CS)) { Serial.println(F("SD init failed")); return; }
  char name[16];
  int count = 0;
  for (int i = 0; i < 100; i++) {
    snprintf(name, sizeof(name), "FLIGHT%02d.CSV", i);
    if (SD.exists(name) && SD.remove(name)) count++;
  }
  Serial.print(F("Deleted ")); Serial.print(count); Serial.println(F(" file(s)"));
}

void handleSerialCommands() { //Only run during bench testing?
  static uint32_t eraseArmedAt = 0;
  static int      pendingDelete = -1;       // file number, or -2 meaning "all"
  static uint32_t deleteArmedAt = 0;        //
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'P') {                                  // pause/resume the stream
      streamEnabled = !streamEnabled;
      Serial.println(streamEnabled ? F("Stream ON") : F("Stream PAUSED"));
      continue;
    }
    if (currentState != STATE_GROUND_IDLE) continue; // all other commands only on the ground
    if (c == 'O') {                       // Offload everything to SD (no erase)
      uint32_t end = flashFindWriteAddr();
      if (end > 0) offloadFlashToSD(0, end);
      else Serial.println(F("Flash is empty."));
    } else if (c == 'L') {                 // list files on the SD card
      if (SD.begin(SD_CS)) {
        File root = SD.open("/");
        File entry;
        while ((entry = root.openNextFile())) {
          Serial.print(entry.name()); Serial.print(F("  "));
          Serial.println((uint32_t)entry.size());
          entry.close();
        }
        root.close();
      } else Serial.println(F("SD init failed"));
    } else if (c == 'D') {                 // dump FLIGHTnn.CSV, e.g. send D3 for FLIGHT03.CSV
      int n = Serial.parseInt();
      dumpFlightFile(n);
    } else if (c == 'E') {                // Step 1 of 2
      eraseArmedAt = millis();
      Serial.println(F("Erase ALL flash? Send 'Y' within 5 s to confirm."));
    } else if (c == 'Y' && eraseArmedAt && (millis() - eraseArmedAt < 5000)) {
      Serial.println(F("Erasing..."));
      flashEraseRange(0, flashFindWriteAddr());
      flashLogStartAddr = flashWriteAddr = 0;
      flashPriorEndAddr = 0;
      priorOffloaded    = false;
      eraseArmedAt = 0;
      Serial.println(F("Flash erased."));
    } else if (c == 'X') {                 // arm one file, e.g. send X38
      pendingDelete = Serial.parseInt();
      deleteArmedAt = millis();
      Serial.print(F("Delete FLIGHT")); Serial.print(pendingDelete);
      Serial.println(F(".CSV? Send 'Z' within 5 s to confirm."));
    } else if (c == 'W') {                 // arm all flight files
      pendingDelete = -2;
      deleteArmedAt = millis();
      Serial.println(F("Delete ALL FLIGHTxx.CSV files? Send 'Z' within 5 s to confirm."));
    } else if (c == 'Z' && deleteArmedAt && (millis() - deleteArmedAt < 5000)) {
      if (pendingDelete == -2) deleteAllFlightFiles();
      else                     deleteFlightFile(pendingDelete);
      deleteArmedAt = 0;
    }else if (c == 'F') {                // BENCH ONLY: simulate liftoff
      startBenchFlight();
    }
  }
}

// ============================================================================
// HELPER: RGB LED & BUZZER STATE INDICATORS (NON-BLOCKING)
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

void setTone(uint16_t freq) {
  if (freq == currentTone) return;
  if (freq == 0) noTone(BUZZER_PIN);
  else           tone(BUZZER_PIN, freq);
  currentTone = freq;
}

void updateIndicators() {
  uint32_t now = millis();

  // 1. Pre-Launch Low Battery Lockout Alarm
  if (currentState == STATE_GROUND_IDLE && lowBatteryLockout) {
    bool flashOn = ((now / 125) % 2) == 0; // Fast 4 Hz Red Flash
    setRGB(flashOn, false, false);
    if (flashOn) setTone(2500);
    else setTone(0);
    return;
  }

  // 2. Normal Flight State Indications
  switch (currentState) {
    case STATE_GROUND_IDLE:
      // Solid Green LED + Short Ready Chirp every 2 seconds
      setRGB(false, true, false);
      if ((now % 2000) < 80) setTone(2000);
      else setTone(0);
      break;

    case STATE_POWERED_FLIGHT:
      // Solid Blue LED + Continuous 3000 Hz Tone
      setRGB(false, false, true);
      setTone(3000);
      break;

    case STATE_UNPOWERED_FLIGHT:
      // Solid Cyan LED + Rapid Double-Chirp
      setRGB(false, true, true);
      if ((now % 500) < 70 || ((now % 500) > 140 && (now % 500) < 210)) {
        setTone(2500);
      } else {
        setTone(0);
      }
      break;

    case STATE_BALLISTIC_DESCENT:
      // Solid Yellow LED + Continuous High Apogee Alarm (3500 Hz)
      setRGB(true, true, false);
      setTone(3500);
      break;

    case STATE_CHUTE_DESCENT:
      // Solid Magenta LED + 1 Hz Descent Beacon
      setRGB(true, false, true);
      if ((now % 1000) < 200) setTone(2200);
      else setTone(0);
      break;

    case STATE_LANDING_SAFE: {
      // Alternating Green/Blue LED + Loud Recovery Beacon
      bool altToggle = ((now / 500) % 2) == 0;
      setRGB(false, altToggle, !altToggle);
      uint32_t phase = now % 3000;
      if (phase < 150 || (phase >= 300 && phase < 450) || (phase >= 600 && phase < 1000)) {
        setTone(2700);
      } else {
        setTone(0);
      }
      break;
    }
  }
}

// ============================================================================
// HELPER: BATTERY VOLTAGE MONITOR
// ============================================================================

float readBatteryVoltage() {
  int rawADC = analogRead(VBAT_PIN);
  float pinVoltage = (rawADC / 1023.0f) * TEENSY_LOGIC_VOLTAGE;
  return pinVoltage * VBAT_CALIB_MULTIPLIER;
}

// ============================================================================
// HELPER: PIECEWISE SERVO MAPPING (HIGH-RESOLUTION MICROSECONDS)
// ============================================================================

int angleToMicroseconds(float angle_deg) {
  angle_deg = constrain(angle_deg, 0.0f, 180.0f);
  float pulse_us = SERVO_MIN_US + (angle_deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
  return (int)round(pulse_us);
}

void writeGimbalServos(float delta_pitch_deg, float delta_yaw_deg) {
  // Apply direction signs and clamp to [-5.0, +5.0] degrees
  float dp = constrain(PITCH_GIMBAL_SIGN * delta_pitch_deg, -DELTA_MAX_DEG, DELTA_MAX_DEG);
  float dy = constrain(YAW_GIMBAL_SIGN   * delta_yaw_deg,   -DELTA_MAX_DEG, DELTA_MAX_DEG);

  // Piecewise Linear Mapping for Pitch (Center = 84, Min = 56 @ -5.02, Max = 110 @ +5.03)
  if (dp >= 0.0f) {
    servo_pitch_out = PITCH_CENTER + (dp / 5.03f) * (PITCH_MAX - PITCH_CENTER);
  } else {
    servo_pitch_out = PITCH_CENTER + (dp / 5.02f) * (PITCH_CENTER - PITCH_MIN);
  }
  servo_pitch_out = constrain(servo_pitch_out, PITCH_MIN, PITCH_MAX);

  // Piecewise Linear Mapping for Yaw (Center = 102, Min = 83 @ -5.02, Max = 127 @ +5.16)
  if (dy >= 0.0f) {
    servo_yaw_out = YAW_CENTER + (dy / 5.16f) * (YAW_MAX - YAW_CENTER);
  } else {
    servo_yaw_out = YAW_CENTER + (dy / 5.02f) * (YAW_CENTER - YAW_MIN);
  }
  servo_yaw_out = constrain(servo_yaw_out, YAW_MIN, YAW_MAX);

  servoPitch.writeMicroseconds(angleToMicroseconds(servo_pitch_out));
  servoYaw.writeMicroseconds(angleToMicroseconds(servo_yaw_out));
}

void centerServos() {
  cmd_pitch_deg = 0.0f;
  cmd_yaw_deg   = 0.0f;
  writeGimbalServos(0.0f, 0.0f);
}

void abortToIdle() {
  centerServos();
  // False start: erase only THIS flight's log so the next real flight starts clean
  flashEraseRange(flashLogStartAddr, flashWriteAddr);
  flashWriteAddr = flashLogStartAddr;
  ringCount      = 0;
  vertVel_mps    = 0.0f;
  burnConfirmed  = false;
  err_sum_pitch = 0.0f;
  err_sum_yaw    = 0.0f;
  apogeeStartMs  = 0;
  maxAltitude_m  = 0.0f;
  liftoffCount   = 0;
  currentState   = STATE_GROUND_IDLE;
}

// ============================================================================
// HELPER: BNO085 CONFIGURATION & GIMBAL-LOCK-FREE VERTICAL DECODING
// ============================================================================

void configureBNO085Reports() {
  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 10000); // 100 Hz
  bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 10000); // 100 Hz
  bno08x.enableReport(SH2_LINEAR_ACCELERATION,  10000); // 100 Hz
}

float altitudeFromPressure(float pressure_hPa, float ref_hPa) {
  return 44330.0f * (1.0f - powf(pressure_hPa / ref_hPa, 0.1903f));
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

        // Because the BNO085 is ALREADY hardware-tared upright in Flash,
        // upright = (qr=1, qi=0, qj=0, qk=0), making vz = 1.0, vx = 0.0, vy = 0.0.
        float vx = 2.0f * (qi * qk - qr * qj);
        float vy = 2.0f * (qr * qi + qj * qk);
        float vz = 1.0f - 2.0f * (qi * qi + qj * qj);

        // Compute true tilt angles relative to your hardware-tared vertical (0.0 deg upright)
        // (If Pitch and Yaw are swapped on your bench test, swap vx and vy here to match!)
        pitch_deg = atan2f(vx, vz) * RAD_TO_DEG;
        yaw_deg   = atan2f(vy, vz) * RAD_TO_DEG;

        pitch_rad = pitch_deg * DEG_TO_RAD;
        yaw_rad   = yaw_deg   * DEG_TO_RAD;
        break;
      }

      case SH2_GYROSCOPE_CALIBRATED: {
        // Gyro is in the SENSOR's body axes (tare doesn't affect it).
        // Angle math: pitch_deg = -(rotation about Y), yaw_deg = +(rotation about X), roll = Z.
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

  // Read BMP388 Barometer on Wire1 (rate-limited; performReading() blocks)
  uint32_t nowBaro = millis();
  if (bmpAvailable && (nowBaro - lastBaroMs >= BARO_PERIOD_MS)) {
    lastBaroMs = nowBaro;
    uint32_t t0 = micros();
    bool gotReading = bmp.performReading();
    uint32_t took = micros() - t0;
    if (took > baroMaxUs) baroMaxUs = took;
    if (gotReading) {
      currentAltitude_m = altitudeFromPressure(bmp.pressure / 100.0f, groundPressure_hPa);
      filteredAltitude_m = (0.25f * currentAltitude_m) + (0.75f * filteredAltitude_m);
    }
  }
}

// ============================================================================
// HELPER: SPI FLASH HIGH-SPEED LOGGING & MICROSD OFFLOAD
// ============================================================================

void prepareFlashForFlight() {
  Serial.println(F("Checking GD25Q16 for existing flight data..."));
  uint32_t end = flashFindWriteAddr();

  if (end == 0) {
    flashLogStartAddr = flashWriteAddr = 0;
    Serial.println(F("SPI Flash empty and ready."));
    return;
  }

  Serial.print(F("Found ")); Serial.print(end / sizeof(TelemetryPacket));
  Serial.println(F(" packets from a previous flight."));

  if (offloadFlashToSD(0, end)) {
    // Safe to erase: the data is verified on the SD card
    Serial.println(F("Saved to SD. Erasing flash..."));
    flashEraseRange(0, end);
    flashLogStartAddr = flashWriteAddr = 0;
    Serial.println(F("SPI Flash ready."));
  } else {
    // Keep the old data. Start the new log at the next sector boundary
    // so a later sector erase can never touch the old data.
    flashLogStartAddr = (end + FLASH_SECTOR_BYTES - 1) & ~(FLASH_SECTOR_BYTES - 1);
    flashPriorEndAddr = end;
    flashWriteAddr    = flashLogStartAddr;
    Serial.println(F("WARNING: old data NOT saved; preserving it in flash."));
    if (flashLogStartAddr + sizeof(TelemetryPacket) > FLASH_CAPACITY_BYTES) {
      Serial.println(F("WARNING: flash is full. This flight will NOT be logged!"));
    }
  }
}

void ringPush(const TelemetryPacket &p) {
  ring[ringHead] = p;
  ringHead = (ringHead + 1) % RING_SIZE;
  if (ringCount < RING_SIZE) ringCount++;    // when full, the oldest packet is overwritten
}

// Writes up to maxPackets of the oldest queued packets to flash
void drainRingToFlash(uint16_t maxPackets) {
  while (maxPackets-- > 0 && ringCount > 0 && flashOK) {
    if (flashWriteAddr + sizeof(TelemetryPacket) > FLASH_CAPACITY_BYTES) return;

    uint16_t tail = (ringHead + RING_SIZE - ringCount) % RING_SIZE;
    TelemetryPacket p = ring[tail];
    // Ring stores absolute millis(); convert to time relative to liftoff
    p.timestamp_ms = (int32_t)((uint32_t)p.timestamp_ms - liftoffTimeMs);

    if (flashWritePacket(flashWriteAddr, (const uint8_t*)&p, sizeof(TelemetryPacket))) {
      flashWriteAddr += sizeof(TelemetryPacket);
      ringCount--;
    } else {
      flashOK = false;     // same kill switch as Fix 3
      return;
    }
  }
}

void logTelemetryToFlash(bool flush = true) {
  if (!flashOK) return;

  TelemetryPacket pkt;
  pkt.timestamp_ms    = (int32_t)millis();   // absolute for now; made relative when drained
  pkt.flight_state    = (uint8_t)currentState;
  pkt.pyro_flags      = (pyro1Fired ? 0x01 : 0x00) | (pyro2Fired ? 0x02 : 0x00);
  pkt.reserved        = 0;
  pkt.pitch_deg       = pitch_deg;
  pkt.yaw_deg         = yaw_deg;
  pkt.gyro_pitch_dps  = filt_gyro_pitch_rps * RAD_TO_DEG;
  pkt.gyro_yaw_dps    = filt_gyro_yaw_rps   * RAD_TO_DEG;
  pkt.cmd_pitch_deg   = cmd_pitch_deg;
  pkt.cmd_yaw_deg     = cmd_yaw_deg;
  pkt.servo_pitch_deg = servo_pitch_out;
  pkt.servo_yaw_deg   = servo_yaw_out;
  pkt.accel_z_mps2    = accel_vertical_mps2;
  pkt.altitude_m      = filteredAltitude_m;
  pkt.max_altitude_m  = maxAltitude_m;
  pkt.vbat_volts      = vbatVolts;
  pkt.padding         = 0;
  pkt.magic_marker    = PACKET_MAGIC;

  ringPush(pkt);
  if (flush) drainRingToFlash(DRAIN_PER_PASS);
}

bool offloadFlashToSD(uint32_t startAddr, uint32_t endAddr) {
  Serial.println(F("Offloading GD25Q16 Flash to MicroSD..."));
  digitalWrite(FLASH_CS, HIGH);   // deselect flash

  if (!SD.begin(SD_CS)) {
    Serial.println(F("MicroSD init failed! Data remains on SPI Flash."));
    return false;
  }

  char filename[16];
  int i;
  for (i = 0; i < 100; i++) {
    snprintf(filename, sizeof(filename), "FLIGHT%02d.CSV", i);
    if (!SD.exists(filename)) break;
  }
  if (i == 100) {
    Serial.println(F("All FLIGHTxx.CSV names in use! Data remains on SPI Flash."));
    return false;
  }

  File csvFile = SD.open(filename, FILE_WRITE);
  if (!csvFile) {
    Serial.println(F("Could not create CSV file. Data remains on SPI Flash."));
    return false;
  }

  csvFile.println(F("Time_ms,State,PyroFlags,Pitch_deg,Yaw_deg,GyroP_dps,GyroY_dps,CmdP_deg,CmdY_deg,ServoP_deg,ServoY_deg,AccelZ_mps2,Alt_m,MaxAlt_m,VBat_V"));

  uint8_t chunk[256];             // holds 4 packets
  uint32_t rows = 0, bad = 0;

  for (uint32_t addr = startAddr; addr < endAddr; addr += 256) {
    if (currentState == STATE_LANDING_SAFE) updateIndicators();
    uint32_t n = endAddr - addr;
    if (n > 256) n = 256;
    flashReadBytes(addr, chunk, n);

    for (uint32_t off = 0; off + sizeof(TelemetryPacket) <= n; off += sizeof(TelemetryPacket)) {
      TelemetryPacket pkt;
      memcpy(&pkt, chunk + off, sizeof(TelemetryPacket));
      if (pkt.magic_marker != PACKET_MAGIC) { bad++; continue; }   // skip, don't stop

      csvFile.print(pkt.timestamp_ms);       csvFile.print(',');
      csvFile.print(pkt.flight_state);       csvFile.print(',');
      csvFile.print(pkt.pyro_flags);         csvFile.print(',');
      csvFile.print(pkt.pitch_deg, 3);       csvFile.print(',');
      csvFile.print(pkt.yaw_deg, 3);         csvFile.print(',');
      csvFile.print(pkt.gyro_pitch_dps, 2);  csvFile.print(',');
      csvFile.print(pkt.gyro_yaw_dps, 2);    csvFile.print(',');
      csvFile.print(pkt.cmd_pitch_deg, 3);   csvFile.print(',');
      csvFile.print(pkt.cmd_yaw_deg, 3);     csvFile.print(',');
      csvFile.print(pkt.servo_pitch_deg, 2); csvFile.print(',');
      csvFile.print(pkt.servo_yaw_deg, 2);   csvFile.print(',');
      csvFile.print(pkt.accel_z_mps2, 2);    csvFile.print(',');
      csvFile.print(pkt.altitude_m, 2);      csvFile.print(',');
      csvFile.print(pkt.max_altitude_m, 2);  csvFile.print(',');
      csvFile.println(pkt.vbat_volts, 2);
      rows++;
    }
    if ((addr & 0x3FFF) == 0) csvFile.flush();   // flush every 16 KB
  }

  csvFile.flush();
  csvFile.close();

  // Verify: reopen, count lines, and compare against rows written (+1 for the header)
  File check = SD.open(filename, FILE_READ);
  uint32_t lines = 0;
  if (check) {
    uint8_t vbuf[256];
    int got;
    while ((got = check.read(vbuf, sizeof(vbuf))) > 0) {
      for (int k = 0; k < got; k++) if (vbuf[k] == '\n') lines++;
    }
    check.close();
  }
  bool ok = (rows > 0) && (lines == rows + 1);

  Serial.print(F("Rows written: ")); Serial.print(rows);
  Serial.print(F("  skipped: "));    Serial.println(bad);
  if (ok) { Serial.print(F("Offload verified: ")); Serial.println(filename); }
  else    {
    Serial.println(F("Offload verification FAILED. Data remains on SPI Flash."));
    SD.remove(filename);   // don't leave a partial file behind
  }
  return ok;
}

// ============================================================================
// 7. SETUP (INITIALIZATION & PRE-LAUNCH CHECKS)
// ============================================================================

void printDiag() {
  if (!streamEnabled) return;
  static uint32_t lastMs = 0;
  static uint8_t  rowCount = 0;
  uint32_t t = millis();
  if (t - lastMs < 200) return;
  lastMs = t;

  char line[128];

  // Column header on the first row and every 20 rows after that
  if (rowCount == 0) {
    snprintf(line, sizeof(line), "%2s %7s %7s %8s %8s %7s %7s %8s %7s %6s %7s %7s",
             "St", "Pitch", "Yaw", "GyroP", "GyroY", "Acc", "Vel", "Alt", "MaxAlt", "Vbat", "CmdP", "CmdY");
    Serial.println(line);
  }
  rowCount = (rowCount + 1) % 20;

  snprintf(line, sizeof(line), "%2d %7.1f %7.1f %8.1f %8.1f %7.2f %7.2f %8.2f %7.2f %6.2f %7.2f %7.2f",
           (int)currentState,
           pitch_deg, yaw_deg,
           filt_gyro_pitch_rps * RAD_TO_DEG, filt_gyro_yaw_rps * RAD_TO_DEG,
           accel_vertical_mps2, vertVel_mps,
           filteredAltitude_m, maxAltitude_m,
           vbatVolts,
           cmd_pitch_deg, cmd_yaw_deg);
  Serial.println(line);
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000); // Give USB & sensors time to power up cleanly

  // 1. Immediately Safe Pyro Channels FIRST
  pinMode(PYRO_1, OUTPUT);
  pinMode(PYRO_2, OUTPUT);
  digitalWrite(PYRO_1, LOW);
  digitalWrite(PYRO_2, LOW);

  // 2. Configure LED, Buzzer, and Battery ADC
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(VBAT_PIN, INPUT);
  analogReadResolution(10);

  // Startup Indicator (Yellow)
  setRGB(true, true, false);
  tone(BUZZER_PIN, 1800, 150);

  // 3. Attach & Center TVC Servos
  servoPitch.attach(PITCH_SERVO);
  servoYaw.attach(YAW_SERVO);
  centerServos();

  // 4. Initialize I2C Bus on Wire1 (Pins 16 & 17) exactly like your working calibration code
  Wire1.begin();
  Wire1.setClock(400000);
  delay(100); // Let BNO085 and BMP388 finish internal power-on reset

  // 5. Initialize SPI Bus & GD25Q16 Flash
  pinMode(SD_CS, OUTPUT);
  pinMode(FLASH_CS, OUTPUT);
  digitalWrite(SD_CS, HIGH);    // Deselect MicroSD
  digitalWrite(FLASH_CS, HIGH); // Deselect Flash
  SPI.begin();

  uint32_t jedecID = flashReadJEDECID();
  Serial.print(F("GD25Q16 JEDEC ID: 0x"));
  Serial.println(jedecID, HEX);
  if (jedecID != GD25Q16_JEDEC_ID) {
    Serial.println(F("ERROR: GD25Q16 Flash not detected or wrong chip!"));
    while (1) {
      setRGB(true, false, false); tone(BUZZER_PIN, 1000); delay(150);
      setRGB(false, false, true); noTone(BUZZER_PIN);     delay(150);
    }
  }
  prepareFlashForFlight();

  // 5b. Pad-side MicroSD check (warning only; flight still proceeds)
  if (SD.begin(SD_CS)) {
    Serial.println(F("MicroSD detected."));
  } else {
    Serial.println(F("WARNING: MicroSD NOT detected! Data will stay on SPI flash."));
    for (int i = 0; i < 3; i++) {
      setRGB(true, false, false); tone(BUZZER_PIN, 900, 300); delay(400);
      setRGB(false, false, false);                           delay(200);
    }
  }

  // 6. Initialize BNO085 IMU on Wire1 (Tries 0x4A, then 0x4B just in case)
  pinMode(BNO08X_INT, INPUT_PULLUP);
  Serial.println(F("Initializing BNO085 on Wire1..."));
  bool bnoFound = false;
  for (int attempt = 1; attempt <= 5 && !bnoFound; attempt++) {
    bnoFound = bno08x.begin_I2C(0x4A, &Wire1) || bno08x.begin_I2C(0x4B, &Wire1); // Change 0x4A & 0x4B to 0x4C to test IMU fault detection
    if (!bnoFound) delay(200);
  }
  if (!bnoFound) {
    Serial.println(F("ERROR: BNO085 not found on Wire1 (Pins 16/17)! Check power & SDA1/SCL1."));
    while (1) {
      setRGB(true, false, false); tone(BUZZER_PIN, 1200); delay(150);
      setRGB(false, false, false); noTone(BUZZER_PIN);    delay(150);
    }
  }
  Serial.println(F("BNO085 Initialized!"));
  configureBNO085Reports();

  // 7. Initialize BMP388 Barometer ONLY on Wire1 (Never call Wire, which uses Pins 18/19!)
  Serial.println(F("Initializing BMP388 on Wire1..."));
  bool bmpFound = false;                                       // retry loop
  for (int attempt = 1; attempt <= 5 && !bmpFound; attempt++) {
    bmpFound = bmp.begin_I2C(0x76, &Wire1) || bmp.begin_I2C(0x77, &Wire1); // Change 0x76 & 0x77 to 0x75 to test Baro fault detection
    if (!bmpFound) delay(200);
  }

  if (bmpFound) {
    bmpAvailable = true;
    Serial.println(F("BMP388 Initialized!"));
    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmp.setOutputDataRate(BMP3_ODR_100_HZ);
    for (int i = 0; i < 20; i++) {
      bmp.performReading();
      delay(10);
    }
    groundPressure_hPa = bmp.pressure / 100.0f;
  } else if (REQUIRE_BARO) {                                    // refuse to arm without a baro
    Serial.println(F("ERROR: BMP388 not found on Wire1!"));
    while (1) {
      setRGB(true, false, false); tone(BUZZER_PIN, 1100); delay(150);
      setRGB(false, false, false); noTone(BUZZER_PIN);    delay(150);
    }
  } else {
    Serial.println(F("WARNING: BMP388 not found on Wire1!"));
  }

  Wire1.setClock(400000);   // re-apply after both begin() calls; they may reset it to 100 kHz

  Serial.println(F("Entering STATE_GROUND_IDLE (Solid Green LED)..."));
  lastLoopMicros = micros();
  prevPassMicros = lastLoopMicros;

}

// ============================================================================
// 8. MAIN 100 Hz FLIGHT CONTROL & STATE MACHINE LOOP
// ============================================================================

void loop() {
  // Always service non-blocking LED & Buzzer patterns
  updateIndicators();

  // Poll BNO085 & Barometer as events arrive
  pollSensors();

  // Execute deterministic 100 Hz (10,000 us) Control & State Loop
  uint32_t nowMicros = micros();
  if (nowMicros - lastLoopMicros < 10000) return;
  float dt = (nowMicros - prevPassMicros) * 1e-6f;
  prevPassMicros = nowMicros;
  lastLoopMicros += 10000;
  if (nowMicros - lastLoopMicros >= 10000) lastLoopMicros = nowMicros;   // more than a period behind, resync
  float dtCtl = fminf(dt, 0.025f);

  // timing diagnostic (prints only on the ground)
  if (DEBUG_LOOP_TIMING && streamEnabled && currentState == STATE_GROUND_IDLE) {
    static float    dtMax = 0.0f, dtSum = 0.0f;
    static uint32_t dtCount = 0, lastReportMs = 0;
    dtSum += dt; dtCount++;
    if (dt > dtMax) dtMax = dt;
    if (millis() - lastReportMs >= 2000) {
      Serial.print(F("loop avg ms: ")); Serial.print(1000.0f * dtSum / dtCount, 2);
      Serial.print(F("  max ms: "));    Serial.print(1000.0f * dtMax, 2);
      Serial.print(F("  baro us: "));   Serial.println(baroMaxUs);
      dtMax = 0.0f; dtSum = 0.0f; dtCount = 0; baroMaxUs = 0;
      lastReportMs = millis();
    }
  }

  // Read Battery Voltage & Apply EMA Filter to Gyro Rates
  vbatVolts = readBatteryVoltage();
  vbatFiltered = (VBAT_FILTER_ALPHA * vbatVolts) + ((1.0f - VBAT_FILTER_ALPHA) * vbatFiltered);
  filt_gyro_pitch_rps = (ALPHA_GYRO * raw_gyro_pitch_rps) + ((1.0f - ALPHA_GYRO) * filt_gyro_pitch_rps);
  filt_gyro_yaw_rps   = (ALPHA_GYRO * raw_gyro_yaw_rps)   + ((1.0f - ALPHA_GYRO) * filt_gyro_yaw_rps);

  uint32_t nowMs = millis();
  if (ENABLE_SERIAL_COMMANDS) handleSerialCommands();   // moved here from STATE_GROUND_IDLE
  if (DEBUG_SENSOR_PRINT) printDiag();    // Bench Test

  // ==========================================================================
  // STATE MACHINE EXECUTION
  // ==========================================================================

  switch (currentState) {

    // ------------------------------------------------------------------------
    // STATE 0: GROUND IDLE (Pre-Launch Pad Standby)
    // ------------------------------------------------------------------------

    case STATE_GROUND_IDLE: {
        centerServos();

      // Battery check: ALARM ONLY. Never blocks liftoff detection.
      if (!TEST_BYPASS_BATTERY) {
        if (vbatFiltered < VBAT_MIN_THRESHOLD) {
          if (lowVoltStartMs == 0) lowVoltStartMs = nowMs;
          if (nowMs - lowVoltStartMs >= VBAT_LOW_CONFIRM_MS) lowBatteryLockout = true;
        } else {
          lowVoltStartMs = 0;
          if (vbatFiltered > VBAT_CLEAR_THRESHOLD) lowBatteryLockout = false;
        }
      }

      // Slowly track ground pressure if rocket is stationary on pad
      if (fabsf(accel_vertical_mps2) < 1.5f) {
        if (bmpAvailable) {
          groundPressure_hPa = (0.995f * groundPressure_hPa) + (0.005f * (bmp.pressure / 100.0f));
        }
        filteredAltitude_m = 0.0f;
        maxAltitude_m      = 0.0f;
      }

      logTelemetryToFlash(false);   // fill the ring only, never touch flash on the pad

      // Liftoff Detection: sustained vertical acceleration
      if (accel_vertical_mps2 >= LIFTOFF_ACCEL_MPS2) {
        if (liftoffCount < 255) liftoffCount++;
      } else {
        liftoffCount = 0;
      }

      if (liftoffCount >= LIFTOFF_CONFIRM_SAMPLES) {
        liftoffTimeMs = nowMs;
        vertVel_mps   = 0.0f;
        burnConfirmed = false;
        err_sum_pitch = 0.0f;
        err_sum_yaw   = 0.0f;
        liftoffCount  = 0;
        currentState  = STATE_POWERED_FLIGHT;
      }
      break;
    }

    // ------------------------------------------------------------------------
    // STATE 1: POWERED FLIGHT (Active Gain-Scheduled PID TVC Control)
    // ------------------------------------------------------------------------

    case STATE_POWERED_FLIGHT: {
      float flightTimeSec = (nowMs - liftoffTimeMs) * 0.001f;
      float burn_frac = constrain(flightTimeSec / T_BURN_SEC, 0.0f, 1.0f);

      // prove this is a real flight. A bump integrates to ~0; a real burn reaches several m/s.
      vertVel_mps += accel_vertical_mps2 * dt;
      if (vertVel_mps >= BURN_CONFIRM_VEL_MPS) burnConfirmed = true;
      if (flightTimeSec >= BURN_CONFIRM_TIME_S && !flightConfirmed()) {
        abortToIdle();     // false start: back to idle in ~1.5 s, pyros never touched
        break;
      }

      // 1. Interpolate Gain Schedule (Matching MATLAB Simulation)
      float Kp_p = KP_PITCH_START + burn_frac * (KP_PITCH_END - KP_PITCH_START);
      float Ki_p = KI_PITCH_START + burn_frac * (KI_PITCH_END - KI_PITCH_START);
      float Kd_p = KD_PITCH_START + burn_frac * (KD_PITCH_END - KD_PITCH_START);

      float Kp_y = KP_YAW_START   + burn_frac * (KP_YAW_END   - KP_YAW_START);
      float Ki_y = KI_YAW_START   + burn_frac * (KI_YAW_END   - KI_YAW_START);
      float Kd_y = KD_YAW_START   + burn_frac * (KD_YAW_END   - KD_YAW_START);

      // 2. Pitch PID Calculation (in Radians, matching MATLAB)
      float err_p = 0.0f - pitch_rad;
      err_sum_pitch += (err_p * dtCtl);
      if (Ki_p > 0.0f) {
        float max_sum = (INTEGRAL_LIMIT_DEG * DEG_TO_RAD) / Ki_p;
        err_sum_pitch = constrain(err_sum_pitch, -max_sum, max_sum);
      }
      float raw_cmd_p_rad = (Kp_p * err_p) + (Ki_p * err_sum_pitch) - (Kd_p * filt_gyro_pitch_rps);
      cmd_pitch_deg = constrain(raw_cmd_p_rad * RAD_TO_DEG, -DELTA_MAX_DEG, DELTA_MAX_DEG);

      // 3. Yaw PID Calculation (in Radians, matching MATLAB)
      float err_y = 0.0f - yaw_rad;
      err_sum_yaw += (err_y * dtCtl);
      if (Ki_y > 0.0f) {
        float max_sum = (INTEGRAL_LIMIT_DEG * DEG_TO_RAD) / Ki_y;
        err_sum_yaw = constrain(err_sum_yaw, -max_sum, max_sum);
      }
      float raw_cmd_y_rad = (Kp_y * err_y) + (Ki_y * err_sum_yaw) - (Kd_y * filt_gyro_yaw_rps);
      cmd_yaw_deg = constrain(raw_cmd_y_rad * RAD_TO_DEG, -DELTA_MAX_DEG, DELTA_MAX_DEG);

      // 4. Actuate TVC Gimbal Servos
      if (lowBatteryLockout) {
        centerServos();     //weak battery, fly passively; recovery still works
      } else {
        writeGimbalServos(cmd_pitch_deg, cmd_yaw_deg);
      }

      // Track Peak Altitude
      if (filteredAltitude_m > maxAltitude_m) maxAltitude_m = filteredAltitude_m;

      // Log High-Speed Telemetry
      logTelemetryToFlash();

      // Transition to Unpowered Coast when burn timer expires OR drag deceleration hits after 1.5s
      if (flightTimeSec >= T_BURN_SEC || (flightTimeSec > 1.5f && accel_vertical_mps2 < BURNOUT_ACCEL_MPS2)) {
        centerServos();
        apogeeStartMs = 0;
        currentState  = STATE_UNPOWERED_FLIGHT;
      }
      break;
    }

    // ------------------------------------------------------------------------
    // STATE 2: UNPOWERED FLIGHT (Coast to Apogee, Servos Centered)
    // ------------------------------------------------------------------------

    case STATE_UNPOWERED_FLIGHT: {
      centerServos();
      logTelemetryToFlash();

      // Track Peak Altitude & Detect Apogee (Continuous drop for 250 ms)
      bool droppingFromPeak = flightConfirmed()
                           && (nowMs - liftoffTimeMs) > APOGEE_MIN_TIME_MS
                           && (maxAltitude_m - filteredAltitude_m) > APOGEE_DROP_M;

      if (filteredAltitude_m > maxAltitude_m) {
        maxAltitude_m = filteredAltitude_m;
        apogeeStartMs = 0;
      } else if (droppingFromPeak) {
        if (apogeeStartMs == 0) apogeeStartMs = nowMs;
        if (nowMs - apogeeStartMs >= APOGEE_CONFIRM_MS) {
          ballisticEntryMs = nowMs;
          currentState     = STATE_BALLISTIC_DESCENT;
        }
      } else {
        apogeeStartMs = 0;   // dip ended, restart the 250 ms clock
      }

      // Backup timeout: only fires charges if the rocket really climbed
      if ((nowMs - liftoffTimeMs) > APOGEE_BACKUP_MS) {
        if (flightConfirmed()) {
          ballisticEntryMs = nowMs;
          currentState     = STATE_BALLISTIC_DESCENT;
        }
      }
      break;
    }

    // ------------------------------------------------------------------------
    // STATE 3: BALLISTIC DESCENT (Fire Primary PYRO_1 & Backup PYRO_2)
    // ------------------------------------------------------------------------

    case STATE_BALLISTIC_DESCENT: {
      centerServos();

      uint32_t elapsedBallistic = nowMs - ballisticEntryMs;

      // 1. Fire Primary Apogee Charge (PYRO_1 on Pin 18) immediately for 350 ms
      if (elapsedBallistic < PYRO_DURATION_MS) {
        digitalWrite(PYRO_1, HIGH);
        pyro1Fired = true;
      } else {
        digitalWrite(PYRO_1, LOW);
      }

      // 2. Fire Backup Apogee Charge (PYRO_2 on Pin 14) at +500 ms for 350 ms
      if (elapsedBallistic >= PYRO2_DELAY_MS && elapsedBallistic < (PYRO2_DELAY_MS + PYRO_DURATION_MS)) {
        digitalWrite(PYRO_2, HIGH);
        pyro2Fired = true;
      } else {
        digitalWrite(PYRO_2, LOW);
      }

      logTelemetryToFlash();

      // Once both pyro pulses have completed, transition to Chute Descent
      if (elapsedBallistic >= (PYRO2_DELAY_MS + PYRO_DURATION_MS)) {
        digitalWrite(PYRO_1, LOW);
        digitalWrite(PYRO_2, LOW);
        landingRefAlt_m = filteredAltitude_m;
        landingStableMs = nowMs;
        chuteEntryMs    = nowMs;
        currentState    = STATE_CHUTE_DESCENT;
      }
      break;
    }

    // ------------------------------------------------------------------------
    // STATE 4: CHUTE DESCENT (Track Descent Until Touchdown)
    // ------------------------------------------------------------------------

    case STATE_CHUTE_DESCENT: {
      centerServos();
      logTelemetryToFlash();

      uint32_t sinceChute = nowMs - chuteEntryMs;

      // Check if altitude has remained within +/- 0.5m for 5 seconds
      if (fabsf(filteredAltitude_m - landingRefAlt_m) > 0.5f) {
        landingRefAlt_m = filteredAltitude_m;
        landingStableMs = nowMs;
      } else if (bmpAvailable && sinceChute >= LANDING_MIN_TIME_MS
                 && nowMs - landingStableMs >= LANDING_STABLE_MS) {
        currentState = STATE_LANDING_SAFE;
      }

      // Without a barometer, altitude never changes, so only a long timeout can declare landing
      if (!bmpAvailable && sinceChute >= LANDING_NOBARO_MS) {
        currentState = STATE_LANDING_SAFE;
      }
      break;
    }

    // ------------------------------------------------------------------------
    // STATE 5: LANDING / SAFE (Offload Flash to MicroSD & Sound Recovery Siren)
    // ------------------------------------------------------------------------

    case STATE_LANDING_SAFE: {
      digitalWrite(PYRO_1, LOW);
      digitalWrite(PYRO_2, LOW);
      centerServos();

      // Offload this flight's flash log to MicroSD, retrying on failure
      if (offloadAttempts == 0) drainRingToFlash(RING_SIZE);   // no-op if the ring is empty
      if (!flashOffloadComplete) {
        if (flashWriteAddr <= flashLogStartAddr) {
          flashOffloadComplete = true;   // nothing was logged, nothing to offload
        } else if (offloadAttempts < SD_MAX_ATTEMPTS &&
                   (offloadAttempts == 0 || nowMs - lastOffloadAttemptMs >= SD_RETRY_INTERVAL_MS)) {
          offloadAttempts++;
          bool ok = true;
          if (flashLogStartAddr > 0 && !priorOffloaded) {            //old flight left in flash at boot
            priorOffloaded = offloadFlashToSD(0, flashPriorEndAddr);
            ok = priorOffloaded;
          }
          if (ok && offloadFlashToSD(flashLogStartAddr, flashWriteAddr)) {
            flashOffloadComplete = true;
          }
          lastOffloadAttemptMs = millis();   // measure the 5 s from when the attempt ended
        }
      }
      break;
    }
  }
}