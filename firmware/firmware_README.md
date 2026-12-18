# Firmware

Flight software and test programs for the TVC model rocket, written in C++ (Arduino framework) for a Teensy 4.0.

| Folder | Purpose |
|---|---|
| [`flight-computer/`](flight-computer/) | Main flight software: PID attitude controller and flight state machine. **V4 is the version flown;** V1–V3 show the development history. |
| [`calibration-and-characterization/`](calibration-and-characterization/) | IMU tare, gimbal travel limits, and pitch/yaw slew-rate tests |
| [`component-tests/`](component-tests/) | Standalone tests verifying each sensor and peripheral before integration |
| [`system-tests/`](system-tests/) | Integrated tests: powered-flight simulation and parachute ejection |

## Development Process

1. **Component tests:** verified each sensor and peripheral on its own
2. **Calibration and characterization:** zeroed the IMU, set gimbal travel limits, and measured actuator slew rates
3. **System tests:** tested the control loop and recovery system as complete subsystems
4. **Integration:** combined everything into the flight computer software, iterating through four versions

## Flight Computer

The flight software runs a PID attitude controller on IMU data and a state machine that sequences the flight:

**Ground Idle → Powered Flight → Unpowered Flight → Ballistic Descent → Chute Descent → Landing Safe**

| Folder | Version |
|---|---|
| `FINAL_FC_Sketch` | V1 |
| `FINAL_FC_SketchV2` | V2 |
| `FINAL_FC_SketchV3` | V3 |
| `FINAL_FC_SketchV4` | V4 (flown) |

## Calibration and Characterization

| Program | Purpose |
|---|---|
| `Tare_BNO085` | Zeroes the IMU's orientation reference before flight |
| `Gimbal_Constraints` | Sets the gimbal's ±5° travel limits and the corresponding servo command angles |
| `TVC_Pitch_Slew_Test` | Sweeps the pitch axis to measure slew rate |
| `TVC_Yaw_Slew_Test` | Sweeps the yaw axis to measure slew rate |

Measured results:

| Axis | Slew rate |
|---|---|
| Pitch | 73.09 °/s |
| Yaw | 66.03 °/s |

Command-to-motion latency: **41.7 ms**. Slew rate and latency were measured by filming the gimbal at 240 FPS and counting frames across a known deflection.

## Component Tests

Each program tests one sensor or peripheral on its own before it is integrated into the flight computer.

| Program | Tests |
|---|---|
| `TC_BNO085_BMP388` | IMU orientation and barometric altitude readings |
| `TC_I2C_Bus_Device_Addresses` | I2C bus scan to confirm sensor addresses |
| `TC_SPI_Flash` | Onboard flash memory read/write |
| `TC_MicroSD_Read_Write` | SD card data logging |
| `TC_ServoSweep` | Gimbal servo range of motion |
| `TC_SAFE_ServoSweep` | Servo sweep with motion limits |
| `TC_Pyro1` | Pyro channel firing for parachute ejection |
| `TC_Buzzer` | Audio status alerts |
| `TC_Tri_Color_LED` | Status LED states |
| `TC_Voltage_Detector` | Battery voltage monitoring |

## System Tests

| Program | Purpose |
|---|---|
| `TVC_Powered_Flight_Sim` | Runs the control loop as if in powered flight to check gimbal response on the ground |
| `TC_Parachute_Ejection` | Fires the ejection charge to test parachute deployment |

## Opening the Code

Each program is an Arduino sketch: a folder containing an `.ino` file with the same name. To open one, install the [Arduino IDE](https://www.arduino.cc/en/software) with [Teensyduino](https://www.pjrc.com/teensy/td_download.html), then open the `.ino` file.
