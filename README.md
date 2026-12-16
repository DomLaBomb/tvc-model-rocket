# Thrust Vector Controlled (TVC) Model Rocket

A self-stabilizing model rocket that steers by gimbaling its motor. I designed it independently over 200+ hours (July–October 2026): a two-axis 3D-printed gimbal, a custom flight computer PCB, and PID flight software written from scratch.

![Launch day](media/flight/Launch_Day_06.jpeg)

## Results

| Metric | Result |
|---|---|
| Attitude hold during ascent | Tilt held within ±4° |
| Apogee | 47 m |
| Recovery | Parachute deployed on schedule; recovered less than 1 yard from the launch pad |
| Gimbal range | ±5° in pitch and yaw |

<!-- TODO: after uploading, drag Launch_and_Recovery.mp4 into the GitHub README editor to embed it here -->
**Flight video:** [Launch and recovery](media/flight/Launch_and_Recovery.mp4)

## System Overview

| Subsystem | Description |
|---|---|
| Gimbal | Two-axis motor mount (two nested collars, each driven by its own servo), 3D-printed, three design iterations |
| Flight computer | Custom 2-layer PCB designed in KiCad around a Teensy 4.0, with a BNO085 IMU, BMP388 barometer, SPI flash, microSD logging, pyro channel, buzzer, status LED, and battery voltage monitoring |
| Flight software | PID attitude controller and flight state machine, written from scratch |
| Recovery | Pyrotechnic piston ejection system deploying a parachute from the nosecone section |
| Airframe | Tubes, couplers, bulkheads, and nosecone modeled in SolidWorks |

**Motor:** F15-4 (29 mm diameter, 114 mm long)

## Gimbal Design and Iterations

The gimbal went through three versions. Each one fixed problems found by printing and test-fitting the one before it.

| Version | Key changes |
|---|---|
| **v1** | Two nested collars around a 34.3 mm motor housing, sized to fit a 29 mm F15-4 motor inside the 76.2 mm airframe, with 1.2 mm radial gaps between parts. Clearance analysis showed the servos sat 18.5 mm off center when they needed 19.9 mm to clear the gimbal's motion. |
| **v2** | Removed the outside straps on the servo brackets (v1 left too little clearance to slide the servos in) and added 3 mm inside straps. Tightened all screw holes from 3.0 mm to 2.9 mm. Widened wire grooves, lengthened wire clips, and widened the collar bracket by 8 mm. Moved servo brackets 0.5 mm toward the airframe. Added a tapered, chamfered control arm so the pushrod seats easily. Extended the motor sleeve 2.4 mm to cover the motor casing. |
| **v3 (flown)** | Changed both collars from concentric rings to a squarer profile, so print inaccuracies no longer cause binding. Reworked the ring-to-control-arm bracket with 100% infill for stiffness. Added clearance for the servos, pinhole corners, and wire cutouts. Switched to an engineering-grade slicer profile. |

In the final design, the nearest mechanical collision occurs at 5.67° and the farthest at 7.92°, depending on axis and direction. The controller limits deflection to ±5°, keeping a margin below the first collision.

Full change notes for each version are in [`cad/TVC_Mount/CHANGELOG.md`](cad/TVC_Mount/CHANGELOG.md).

![Design mistake](media/gimbal/Design_mistake.jpeg)

*v1 design mistake: the servo bracket didn't leave enough clearance for the servo to slide in, so the bracket had to be broken to install it. v2 removed the bracket's outside strap so it flexes enough for the servo to slide in.*

**Gimbal in motion:** [Servo sweep video](media/gimbal/TVC_ServoSweep.mp4) · [Final CAD assembly](media/gimbal/Working_TVC_Assembly.mp4)

## Characterization

I measured the rocket's mass properties and the gimbal actuators' performance so the controller could be designed around the real hardware.

### Mass properties

"Wet" is with the motor loaded with propellant; "dry" is after burnout.

| Property | Wet | Dry (estimate) |
|---|---|---|
| Total mass | 0.9697 kg | 0.9107 kg |
| Center of gravity (from aft end) | 0.38570 m | 0.40941 m |
| Moment arm (gimbal pivot to CG) | 0.32930 m | 0.35301 m |
| Pitch moment of inertia | 0.05959 kg·m² | 0.05185 kg·m² |
| Yaw moment of inertia | 0.05962 kg·m² | 0.05188 kg·m² |

### Actuators

| Axis | Slew rate | Time to reach full 5° deflection |
|---|---|---|
| Pitch | 73.09 °/s | ≈ 68 ms |
| Yaw | 66.03 °/s | ≈ 76 ms |

Command-to-motion latency: **41.7 ms**.

Slew rate and latency were measured by filming the gimbal at 240 FPS and counting frames across a known deflection, which gives about 4.2 ms of resolution per frame. The 41.7 ms latency corresponds to 10 frames.

### Control model

These measurements define the rocket's rotational response to gimbal deflection $\theta$:

$$\tau = T\,L\,\sin\theta, \qquad \ddot{\phi} = \frac{\tau}{I}$$

where $T$ is motor thrust, $L$ is the moment arm, $I$ is the moment of inertia, and $\phi$ is the rocket's tilt. At full deflection ($\theta = 5^\circ$), each newton of thrust produces about

$$\frac{L \sin\theta}{I} \approx 0.48\ \tfrac{\text{rad/s}^2}{\text{N}}\ \text{(wet)}, \qquad 0.59\ \tfrac{\text{rad/s}^2}{\text{N}}\ \text{(at burnout)}$$

of angular acceleration. With the F15-4's 15 N average thrust, that's about $7.2\ \text{rad/s}^2$ (≈ 414 °/s²) at liftoff. Control authority increases through the burn, because as propellant is consumed the CG moves forward (longer moment arm) and the moment of inertia drops.

## Electronics

The flight computer went from breadboard prototype to a custom PCB designed, ordered, and soldered by hand.

| Breadboard prototype | Bare PCB | Assembled PCB |
|---|---|---|
| ![Prototype](media/electronics/FC_Prototype.jpeg) | ![Bare PCB](media/electronics/PCB_Bare.jpeg) | ![Assembled PCB](media/electronics/PCB_Soldered.jpeg) |

- Schematic: [`electronics/RocketProjectPCBv2/RocketProjectPCBV2_Schematic.pdf`](electronics/RocketProjectPCBv2/RocketProjectPCBV2_Schematic.pdf)
- PCB layout: [`electronics/RocketProjectPCBv2/RocketProjectPCBV2_Layout.pdf`](electronics/RocketProjectPCBv2/RocketProjectPCBV2_Layout.pdf)
- Fabrication-ready Gerbers: [`electronics/RocketProjectPCBv2/Gerbers/`](electronics/RocketProjectPCBv2/Gerbers/)

## Flight Software

The flight software is written in C++ (Arduino framework) for the Teensy 4.0. It runs a PID attitude controller on IMU data and a state machine that sequences the flight:

**Ground Idle → Powered Flight → Unpowered Flight → Ballistic Descent → Chute Descent → Landing Safe**

I built it in stages:

1. **Component tests:** verified each sensor and peripheral on its own
2. **Calibration and characterization:** IMU tare, gimbal travel limits, and slew-rate tests
3. **System tests:** powered-flight simulation and parachute ejection
4. **Integration:** combined everything into the flight computer software across four versions (V4 flown)

See [`firmware/README.md`](firmware/README.md) for details on each program.

## Recovery System

A pyrotechnic charge pushes a piston up the airframe, separating the nosecone and deploying the parachute. I tested the ejection system on the ground before flight.

**Ejection tests:** [Ejection charge test](media/testing/Ejection_Charge_Test.mp4) · [Parachute ejection (slow motion)](media/testing/TC_Parachute_Ejection_Slow.mp4)

## Repository Structure

| Folder | Contents |
|---|---|
| [`cad/`](cad/) | SolidWorks parts and assemblies: gimbal (v1–v3), flight computer mount, airframe, recovery system |
| [`electronics/`](electronics/) | KiCad schematic and PCB, PDF exports, Gerbers |
| [`firmware/`](firmware/) | Flight software, calibration and characterization, component tests, system tests |
| [`media/`](media/) | Photos and videos of design, characterization, testing, and flight |

Hardware models for the toggle switch, U-bolt, quick links, and eyebolt are from McMaster-Carr; part numbers are in the file names.

## Acknowledgments

Thanks to the professors and upperclassmen at Columbus State University who gave design feedback, and to the Robotics Engineering program for providing 3D printers and filament.

## Contact

Dominic Ballacchino · Aerospace Engineering, Georgia Institute of Technology · [LinkedIn](https://www.linkedin.com/in/dominic-ballacchino)
