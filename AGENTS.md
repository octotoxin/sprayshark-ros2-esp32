# SprayShark Agent Guide

## Project overview

SprayShark is an autonomous, pesticide-spraying lawn robot.

- The Raspberry Pi 5 runs ROS 2, Nav2, route planning, localization, and weed detection.
- The ESP32-S3 is the real-time, low-level control node. It executes actuator and motor commands received from the Raspberry Pi and reports sensor and controller feedback.
- The camera runs in Raspberry Pi OS outside the ROS 2 Docker environment so that it can use the Raspberry Pi AI HAT+.

> **Implementation status:** This file describes both the current firmware and the intended future architecture for the complete robot. Many systems listed below are plans and are not currently implemented in code. They will be implemented as development progresses; do not assume that a planned component, ROS 2 interface, sensor, or safety feature already exists. Confirm implementation in the relevant source files before changing or validating behavior.

When changing code, preserve the split between high-level navigation and low-level hardware control.

## Repository layout

- `platformio.ini`: ESP32-S3 PlatformIO environment and dependencies.
- `src/main.cpp`: Arduino setup and loop entry points.
- `src/actuator.*`: steering actuator GPIO control.
- `src/motors.*`: Roboclaw motor/encoder interface.
- `src/ros_interface.*`: micro-ROS agent connection and ROS 2 topics.
- `test/`: firmware test placeholder.
- `extra_packages/`: extra packages used by micro-ROS.

Generated build output is stored under `.pio/` and should not be edited or committed.

## Raspberry Pi to ESP32-S3 responsibilities

### Raspberry Pi

- Runs ROS 2 and Nav2.
- Uses RTK GNSS corrections received through LoRa for precise localization and waypoint navigation.
- Fuses RTK GNSS and BNO085 IMU data.
- Produces desired drive commands, including Ackermann speed and steering angle.
- Processes camera weed-detection bounding boxes.
- Decides when spray valves should open to spray weeds.

### ESP32-S3

- Receives ROS 2 commands from the Raspberry Pi through micro-ROS.
- Drives the brushed motors and reads their quadrature encoders through the Roboclaw 2x30A.
- Extends or retracts the steering actuator through the IBT-2 interface.
- Reports IMU, encoder, and ultrasonic-sensor data to the Raspberry Pi.
- Controls the spray pump and solenoid valves only when a valid spray command is received.
- Uses UART pins 43 and 44 for the micro-ROS agent connection.

Do not move time-critical motor control or safety interlocks into a high-latency ROS 2 host process.

## Hardware configuration

| Component | Project use |
| --- | --- |
| Raspberry Pi 5 | ROS 2, Nav2, path planning, and camera/AI integration |
| ESP32-S3 | Low-level actuator, motor, sensor, and spray control |
| RTK GNSS module | Precision localization and waypoint navigation |
| BNO085 IMU | Orientation and motion estimation |
| Roboclaw 2x30A | Brushed DC motor control and encoder feedback |
| IBT-2 | Bidirectional PWM control for the steering actuator |
| LoRa module | RTK correction-data link |
| Pi Camera Module 3 Wide NoIR | Weed detection with the Raspberry Pi AI HAT+ |
| Ultrasonic sensor | Forward obstacle detection |

Wheel dimensions are 96 mm radius and 72 mm width. The quadrature encoders provide 4,312 counts per output-shaft revolution (14 PPR × 77:1 gearbox × 4x decoding). Use these values when converting between encoder counts and wheel motion.

The steering actuator is open-loop: it uses fixed-direction PWM and does not provide encoder feedback. Stop or reverse the actuator only after applying the appropriate output on the relevant IBT-2 enable and PWM pins.

## Communication conventions

- Use micro-ROS for communication between the Raspberry Pi and ESP32-S3.
- The ESP32-S3 is configured for the Jazzy ROS 2 distribution.
- The micro-ROS transport is custom-framed UART at 115200 baud.
- The ESP32-S3 currently subscribes to `/drive` using `ackermann_msgs/msg/AckermannDriveStamped`.
- The current `/drive` firmware path uses `speed` (m/s), with positive `acceleration` and `jerk` treated as limits; zero means no limit. It converts speed to RoboClaw encoder counts/s using the wheel radius and encoder resolution above. `steering_angle` is not acted on, and actuator initialization/control is intentionally disabled for now.
Before changing topic names or message types, inspect both the ESP32-S3 and Raspberry Pi ROS 2 interfaces. Keep naming and units documented and consistent.

## Firmware conventions

- The firmware is C++ for Arduino/ESP-IDF and is built with PlatformIO.
- Keep hardware pin definitions and constants in named `constexpr` values.
- Keep hardware drivers separated by subsystem:
  - actuator implementation in `actuator.*`
  - motor and encoder implementation in `motors.*`
  - micro-ROS transport and topics in `ros_interface.*`
- Prefer `ESP_ERROR_CHECK` or explicit error handling for ESP-IDF API failures.
- Use abort or a fail-safe state for required initialization failures; do not silently continue with uninitialized motors or sensors.
- Put blocking or potentially blocking operations in setup or dedicated tasks rather than the Arduino loop.
- Keep loop work short and call the micro-ROS spin function regularly.
- Use clear names and short comments only where hardware behavior or a protocol is not obvious.

## Editing guidance

- Make surgical changes and preserve existing behavior unless the task explicitly changes it.
- Read the relevant hardware interface before changing a pin, topic, message field, or unit.
- Do not edit `.pio/`, generated build files, or dependency backups.
- Do not commit secrets, API keys, network credentials, or correction-source credentials.
- Update this file when architectural boundaries or hardware interfaces change.
- Preserve unrelated working-tree changes. The repository may contain uncommitted work.

## Build and validation

Build the ESP32-S3 firmware with:

```bash
pio run
```

Build a specific environment explicitly with:

```bash
pio run -e esp32dev
```

Upload the firmware with:

```bash
pio run -e esp32dev --target upload
```

Open the serial monitor with:

```bash
pio device monitor -b 115200
```

Run the smallest relevant hardware test possible, then verify:

1. The firmware builds without warnings or errors.
2. The ESP32-S3 connects to the micro-ROS agent.
3. `/heartbeat` is received and `/drive` commands are handled as expected.
4. Motor and actuator outputs remain stopped at startup.
5. Encoder, IMU, ultrasonic, and spray interfaces fail safely if unavailable.
