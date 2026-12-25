# STM32 Mecanum Motor Controller

Firmware for the STM32F401CCU6 that drives the four wheels of a mecanum mobile robot. It receives velocity commands over UART, runs closed-loop speed control on each wheel and sends telemetry back to the main computer.

## Features

- Speed control for four motors every 10 ms, using PID plus feedforward
- Feedforward constants set separately for each motor
- Mecanum inverse kinematics on the microcontroller
- Acceleration ramp limited to 0.4 m/s²
- PID gains adjustable over UART while running
- Watchdog that stops the motors after 500 ms without a valid velocity command
- BMI088 IMU driver, disabled by default (`BMI088_ENABLE`)

## Control loop

```mermaid
flowchart LR
    CMD["UART command<br/>vx, vy, wz"] --> IK["Inverse kinematics"]
    IK --> RAMP["Acceleration ramp"]
    RAMP --> CTRL["PID + feedforward"]
    CTRL --> PWM["PWM"] --> MOTOR["4 motors"]
    MOTOR --> ENC["Encoders"] --> CTRL
    ENC --> FB["UART telemetry"]
```

## Serial protocol

USART1 at 115200 baud. Commands start with `0xAA 0x55`, integers are big-endian `int16`, and the last byte is the XOR of all previous bytes.

| Command | ID | Size | Payload |
| --- | --- | --- | --- |
| Velocity | `0x01` | 10 bytes | `vx`, `vy` in mm/s, `wz` in mrad/s |
| PID gains | `0x02` | 28 bytes | `kp`, `ki`, `kd` × 1000 for each of the four wheels |

The controller sends wheel telemetry every 20 ms. The code is in [`rs485_protocol.c`](Core/Src/rs485_protocol.c).

## Configuration

Robot settings are in [`Core/Inc/robot_config.h`](Core/Inc/robot_config.h). Check these before running on a different robot:

| Setting | Value |
| --- | --- |
| Wheel diameter | 97 mm |
| Encoder counts per wheel revolution | 3598.6 (measured) |
| `MECANUM_BASE_X_M`, `MECANUM_BASE_Y_M` | 0.20 m, 0.20 m |
| Target speed limit | 2.0 m/s |

## Build and flash

1. Open STM32CubeIDE and choose **File → Import → Existing Projects into Workspace**.
2. Select this folder and build the project.
3. Connect an ST-Link and choose **Run**.

Lift the wheels off the ground for the first test.

## Third-party code

Includes ST's HAL and CMSIS drivers, and the Bosch BMI08x Sensor API ([license](LICENSE-BMI08x-SensorAPI.txt)).
