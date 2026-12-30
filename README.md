# STM32 Mecanum Motor Controller

Firmware for the STM32F401CCU6 that drives the four wheels of a mecanum mobile robot. It receives velocity commands over UART, runs closed-loop speed control on each wheel and sends telemetry back to the main computer.

## Features

- Speed control for four motors every 10 ms, using PID plus feedforward
- Feedforward constants set separately for each motor
- Mecanum inverse kinematics on the microcontroller
- Acceleration ramp limited to 0.4 m/s²
- PID gains adjustable over UART while running
- Watchdog that stops the motors after 500 ms without a valid velocity command
- BMI088 IMU: calibrated yaw rate sent to the main computer
- 25 MHz crystal as clock source, with automatic fallback to the internal oscillator
- CRC-16 frame checksums, with support for the older XOR format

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

USART1 at 115200 baud. Every frame starts with `0xAA`, a format byte and an ID. Integers are big-endian.

| Format byte | Checksum at the end |
| --- | --- |
| `0x55` | XOR of all previous bytes, 1 byte |
| `0x56` | CRC-16/CCITT-FALSE, 2 bytes |

The firmware answers in the format it receives. After the first valid CRC-16 frame it ignores XOR frames until the next reset.

| Direction | ID | Size (XOR / CRC-16) | Payload |
| --- | --- | --- | --- |
| Received: velocity | `0x01` | 10 / 11 bytes | `vx`, `vy` in mm/s, `wz` in mrad/s |
| Received: PID gains | `0x02` | 28 / 29 bytes | `kp`, `ki`, `kd` × 1000 for each of the four wheels |
| Sent: wheel speeds | `0x01` | 12 / 13 bytes | Four wheel speeds, RPM × 10, every 20 ms |
| Sent: PID gains | `0x03` | 10 / 11 bytes | `kp`, `ki`, `kd` × 1000 of the first wheel |
| Sent: IMU | `0x04` | 10 / 11 bytes | Timestamp in ms (`uint32`), yaw rate in mrad/s, about 25 times per second |

The code is in [`rs485_protocol.c`](Core/Src/rs485_protocol.c). On the robot, [`pi_amr_controller`](https://github.com/vtd214/amr-navigation/tree/master/pi_amr_controller) is the other side of this link.

## Configuration

Robot settings are in [`Core/Inc/robot_config.h`](Core/Inc/robot_config.h). Check these before running on a different robot:

| Setting | Value |
| --- | --- |
| Wheel diameter | 97 mm |
| Encoder counts per wheel revolution | 3598.6 (measured) |
| `MECANUM_BASE_X_M`, `MECANUM_BASE_Y_M` | 0.170055 m, 0.167845 m (measured) |
| `PID_KP`, `PID_KI`, `PID_KD` | 300, 3000, 0 |
| Feedforward `PWM_FF_M1_K` to `PWM_FF_M4_OFFSET` | Measured for each motor |
| Target speed limit | 2.0 m/s |

## Pin assignment

STM32F401CCU6. The pins are set in [`main.h`](Core/Inc/main.h) and `ommi_stm32.ioc`.

### Motors and encoders

| Motor | Wheel | LPWM | RPWM | Driver enable | Encoder C1 | Encoder C2 |
| --- | --- | --- | --- | --- | --- | --- |
| M1 | Front left | PA8 | PB14 | PC13 | PA15 | PB3 |
| M2 | Front right | PB15 | PA11 | PC14 | PB4 | PB5 |
| M3 | Rear left | PA2 | PA3 | PC15 | PB6 | PB7 |
| M4 | Rear right | PB8 | PB9 | PB12 | PA0 | PA1 |

The PWM frequency is 1 kHz. One enable pin serves both the R_EN and L_EN inputs of a driver.

### IMU (BMI088, SPI1)

| BMI088 signal | STM32 pin |
| --- | --- |
| SCK | PA5 (`SPI1_SCK`) |
| SDO1, SDO2 (sensor output) | PA6 (`SPI1_MISO`) |
| SDI (sensor input) | PA7 (`SPI1_MOSI`) |
| CSB1, accelerometer chip select | PA4 (`IMU_CS1`) |
| CSB2, gyroscope chip select | PB0 (`IMU_CS2`) |

| IMU setting | Value |
| --- | --- |
| SPI | Mode 0, 500 kHz |
| Accelerometer | ±3 g, 100 Hz |
| Gyroscope | ±250 °/s, 100 Hz |
| Axes on the robot | X forward, Y left, Z up |

The gyroscope offset is measured at every startup. Keep the robot still while the STM32 powers on or resets.

### Other connections

| Function | Pin |
| --- | --- |
| UART to the RS485 module, TX | PA9 |
| UART to the RS485 module, RX | PA10 |
| RS485 direction (`RS485_DE`) | PB13, kept low and not switched by the firmware |
| ST-Link SWDIO, SWCLK | PA13, PA14 |
| 25 MHz crystal | PH0, PH1 |

## Build and flash

1. Open STM32CubeIDE and choose **File → Import → Existing Projects into Workspace**.
2. Select this folder and build the project.
3. Connect an ST-Link and choose **Run**.

Lift the wheels off the ground for the first test.

## Third-party code

Includes ST's HAL and CMSIS drivers, and the Bosch BMI08x Sensor API ([license](LICENSE-BMI08x-SensorAPI.txt)).
