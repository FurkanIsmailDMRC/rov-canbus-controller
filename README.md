# ROV CAN-Bus Controller

Arduino-based underwater ROV (Remotely Operated Vehicle) thruster and stabilization controller communicating over **CAN-Bus (MCP2515)** and using an **MPU6050** IMU for tilt stabilization.

## Features
- **8-Thruster Control (PWM / ESC):** 4 horizontal thrusters (`FR`, `FL`, `BR`, `BL`) and 4 vertical thrusters (`UFR`, `UFL`, `UBR`, `UBL`) driven via `Servo.writeMicroseconds()` around a `1500` µs neutral point (`±400` range).
- **CAN-Bus Command Reception:** Reads 6-channel control frames at `125 kbps` via `MCP2515` (CS pin `53`):
  - `data[0]`: Forward / Backward (`a`)
  - `data[1]`: Vertical heave (`b`)
  - `data[2]`: Yaw / Turning (`c`)
  - `data[3]`: Auxiliary servo toggle (`d`, `0°` / `120°`)
  - `data[4]`: Secondary vertical trim (`f`)
  - `data[5]`: Stabilization axis mode (`e`: `1` = X-axis, `0` = Y-axis)
- **MPU6050 Auto-Stabilization:** Automatic vertical thruster compensation when manual vertical commands are idle.
- **Auxiliary Servo:** Controlled on pin `12`.

## Pinout (Arduino Mega)

| Component | Pin |
| :--- | :--- |
| Horizontal Thrusters (`FR`, `FL`, `BR`, `BL`) | `3`, `6`, `9`, `5` |
| Vertical Thrusters (`UFR`, `UFL`, `UBR`, `UBL`) | `4`, `7`, `8`, `10` |
| Auxiliary Servo | `12` |
| MCP2515 CAN CS | `53` |
| MPU6050 | I2C (`SDA` / `SCL`) |

## Dependencies
- `Servo` (built-in)
- `SPI` (built-in)
- `Wire` (built-in)
- [arduino-mcp2515](https://github.com/autowp/arduino-mcp2515)
- MPU6050 library (`MPU6050.h`)

## Usage
1. Open [`arackodu/arackodu.ino`](arackodu/arackodu.ino) in the Arduino IDE.
2. Install the required CAN-Bus (`mcp2515`) and `MPU6050` libraries.
3. Select your board (e.g., **Arduino Mega 2560**) and upload.
4. Wait ~8 seconds at boot for ESC arming (`1500` µs neutral signal is sent to all 8 thrusters).
