# ArmSync v4.3

ESP32 MicroPython 1.29 firmware for a 4-DOF robotic arm with deterministic 50 Hz servo control, dual Wi-Fi SoftAP UDP & USB Serial transports, thermal auto-cool, and a 3-pass automated verification suite.

## Files

- `main.py` — ESP32 MicroPython 1.29 firmware (save on ESP32 as `main.py`)
- `verify_main.py` — 3-pass automated verification suite (static AST/protocol check, safety/kinematic behavior, and end-to-end 50 Hz loop simulation)

## Hardware Pinout (50 Hz PWM)

| Joint | Pin | Servo | Default Safe Range | Home |
| --- | --- | --- | --- | --- |
| Base | GPIO 13 | SG90 | 25.0° – 155.0° | 90.0° |
| Shoulder | GPIO 14 | MG90S | 100.0° – 170.0° | 165.0° |
| Elbow | GPIO 27 | MG90S | 85.0° – 165.0° | 90.0° |
| Gripper | GPIO 26 | SG90 | 137.0° – 156.0° | 140.0° |

## Transports

- **Wi-Fi SoftAP:** `RobotArm-ESP32` / UDP `192.168.4.1:4210` (13-byte / 30-byte binary packets with CRC-8 and 15-byte ACKs)
- **USB Serial:** 115200 baud (`#<hex>\n` RX, `!<hex>\n` TX)

## Key Safety Features

- Cool-start boot (all PWM outputs start at `duty_u16 = 0`)
- 80 ms staggered servo wakeup to curb inrush current spikes
- 85.0°/s speed ceiling (1.7° per 20 ms tick) and hard mechanical clamping
- Per-joint thermal auto-cool (1.2 s for Base/Gripper, 6.0 s for Shoulder/Elbow)
- Persistent calibration config (`armsync_cfg.json`)

## Running Verification

```bash
python verify_main.py
```
