# Arduino Mega Firmware Notes

The Arduino Mega is the real-time I/O board for drive motors, sensors and manipulator; the
Linux host/SBC runs planning and is the only serial client. Optional secondary microcontrollers
are auxiliary I/O only.

The firmware source is authoritative for pins, commands and constants:
`omni_motor_control/omni_motor_control.ino` + `config.h`.

## Wiring quirks not visible in code

- YFROBOT v2 motor shield on I2C (D20 SDA / D21 SCL); motors controlled through the shield,
  encoders wired to D2-D9.
- Six Sharp GP2Y0A02YK0F IR sensors on A0/A1/A2/A9/A10/A11; three line sensors on A6/A7/A8.
  Line ADC: **higher raw value = darker surface**, on-line when `raw > 512`.
- Two HC-SR04 front sensors on D22/D23 (left) and D24/D25 (right). Firmware reports cm; host
  converts to mm around the VFF path.
- Lifter limit switches D26 (top), D27 (bottom), normally open; lifter also has a 5 s safety
  timeout.
- Servos use YFROBOT channels 8 (tilt) and 9 (gripper). Tilt range 0-145°, gripper 0-180°.
- Power the Arduino from external 7-12 V on VIN and keep sensor/motor grounds common.

## Calibration / bring-up (judgement, not automatable)

1. Power the board without motor power first; verify sensor readings with `sr`.
2. Confirm wheel direction/encoder sign per motor with the `1`-`4` motor tests before driving.
3. Tune line threshold from raw A6-A8 readings over tape vs floor (default 512) before enabling
   line following.
4. Tune PID in `config.h` while watching RPM logs; change one gain at a time.
5. Keep the physical E-stop reachable. Software stops are not a substitute for a hardware cut-off.
