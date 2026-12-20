# Agent Notes

- Verify changes with `(cd frontend && npm test && npm run typecheck && npm run build)` and
  `python3 -B -m unittest discover -s tests -v`.
- Behaviour invariants belong in tests/types, not prose docs.
- Never send motion commands to real hardware unless the user explicitly asks; local twin
  simulation must stay hardware-free. Emergency stop command is firmware `v` /
  `POST /api/robot/emergency-stop`.
- Hardware pin/command/constant truth is `for_the_mega/omni_motor_control/config.h` and the
  `.ino`; sensor geometry truth is `frontend/src/engine/sensor-layout.ts`.
- Compute unit requirement is any Linux computer/SBC; Raspberry Pi is optional. Mega is I/O;
  optional secondary MCU is auxiliary I/O only.
