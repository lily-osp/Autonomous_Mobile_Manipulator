# Autonomous Mobile Manipulator

Hexagonal 3-wheel omnidirectional mobile manipulator: Arduino Mega real-time I/O, host Flask API + RRT* planner, and a Three.js digital twin.

## Architecture

```text
Host: frontend (Vite/Three.js :3000) -> nginx -> Flask API (:8001)
                                                 | serial 115200
Arduino Mega: 6 IR + 2 HC-SR04 + 3 line sensors, 3 omni motors + gripper/tilt/lifter
```

- Digital twin runs locally in the browser (`frontend/src/engine`), independent of hardware.
- Backend simulation (`ros2_ws/src/my_robot_automation/scripts/simulation_engine.py`) shares the same
  coordinate convention: **+X right, +Y forward, +Z up; heading 0 = +Y, clockwise positive; mm in the
  twin/physics, metres at the backend boundary**.
- Sensor mounts and collision geometry are defined once in `frontend/src/engine/sensor-layout.ts`
  and `frontend/src/engine/collision.ts`.
- Serial protocol, pin assignments and PID constants live in
  `for_the_mega/omni_motor_control/omni_motor_control.ino` and `config.h`.

## Quick Start

```bash
docker compose up -d --build
# Frontend + Digital Twin: http://localhost:3000
# API:                     http://localhost:8001
```

Hardware/simulation setup notes and wiring quirks: `for_the_mega/README.md`.

## Verification

Executable contracts replace duplicated prose tables. Run before every commit:

```bash
(cd frontend && npm test && npm run typecheck && npm run build)
python3 -B -m unittest discover -s tests -v
```

- `frontend/tests/digital-twin-contracts.test.mjs`: sensor frames, collision, RRT, physics,
  mock sensors, occupancy grid, recording/playback.
- `tests/test_contracts.py`: simulation kinematics/sensors, command validation, and
  cross-layer parity (frontend mounts vs Python, firmware command handlers vs backend whitelist).

## Safety

Physical robot motion is never simulated accidentally: local twin simulation sends no hardware
commands. Emergency stop is `v` in firmware and `POST /api/robot/emergency-stop` on the backend;
it clears continuous commands and latches a safe stop. Ask before running anything against real
hardware.

## Roadmap

Open work items: `TODO.md`.
