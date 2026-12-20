"""Executable contracts between firmware, backend simulation and the twin.

Run: python3 -B -m unittest discover -s tests -v
"""
import ast
import math
import pathlib
import random
import re
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "ros2_ws" / "src" / "my_robot_automation" / "scripts"
sys.path.insert(0, str(SCRIPTS))

import simulation_engine as sim_mod  # noqa: E402


class SimulationContracts(unittest.TestCase):
    def test_translation_uses_dt(self):
        sim = sim_mod.SimulationEngine()
        sim.reset([])
        for _ in range(30):
            sim.step("f", 1.0 / 30.0)
        self.assertAlmostEqual(sim.total_distance, 0.3, places=5)
        self.assertAlmostEqual(sim.x, 0.0, places=5)
        self.assertAlmostEqual(sim.y, -2.0 + 0.3, places=5)

    def test_diagonal_and_turn_directions(self):
        sim = sim_mod.SimulationEngine()
        for cmd, sx, sy in (("q", -1, 1), ("e", 1, 1), ("z", -1, -1), ("x", 1, -1)):
            sim.reset([])
            sim.set_position(0, 0, 0)
            for _ in range(15):
                sim.step(cmd, 1.0 / 30.0)
            self.assertAlmostEqual(math.copysign(1, sim.x), sx, msg=cmd)
            self.assertAlmostEqual(math.copysign(1, sim.y), sy, msg=cmd)
        sim.reset([])
        sim.set_position(0, 0, 0)
        for _ in range(30):
            sim.step("t", 1.0 / 30.0)
        self.assertAlmostEqual(sim.heading, 300.0, places=1)  # left turn decreases clockwise heading
        for _ in range(30):
            sim.step("y", 1.0 / 30.0)
        self.assertAlmostEqual(sim.heading, 0.0, places=1)

    def test_sensor_frames_and_units(self):
        sim = sim_mod.SimulationEngine()
        sim.reset([{"x": 0.0, "y": 1.0, "w": 2.0, "h": 0.2}])
        sim.set_position(0, 0, 0)
        random.seed(7)
        sensors = sim.get_sensors()
        expected = (0.9 - 0.1645) / math.cos(math.radians(30)) * 1000
        self.assertLess(abs(sensors["ultra_front_left"] - expected), 160)
        self.assertLess(abs(sensors["ultra_front_right"] - expected), 160)
        self.assertTrue(640 <= sensors["tf_luna_distance"] <= 790)
        self.assertGreater(sensors["laser_left_front"], 1400)
        self.assertGreater(sensors["laser_right_front"], 1400)
        self.assertLess(sensors["line_center"], 512)

    def test_command_and_obstacle_validation(self):
        for cmd in ("f", "b", "q", "e", "z", "x", "t", "y", "s", "v", "u", "d",
                    "no", "nc", "nh", "mu", "md", "mc", "sr", "se", "sd", "ta90", "ga180"):
            self.assertTrue(sim_mod.is_valid_command(cmd), cmd)
        for cmd in ("", "go", "gc", "lu50", "ta181", "ga-1", "wstop", "cmd; rm"):
            self.assertFalse(sim_mod.is_valid_command(cmd), cmd)
        self.assertEqual(sim_mod.validate_obstacles([]), [])
        self.assertIsNone(sim_mod.validate_obstacles({"x": 0}))
        self.assertIsNone(sim_mod.validate_obstacles([{"x": 0, "y": 0, "w": -1, "h": 1}]))
        self.assertIsNotNone(sim_mod.validate_obstacles([{"x": 0, "y": 0, "w": 1, "h": 1}]))


class CrossLayerContracts(unittest.TestCase):
    def test_mounts_match_frontend_sensor_layout(self):
        ts = (ROOT / "frontend/src/engine/sensor-layout.ts").read_text()
        mounts = {}
        for m in re.finditer(
            r"(\w+): mount\(\s*(-?[\d.]+),\s*(-?[\d.]+),\s*(-?[\d.]+),\s*(\d+)", ts
        ):
            mounts[m.group(1)] = {
                "x": float(m.group(2)), "y": float(m.group(3)), "angle": float(m.group(4))
            }
        expected = {}
        for name, cfg in sim_mod.SENSOR_GEOMETRY["laser"].items():
            expected[f"laser_{name}"] = cfg
        for name, cfg in sim_mod.SENSOR_GEOMETRY["ultra"].items():
            expected[f"ultra_{name}"] = cfg
        self.assertGreaterEqual(len(mounts), 11)
        self.assertNotIn("tf_luna", mounts)
        for key, cfg in expected.items():
            self.assertIn(key, mounts)
            self.assertAlmostEqual(mounts[key]["x"], cfg["x"], places=6)
            self.assertAlmostEqual(mounts[key]["y"], cfg["y"], places=6)
            self.assertAlmostEqual(mounts[key]["angle"], cfg["angle"], places=6)
        arm_tf = re.search(
            r"export const TF_LUNA_MOUNT = Object\.freeze\(\{\s*"
            r"x:\s*(-?[\d.]+),\s*y:\s*(-?[\d.]+),\s*z:\s*(-?[\d.]+),\s*maxRangeMm:\s*(\d+)", ts)
        self.assertIsNotNone(arm_tf)
        self.assertEqual(
            tuple(float(arm_tf.group(i)) for i in (1, 2, 3)),
            sim_mod.perception.TF_LUNA_OFFSET,
        )
        self.assertEqual(int(arm_tf.group(4)), int(sim_mod.perception.TF_LUNA_MAX_RANGE_M * 1000))
        arm_cam = re.search(
            r"export const CAMERA_MOUNT = Object\.freeze\(\{\s*"
            r"x:\s*(-?[\d.]+),\s*y:\s*(-?[\d.]+),\s*z:\s*(-?[\d.]+)", ts)
        self.assertIsNotNone(arm_cam)
        self.assertEqual(
            tuple(float(arm_cam.group(i)) for i in (1, 2, 3)),
            sim_mod.perception.CAMERA_OFFSET,
        )
        collision = (ROOT / "frontend/src/engine/collision.ts").read_text()
        half = int(re.search(r"ARENA_HALF_SIZE = (\d+)", collision).group(1))
        wall_height = int(re.search(r"ARENA_WALL_HEIGHT = (\d+)", collision).group(1))
        wall_thickness = int(re.search(r"ARENA_WALL_THICKNESS = (\d+)", collision).group(1))
        self.assertEqual(half, int(sim_mod.DEFAULT_BOUNDS["x_max"] * 1000))
        self.assertAlmostEqual(wall_height / 1000, sim_mod.perception.ARENA_WALL_HEIGHT_M)
        self.assertAlmostEqual(wall_thickness / 1000, sim_mod.perception.ARENA_WALL_THICKNESS_M)
        walls = {w["id"]: w for w in sim_mod.perception.arena_walls(sim_mod.DEFAULT_BOUNDS)}
        self.assertAlmostEqual(walls["arena_north"]["y"] - walls["arena_north"]["h"] / 2, half / 1000)

    def test_firmware_commands_match_backend_whitelist(self):
        ino = (ROOT / "for_the_mega/omni_motor_control/omni_motor_control.ino").read_text()
        start = ino.index("void executePiCommand")
        end = ino.index("void executeCommand", start)
        block = ino[start:end]
        firmware_single = set(re.findall(r"case '([a-zA-Z0-9])':", block))
        firmware_multi = set(re.findall(r'command\.startsWith\("([a-z]+)"\)', block))
        self.assertGreaterEqual(len(firmware_single), 15)
        self.assertTrue(firmware_single <= sim_mod.FIRMWARE_COMMANDS, firmware_single - sim_mod.FIRMWARE_COMMANDS)
        # ta<angle>/ga<angle> are validated by regex, other prefixes are literals.
        literal_prefixes = firmware_multi - {"ta", "ga"}
        self.assertTrue(literal_prefixes <= sim_mod.FIRMWARE_COMMANDS, literal_prefixes - sim_mod.FIRMWARE_COMMANDS)

    def test_firmware_motor_angles_and_pin_constants_are_defined(self):
        cfg = (ROOT / "for_the_mega/omni_motor_control/config.h").read_text()
        for needle in ("IR_LEFT_1_PIN", "IR_LEFT_2_PIN", "IR_RIGHT_1_PIN", "IR_RIGHT_2_PIN",
                       "IR_BACK_1_PIN", "IR_BACK_2_PIN", "ULTRASONIC_FRONT_LEFT_TRIG",
                       "ULTRASONIC_FRONT_RIGHT_TRIG", "LINE_SENSOR_LEFT", "LINE_SENSOR_CENTER",
                       "LINE_SENSOR_RIGHT", "TILT_SERVO_CHANNEL", "GRIPPER_SERVO_CHANNEL"):
            self.assertRegex(cfg, rf"const int {needle} = ", needle)
        self.assertIn("LINE_SENSOR_THRESHOLD = 512", cfg)
        self.assertIn("MOTOR_ANGLES[4] = {0, 45, 135, 180}", cfg)

    def test_simulation_engine_has_no_unvalidated_placeholders(self):
        src = (SCRIPTS / "simulation_engine.py").read_text()
        ast.parse(src)
        self.assertNotIn("line_center'] = 1", src)


if __name__ == "__main__":
    unittest.main()
