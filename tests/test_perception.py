"""TF-Luna / camera perception geometry, engine integration and HTTP contract."""
import json
import math
import pathlib
import sys
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "ros2_ws" / "src" / "my_robot_automation" / "scripts"
sys.path.insert(0, str(SCRIPTS))

import perception  # noqa: E402
from app import FlaskApp  # noqa: E402
from simulation_engine import TF_LUNA_MAX_MM, SimulationEngine, reset_engine  # noqa: E402


def box(x, y, w=0.4, h=0.4, **extra):
    return {"x": x, "y": y, "w": w, "h": h, **extra}


def seen(obstacles, heading=0, **kwargs):
    return perception.camera_vision(0, 0, heading, obstacles, **kwargs)


class TfLunaTests(unittest.TestCase):
    def test_empty_world_returns_max_range(self):
        self.assertEqual(perception.tf_luna_range(0, 0, 0, []), 1.5)

    def test_arm_ray_hits_ahead_from_arm_offset(self):
        # Gripper arm at tilt 90/lifter 50: x=0.020, y=0.187, z=0.25, forward +Y.
        self.assertAlmostEqual(perception.tf_luna_range(0, 0, 0, [box(0, 1)]), 0.613)
        for behind_or_beside in (box(0, -1), box(1, 0)):
            self.assertEqual(perception.tf_luna_range(0, 0, 0, [behind_or_beside]), 1.5)

    def test_heading_rotates_arm_mount_and_ray(self):
        self.assertAlmostEqual(perception.tf_luna_range(0, 0, 90, [box(1, 0)]), 0.613)
        self.assertAlmostEqual(perception.tf_luna_range(0, 0, 180, [box(0, -1)]), 0.613)

    def test_tilt_and_lifter_change_what_the_lidar_sees(self):
        low_wall = box(0, 1, height=0.2)
        self.assertAlmostEqual(
            perception.tf_luna_range(0, 0, 0, [low_wall], tilt_deg=90, lifter_pct=0), 0.613)
        self.assertEqual(
            perception.tf_luna_range(0, 0, 0, [low_wall], tilt_deg=90, lifter_pct=100), 1.5)
        self.assertEqual(
            perception.tf_luna_range(0, 0, 0, [box(0, 1)], tilt_deg=0), 1.5)

    def test_matches_engine_lidar_and_sensor(self):
        engine = SimulationEngine()
        for pose in ((0, 0, 90), (0.3, 1.5, 7), (-0.6, 0.2, 0), (0, -2, 33)):
            engine.set_position(*pose)
            expected = perception.tf_luna_range(
                engine.x, engine.y, engine.heading, engine.obstacles,
                tilt_deg=perception.DEFAULT_TILT_DEG, lifter_pct=perception.DEFAULT_LIFTER_PCT)
            self.assertAlmostEqual(engine.get_lidar_reading(), expected, msg=pose)
            with mock.patch("simulation_engine.random.gauss", return_value=0.0):
                sensed = engine.get_sensors()["tf_luna_distance"] / 1000
            self.assertAlmostEqual(engine.get_lidar_reading(), sensed, delta=0.001, msg=pose)

    def test_bad_input(self):
        with self.assertRaises(ValueError):
            perception.tf_luna_range(math.nan, 0, 0, [])
        junk = [None, {}, box(math.inf, 0), box(0, 1, w=-1)]
        self.assertEqual(perception.tf_luna_range(0, 0, 0, junk), 1.5)


class ArenaWallTests(unittest.TestCase):
    def test_wall_geometry_has_inner_faces_on_bounds(self):
        bounds = {'x_min': -5.0, 'x_max': 5.0, 'y_min': -5.0, 'y_max': 5.0}
        walls = {w['id']: w for w in perception.arena_walls(bounds)}
        self.assertEqual(set(walls), {'arena_north', 'arena_south', 'arena_east', 'arena_west'})
        self.assertAlmostEqual(walls['arena_north']['y'] - walls['arena_north']['h'] / 2, 5.0)
        self.assertAlmostEqual(walls['arena_south']['y'] + walls['arena_south']['h'] / 2, -5.0)
        self.assertAlmostEqual(walls['arena_east']['x'] - walls['arena_east']['w'] / 2, 5.0)
        self.assertAlmostEqual(walls['arena_west']['x'] + walls['arena_west']['w'] / 2, -5.0)
        self.assertEqual(walls['arena_north']['height'], perception.ARENA_WALL_HEIGHT_M)
        self.assertEqual(perception.arena_walls(None), [])

    def test_engine_sensors_lidar_and_camera_register_walls(self):
        engine = SimulationEngine()
        engine.reset([])
        engine.set_position(-4.65, 0, 0)
        with mock.patch("simulation_engine.random.gauss", return_value=0.0):
            sensors = engine.get_sensors()
        self.assertAlmostEqual(sensors["laser_left_front"], 160, delta=1)
        engine.set_position(0, 4.7, 0)
        self.assertAlmostEqual(engine.get_lidar_reading(), 0.113, places=3)
        engine.set_position(0, 4.6, 0)
        perception_state = engine.get_perception()
        self.assertGreaterEqual(perception_state["camera"]["visible_count"], 1)
        self.assertAlmostEqual(perception_state["camera"]["nearest_obstacle_m"], 0.213, delta=0.05)


class CameraPoseTests(unittest.TestCase):
    def assert_vector(self, actual, expected):
        for key, value in zip("xyz", expected):
            self.assertAlmostEqual(actual[key], value, msg=key)

    def test_tilt_forward_up_down(self):
        forward = perception.camera_pose(0, 0, 0)
        self.assert_vector(forward["position"], (-0.020, 0.187, 0.25))
        self.assert_vector(forward["forward"], (0, 1, 0))
        self.assertEqual(forward["pitch_deg"], 0)
        up = perception.camera_pose(0, 0, 0, tilt_deg=0)
        self.assert_vector(up["position"], (-0.020, 0.205, 0.272))
        self.assert_vector(up["forward"], (0, 0, 1))
        down = perception.camera_pose(0, 0, 0, tilt_deg=145)
        self.assertEqual(down["pitch_deg"], -55)
        self.assertGreater(down["forward"]["y"], 0)
        self.assertLess(down["forward"]["z"], 0)

    def test_lifter_height_and_heading(self):
        low = perception.camera_pose(0, 0, 0, lifter_pct=0)["position"]["z"]
        high = perception.camera_pose(0, 0, 0, lifter_pct=100)["position"]["z"]
        self.assertAlmostEqual(high - low, 0.16)
        turned = perception.camera_pose(1, 2, 90)
        self.assert_vector(turned["position"], (1.187, 2.020, 0.25))
        self.assert_vector(turned["forward"], (1, 0, 0))

    def test_inputs_are_clamped(self):
        pose = perception.camera_pose(0, 0, 0, tilt_deg=999, lifter_pct=math.nan)
        self.assertEqual((pose["tilt_deg"], pose["lifter_pct"]), (145, 50))


class VisibilityTests(unittest.TestCase):
    def test_forward_visible_behind_not(self):
        result = seen([box(0, -1), box(0, 1)])
        self.assertEqual(result["visible_count"], 1)
        self.assertEqual(result["visible_objects"][0]["index"], 1)
        self.assertAlmostEqual(result["nearest_obstacle_m"], 0.613)

    def test_horizontal_fov_edge(self):
        cam = perception.camera_pose(0, 0, 0)["position"]
        for angle, count in ((-31, 0), (-29, 1), (29, 1), (31, 0)):
            target = box(cam["x"] + math.tan(math.radians(angle)), cam["y"] + 1, 0.01, 0.01)
            self.assertEqual(seen([target])["visible_count"], count, msg=angle)

    def test_wide_wall_with_off_axis_centre_is_visible(self):
        result = seen([box(3, 1, w=8, h=0.1)])
        self.assertEqual(result["visible_count"], 1)
        self.assertAlmostEqual(result["nearest_obstacle_m"], 0.76, delta=0.05)

    def test_range_limit(self):
        self.assertEqual(seen([box(0, 3.5)])["visible_count"], 0)
        self.assertIsNone(seen([])["nearest_obstacle_m"])

    def test_tilt_and_height(self):
        ahead = [box(0, 1)]
        self.assertEqual(seen(ahead, tilt_deg=0)["visible_count"], 0)
        self.assertEqual(seen(ahead, tilt_deg=145)["visible_count"], 0)
        tall = [box(0, 1.0, h=0.1, height=2.0)]
        self.assertEqual(seen(tall, tilt_deg=145)["visible_count"], 0)
        self.assertEqual(seen(tall, tilt_deg=30)["visible_count"], 1)


class EngineTests(unittest.TestCase):
    def test_default_world(self):
        engine = SimulationEngine()
        engine.set_position(0, 0, 90)
        state = engine.get_perception()
        self.assertEqual(state["lidar"], {
            "type": "tf_luna",
            "single_point": True,
            "mount": {
                "frame": "gripper_arm",
                "x": 0.02, "y": 0.02, "z": 0.002,
                "pivot": {"x": 0.0, "y": 0.185, "z": 0.27},
                "tilt_deg": 90.0, "lifter_pct": 50.0,
            },
            "max_range_m": 1.5,
            "distance_m": 0.413,
        })
        self.assertIn(0, [o["index"] for o in state["camera"]["visible_objects"]])
        json.dumps(state, allow_nan=False)


class RouteTests(unittest.TestCase):
    URL = "/api/robot/perception"

    def setUp(self):
        reset_engine()
        self.client = FlaskApp(simulation_mode=True).app.test_client()

    def test_success_structure(self):
        response = self.client.get(self.URL + "?tilt=120&lifter=100")
        self.assertEqual(response.status_code, 200)
        body = response.get_json()
        self.assertTrue(body["success"] and body["simulation_mode"])
        self.assertEqual((body["lidar"]["type"], body["lidar"]["single_point"]), ("tf_luna", True))
        self.assertEqual(body["lidar"]["mount"]["frame"], "gripper_arm")
        self.assertEqual(body["lidar"]["mount"]["tilt_deg"], 120.0)
        self.assertEqual(body["lidar"]["mount"]["lifter_pct"], 100.0)
        self.assertEqual(body["lidar"]["distance_m"], 1.5)
        self.assertNotIn("scan", body["lidar"])
        self.assertNotIn("sectors", body["lidar"])
        self.assertEqual(body["camera"]["pose"]["tilt_deg"], 120)
        self.assertEqual(body["camera"]["pose"]["lifter_pct"], 100)
        self.assertEqual(self.client.get(self.URL).status_code, 200)

    def test_invalid_params_are_400(self):
        for query in ("tilt=-1", "tilt=146", "tilt=nan", "tilt=inf", "tilt=", "tilt=abc",
                      "lifter=101", "lifter=-0.1", "lifter=1e400"):
            self.assertEqual(self.client.get(f"{self.URL}?{query}").status_code, 400, msg=query)

    def test_hardware_mode_is_503(self):
        response = FlaskApp(simulation_mode=False).app.test_client().get(self.URL)
        self.assertEqual(response.status_code, 503)
        self.assertEqual(response.get_json(), {
            "success": False,
            "error": "lidar/camera perception requires simulation mode (no hardware lidar driver configured)",
        })

    def test_delegates_to_main_app(self):
        main_app = mock.Mock()
        main_app.get_perception_state.return_value = {"lidar": {}, "camera": {}}
        client = FlaskApp(simulation_mode=True, main_app=main_app).app.test_client()
        self.assertEqual(client.get(self.URL + "?tilt=10").status_code, 200)
        main_app.get_perception_state.assert_called_once_with(10.0, 50.0)


if __name__ == "__main__":
    unittest.main()
