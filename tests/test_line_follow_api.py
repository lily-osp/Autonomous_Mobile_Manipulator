"""Line-follower tuning, FSM integration and HTTP contract tests."""
import importlib
import pathlib
import sys
import types
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "ros2_ws" / "src" / "my_robot_automation" / "scripts"
sys.path.insert(0, str(SCRIPTS))

from fsm import RobotFSM, State  # noqa: E402
from line_follower import LineFollower  # noqa: E402


def import_backend():
    """Import main.py, stubbing the generated Prisma client when it is absent."""
    try:
        import prisma  # noqa: F401
        stubs = {}
    except ImportError:
        stub = types.ModuleType("prisma")
        stub.Json = stub.Prisma = object
        stubs = {"prisma": stub}
    try:
        with mock.patch.dict(sys.modules, stubs):
            return importlib.import_module("main"), None
    except ImportError as exc:
        return None, str(exc)


backend, import_error = import_backend()


def make_robot():
    """Real coordinator methods, FSM and follower without hardware start-up."""
    robot = object.__new__(backend.AutonomousMobileManipulator)
    robot.sent = []
    robot.line_follower = LineFollower(robot.sent.append)
    robot.mega_interface = mock.Mock()
    robot.mega_interface.send_command_to_mega.side_effect = robot.sent.append
    robot.wall_follower = mock.Mock()
    robot.task_sequencer = mock.Mock()
    robot.automation_engine = None
    robot.ai_engine = mock.Mock(running=False)
    robot.pick_place = mock.Mock(busy=False)
    robot.fsm = RobotFSM(State.IDLE)
    robot.fsm.on_transition(robot._on_fsm_transition)
    return robot


class TuningTests(unittest.TestCase):
    def test_tuning_and_status(self):
        follower = LineFollower(lambda cmd: None)
        follower.set_tuning(kp=3, kd=0)
        status = follower.status()
        self.assertEqual((status["kp"], status["ki"], status["kd"]), (3.0, 0.1, 0.0))
        self.assertFalse(status["active"])
        self.assertIsNone(status["last_command"])

    def test_invalid_tuning_changes_nothing(self):
        follower = LineFollower(lambda cmd: None)
        for bad in (-1, 1000, float("nan"), float("inf"), True, "2", 10 ** 400):
            with self.assertRaises(ValueError, msg=repr(bad)):
                follower.set_tuning(kp=5, ki=bad)
        self.assertEqual(follower.pid.kp, 2.0)

    def test_status_tracks_commands(self):
        sent = []
        follower = LineFollower(sent.append)
        follower.engage()
        follower.tick(False, False, True)
        self.assertEqual(follower.status()["last_error"], 2.0)
        self.assertEqual(follower.status()["last_command"], sent[-1])
        follower.disengage()
        self.assertEqual(follower.status()["last_command"], "s")


@unittest.skipIf(backend is None, f"backend dependencies missing: {import_error}")
class ModeTests(unittest.TestCase):
    def test_enable_and_disable(self):
        robot = make_robot()
        robot.ai_engine.running = True
        result = robot.set_line_follow(True, kp=4)
        self.assertTrue(result["success"])
        self.assertEqual(result["fsm_state"], "LINE_FOLLOW")
        self.assertTrue(result["status"]["active"])
        self.assertEqual(result["status"]["kp"], 4.0)
        robot.ai_engine.stop.assert_called_once()
        result = robot.set_line_follow(False)
        self.assertEqual(result["fsm_state"], "IDLE")
        self.assertFalse(result["status"]["active"])
        self.assertEqual(robot.sent[-1], "s")

    def test_estop_state_rejects_without_side_effects(self):
        robot = make_robot()
        robot.fsm.estop()
        robot.ai_engine.running = True
        result = robot.set_line_follow(True, kp=4)
        self.assertIn("preempt", result["error"])
        self.assertEqual(result["status"]["kp"], 2.0)
        robot.ai_engine.stop.assert_not_called()
        self.assertEqual(robot.set_line_follow(False)["fsm_state"], "ESTOP")

    def test_busy_pick_place_rejects(self):
        robot = make_robot()
        robot.pick_place.busy = True
        self.assertIn("preempt", robot.set_line_follow(True)["error"])
        self.assertEqual(robot.fsm.state, State.IDLE)

    def test_disable_leaves_other_modes_alone(self):
        robot = make_robot()
        robot.fsm.request(State.WALL_FOLLOW)
        robot.sent.clear()
        self.assertEqual(robot.set_line_follow(False)["fsm_state"], "WALL_FOLLOW")
        self.assertEqual(robot.sent, [])

    def test_reenable_restores_a_disengaged_follower(self):
        robot = make_robot()
        robot.set_line_follow(True)
        robot.line_follower.disengage()
        self.assertTrue(robot.set_line_follow(True)["status"]["active"])

    def test_disable_holds_while_still_on_line(self):
        robot = make_robot()
        robot.set_line_follow(True)
        robot.fsm.tick_line_sensors(True, True, False)
        robot.set_line_follow(False)
        robot.fsm.tick_line_sensors(True, True, False)
        self.assertEqual(robot.fsm.state, State.IDLE)

    def test_line_loss_still_disengages(self):
        robot = make_robot()
        robot.set_line_follow(True)
        robot.fsm.tick_line_sensors(False, True, True)
        robot.fsm.tick_line_sensors(False, False, False)
        self.assertEqual(robot.fsm.state, State.IDLE)
        self.assertFalse(robot.line_follower.active)


@unittest.skipIf(backend is None, f"backend dependencies missing: {import_error}")
class RouteTests(unittest.TestCase):
    URL = "/api/robot/line-follow"

    def setUp(self):
        self.robot = make_robot()
        self.server = backend.FlaskApp(mega_interface=self.robot.mega_interface, main_app=self.robot)
        self.client = self.server.app.test_client()

    def test_get_enable_tune_disable(self):
        self.assertEqual(self.client.get(self.URL).get_json()["fsm_state"], "IDLE")
        self.server._continuous_cmd = "f"
        response = self.client.post(self.URL, json={"kp": 3})
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.get_json()["fsm_state"], "LINE_FOLLOW")
        self.assertIsNone(self.server._continuous_cmd)
        response = self.client.post(self.URL + "/tuning", json={"kd": 1.5})
        self.assertEqual(response.get_json()["status"]["kd"], 1.5)
        self.assertTrue(response.get_json()["status"]["active"])
        response = self.client.post(self.URL, json={"enabled": False})
        self.assertEqual(response.get_json()["fsm_state"], "IDLE")

    def test_bad_input_is_400_and_does_not_enable(self):
        for payload in ({"kp": -1}, {"kp": "2"}, {"enabled": "false"}, [1]):
            self.assertEqual(self.client.post(self.URL, json=payload).status_code, 400, msg=payload)
        for body in ("{broken", '{"kp": NaN}'):
            response = self.client.post(self.URL, data=body, content_type="application/json")
            self.assertEqual(response.status_code, 400, msg=body)
        for payload in ({}, {"ki": True}):
            self.assertEqual(self.client.post(self.URL + "/tuning", json=payload).status_code, 400)
        self.assertEqual(self.robot.fsm.state, State.IDLE)

    def test_preempt_conflict_is_409(self):
        self.robot.fsm.estop()
        self.assertEqual(self.client.post(self.URL, json={}).status_code, 409)

    def test_emergency_stop_latches_and_release_is_safe(self):
        self.client.post(self.URL, json={})
        self.assertEqual(self.client.post("/api/robot/emergency-stop").status_code, 200)
        self.assertEqual(self.robot.fsm.state, State.ESTOP)
        self.assertFalse(self.robot.line_follower.active)
        self.assertEqual(self.robot.sent[-1], "v")
        # release must not resume the old line-follow mode, only return IDLE
        rel = self.client.post("/api/robot/emergency-stop/release")
        self.assertEqual(rel.status_code, 200)
        self.assertEqual(self.robot.fsm.state, State.IDLE)
        self.assertEqual(self.robot.sent[-1], "s")

    def test_missing_coordinator_is_503(self):
        client = backend.FlaskApp().app.test_client()
        self.assertEqual(client.get(self.URL).status_code, 503)


if __name__ == "__main__":
    unittest.main()


@unittest.skipIf(backend is None, f"backend dependencies missing: {import_error}")
class ExtraRouteTests(unittest.TestCase):
    def setUp(self):
        self.robot = make_robot()
        self.robot.wall_follower = mock.Mock()
        self.robot.wall_follower.status.return_value = {"active": False, "state": "idle"}
        self.robot.wall_follower.configure.return_value = None
        self.robot.pick_place = mock.Mock(busy=False)
        self.robot.pick_place.status.return_value = {"state": "idle", "success": False}
        self.robot.mega_interface = mock.Mock(mega_connected=False)
        self.robot.sensor_manager = None
        self.server = backend.FlaskApp(
            mega_interface=self.robot.mega_interface,
            sensor_manager=None,
            main_app=self.robot,
        )
        self.client = self.server.app.test_client()

    def test_mode_endpoint(self):
        res = self.client.get('/api/robot/mode')
        self.assertEqual(res.status_code, 200)
        body = res.get_json()
        self.assertTrue(body['success'])
        self.assertIn('fsm_state', body)
        self.assertIn('line_follow', body)

    def test_feeds_all_endpoint_explicit(self):
        res = self.client.get('/api/feeds/all')
        self.assertEqual(res.status_code, 200)
        self.assertEqual(res.get_json(), {})

    def test_sequence_save_list_load_execute_validation(self):
        bad = self.client.post('/api/robot/sequences/save', json={'name': 'x', 'steps': ['bogus; cmd']})
        self.assertEqual(bad.status_code, 400)
        saved = self.client.post('/api/robot/sequences/save', json={'name': 'demo', 'steps': ['f', {'command': 's'}]})
        self.assertEqual(saved.status_code, 200)
        self.assertEqual(saved.get_json()['sequence'], ['f', 's'])
        listed = self.client.get('/api/robot/sequences/list').get_json()
        self.assertIn('demo', listed['sequences'])
        loaded = self.client.get('/api/robot/sequences/load/demo').get_json()
        self.assertEqual(loaded['sequence'], ['f', 's'])

    def test_wall_and_pick_place_routes_exist(self):
        res = self.client.get('/api/robot/wall-follow')
        self.assertEqual(res.status_code, 200)
        res = self.client.get('/api/robot/pick-place/status')
        self.assertEqual(res.status_code, 200)
