"""Hardware-free HTTP tests for manual motion leases."""
import pathlib
import sys
import time
import unittest
from unittest.mock import Mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/my_robot_automation/scripts"))
from app import FlaskApp  # noqa: E402

COMMAND = "/api/command"
CONTINUOUS = "/api/robot/command/continuous"
HEARTBEAT = "/api/robot/command/heartbeat"


class FakeMega:
    mega_connected = True

    def __init__(self):
        self.sent = []

    def send_command_to_mega(self, cmd):
        self.sent.append(cmd)
        return True


class MotionLeaseTests(unittest.TestCase):
    def setUp(self):
        self.mega = FakeMega()
        self.server = FlaskApp(mega_interface=self.mega, simulation_mode=False)
        self.addCleanup(self.server._clear_continuous)
        self.client = self.server.app.test_client()

    def post(self, path, command, expected=200, **params):
        response = self.client.post(path, json={"command": command, **params})
        self.assertEqual(response.status_code, expected, response.data)
        return response.get_json()

    def status(self):
        return self.client.get("/api/status").get_json()

    def wait_until(self, predicate, timeout=0.6):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail(f"Timed out with {self.mega.sent} and {self.status()}")
            time.sleep(0.005)

    def test_default_and_fractional_lease(self):
        self.assertEqual(self.post(COMMAND, "t")["lease_ms"], 1000)
        self.assertEqual(self.post(COMMAND, "q", lease_ms=250.5)["lease_ms"], 250.5)
        status = self.status()
        self.assertEqual(status["motion_command"], "q")
        self.assertTrue(0 < status["motion_lease_remaining_ms"] <= 250)
        self.assertEqual(status["deadman_stops"], 0)

    def test_watchdog_stops(self):
        self.post(COMMAND, "f", lease_ms=120)
        self.wait_until(lambda: "s" in self.mega.sent)
        self.assertEqual(self.mega.sent, ["f", "s"])
        status = self.status()
        self.assertIsNone(status["motion_command"])
        self.assertEqual(status["motion_lease_remaining_ms"], 0)
        self.assertEqual(status["deadman_stops"], 1)
        self.assertIsNotNone(self.server._last_deadman_stop)

    def test_heartbeat_extends_original_deadline(self):
        self.post(COMMAND, "b", lease_ms=120)
        original = self.server._motion_deadline
        result = self.post(HEARTBEAT, "b", lease_ms=260)
        self.assertEqual(result, dict(ok=True, command="b", lease_ms=260, expires_in_ms=260))
        self.wait_until(lambda: time.monotonic() > original + 0.03)
        self.assertEqual(self.mega.sent, ["b"])
        self.wait_until(lambda: "s" in self.mega.sent)
        self.assertEqual(self.status()["deadman_stops"], 1)

    def test_heartbeat_cannot_create_switch_or_revive(self):
        self.assertFalse(self.post(HEARTBEAT, "f", 409)["ok"])
        self.post(COMMAND, "f")
        self.assertFalse(self.post(HEARTBEAT, "b", 409)["ok"])
        self.assertEqual(self.status()["motion_command"], "f")
        with self.server._continuous_cond:
            # Force expiry before the watchdog can observe it.
            self.server._motion_deadline = time.monotonic() - 1
            self.assertFalse(self.post(HEARTBEAT, "f", 409)["ok"])
            self.assertIsNone(self.server._motion_cmd)
        self.assertEqual(self.mega.sent, ["f", "s"])
        self.assertEqual(self.status()["deadman_stops"], 1)

    def test_manual_stop_prevents_second_stop(self):
        self.post(COMMAND, "y", lease_ms=100)
        deadline = self.server._motion_deadline
        self.post(COMMAND, "s")
        self.assertIsNone(self.status()["motion_command"])
        self.wait_until(lambda: time.monotonic() > deadline + 0.05)
        self.assertEqual(self.mega.sent, ["y", "s"])
        self.assertEqual(self.status()["deadman_stops"], 0)

    def test_one_shots_do_not_arm(self):
        commands = ["no", "nc", "nh", "ta90", "ga90", "u", "d", "o", "sr"]
        for path in (COMMAND, CONTINUOUS):
            for cmd in commands:
                self.assertNotIn("lease_ms", self.post(path, cmd, lease_ms=100))
                self.assertIsNone(self.status()["motion_command"])
        self.assertEqual(self.mega.sent, commands * 2)

    def test_continuous_repeats_across_renewal_then_stops(self):
        self.post(CONTINUOUS, "x", lease_ms=160)
        original = self.server._motion_deadline
        self.wait_until(lambda: self.mega.sent.count("x") >= 2)
        self.post(HEARTBEAT, "x", lease_ms=300)
        self.wait_until(lambda: time.monotonic() > original)
        count = self.mega.sent.count("x")
        self.wait_until(lambda: self.mega.sent.count("x") > count)
        self.wait_until(lambda: "s" in self.mega.sent)
        self.assertIsNone(self.server._continuous_cmd)
        self.assertEqual(self.status()["deadman_stops"], 1)
        self.assertEqual(self.mega.sent[-1], "s")

    def test_validation(self):
        for path in (COMMAND, CONTINUOUS, HEARTBEAT):
            for value in (True, False, None, "120", [], {}, 99.9, 3001, 10**400,
                          float("nan"), float("inf"), -float("inf")):
                with self.subTest(path=path, value=value):
                    self.assertIn("error", self.post(path, "f", 400, lease_ms=value))
        for cmd in ("s", "v", "o", [], None, 1):
            self.assertIn("error", self.post(HEARTBEAT, cmd, 400))
        self.assertEqual(self.mega.sent, [])

    def test_estop_clears_repeater_and_lease(self):
        self.post(CONTINUOUS, "e", lease_ms=3000)
        self.wait_until(lambda: "e" in self.mega.sent)
        self.assertEqual(self.client.post("/api/robot/emergency-stop").status_code, 200)
        self.assertEqual(self.mega.sent[-1], "v")
        self.assertIsNone(self.server._continuous_cmd)
        self.assertIsNone(self.status()["motion_command"])
        self.post(HEARTBEAT, "e", 409)

    def test_failed_dispatch_never_arms(self):
        self.mega.send_command_to_mega = Mock(return_value=False)
        self.post(COMMAND, "f", 503)
        self.assertIsNone(self.status()["motion_command"])

    def test_timed_stop_clears_lease(self):
        self.post(COMMAND, "z", duration=30)
        self.wait_until(lambda: "s" in self.mega.sent)
        self.assertIsNone(self.status()["motion_command"])
        self.assertEqual(self.status()["deadman_stops"], 0)

    def test_mode_change_cancels_motion(self):
        self.server.main_app = Mock(fsm=None)
        self.server.main_app.set_mode.return_value = {"success": True}
        self.post(CONTINUOUS, "f")
        self.assertEqual(self.client.post("/api/robot/mode", json={"mode": "idle"}).status_code, 200)
        self.assertIsNone(self.server._continuous_cmd)
        self.assertIsNone(self.status()["motion_command"])
        self.assertEqual(self.mega.sent[-1], "s")

    def test_watchdog_survives_stop_exception(self):
        send = self.mega.send_command_to_mega
        self.mega.send_command_to_mega = Mock(side_effect=[True, OSError("offline")])
        with self.assertLogs("app", level="ERROR"):
            self.post(COMMAND, "f", lease_ms=100)
            self.wait_until(lambda: self.status()["deadman_stops"] == 1)
        self.mega.send_command_to_mega = send
        self.post(COMMAND, "b", lease_ms=100)
        self.wait_until(lambda: "s" in self.mega.sent)
        self.assertEqual(self.status()["deadman_stops"], 2)

    def test_old_timer_cannot_stop_replacement(self):
        self.post(COMMAND, "f", duration=100)
        after_timer = time.monotonic() + 0.15
        self.post(COMMAND, "b")
        self.wait_until(lambda: time.monotonic() > after_timer)
        self.assertEqual(self.mega.sent, ["f", "b"])
        self.assertEqual(self.status()["motion_command"], "b")

    def test_continuous_stop_variants(self):
        for cmd in ("", "s", "v"):
            self.post(CONTINUOUS, "t")
            self.post(CONTINUOUS, cmd)
            self.assertEqual(self.mega.sent[-1], cmd or "s")
            self.assertIsNone(self.server._continuous_cmd)
            self.assertIsNone(self.status()["motion_command"])
