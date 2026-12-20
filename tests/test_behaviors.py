"""Regression tests for wall following, pick-and-place and FSM transitions."""
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "ros2_ws" / "src" / "my_robot_automation" / "scripts"
sys.path.insert(0, str(SCRIPTS))

from wall_follower import WallFollower  # noqa: E402
from pick_place import PickPlaceExecutor  # noqa: E402
from fsm import RobotFSM, State  # noqa: E402


def sensors(left=(350, 350), right=(350, 350), front=(2000, 2000), tf=2000):
    return {
        "laser_left_front": left[0], "laser_left_back": left[1],
        "laser_right_front": right[0], "laser_right_back": right[1],
        "ultra_front_left": front[0], "ultra_front_right": front[1],
        "tf_luna_distance": tf,
    }


class WallFollowerTests(unittest.TestCase):
    def test_disabled_is_stop(self):
        wf = WallFollower()
        self.assertEqual(wf.tick(sensors()), "s")

    def test_left_wall_pid_directions(self):
        wf = WallFollower(side="left", target_distance_mm=350, deadband=0)
        wf.engage()
        # Too far -> steer toward left wall.
        self.assertIn(wf.tick(sensors(left=(800, 800))), ("q", "t"))
        wf.reset()
        # Too close -> steer away from left wall.
        self.assertIn(wf.tick(sensors(left=(120, 120))), ("e", "y"))
        wf.reset()
        # On target -> straight.
        self.assertEqual(wf.tick(sensors(left=(350, 350))), "f")

    def test_right_wall_is_mirrored(self):
        wf = WallFollower(side="right", target_distance_mm=350, deadband=0)
        wf.engage()
        self.assertIn(wf.tick(sensors(right=(800, 800))), ("e", "y"))
        wf.reset()
        self.assertIn(wf.tick(sensors(right=(120, 120))), ("q", "t"))
        wf.reset()
        self.assertEqual(wf.tick(sensors(right=(350, 350))), "f")

    def test_corner_and_wall_lost(self):
        left = WallFollower(side="left", front_stop_mm=260)
        left.engage()
        self.assertEqual(left.tick(sensors(front=(180, 2000), tf=2000)), "y")
        self.assertEqual(left.tick(sensors(left=(1400, 1400))), "t")
        right = WallFollower(side="right", front_stop_mm=260)
        right.engage()
        self.assertEqual(right.tick(sensors(front=(180, 2000), tf=2000)), "t")
        self.assertEqual(right.tick(sensors(right=(1400, 1400))), "y")

    def test_nested_sensor_payload_and_validation(self):
        wf = WallFollower(side="left")
        wf.engage()
        nested = {
            "laser_sensors": {"left_front": 350, "left_back": 350},
            "ultrasonic_sensors": {"front_left": 2000, "front_right": 2000},
        }
        self.assertEqual(wf.tick(nested), "f")
        with self.assertRaises(ValueError):
            wf.configure(side="up")
        with self.assertRaises(ValueError):
            wf.configure(target_distance_mm=10)
        with self.assertRaises(ValueError):
            wf.configure(target_distance_mm=900, lost_distance_mm=500)


class PickPlaceTests(unittest.TestCase):
    def make_executor(self, commands, moves=None, cancel_on_move=False):
        ex = None

        def send(cmd):
            commands.append(cmd)
            return True

        def move_to(x, y, timeout):
            if moves is not None:
                moves.append((x, y, timeout))
            if cancel_on_move and ex is not None:
                ex.cancel()
            return True

        ex = PickPlaceExecutor(send_command=send, move_to=move_to, sleep_fn=lambda s: None,
                               time_fn=lambda: 0.0)
        return ex

    def test_validation_rejects_bad_payloads(self):
        ex = self.make_executor([])
        for bad in ({"pickup": {"x": "nan", "y": 0}}, {"pickup": {"x": 99, "y": 0}},
                    {"options": {"tilt_pick": 180}},
                    {"options": {"lift_seconds": 30}},
                    {"pickup": {"x": True, "y": 0}}):
            with self.assertRaises(ValueError):
                ex.validate(bad)
        result = ex.execute({"pickup": {"x": 99, "y": 0}})
        self.assertFalse(result["success"])

    def test_full_sequence_and_navigation_callbacks(self):
        cmds, moves = [], []
        ex = self.make_executor(cmds, moves)
        result = ex.execute({
            "pickup": {"x": -3.0, "y": -2.4},
            "place": {"x": 3.0, "y": 2.4},
            "options": {"lift_seconds": 0.1, "lower_seconds": 0.1, "settle_seconds": 0.0},
        })
        self.assertTrue(result["success"], result)
        self.assertEqual(moves, [(-3.0, -2.4, 25.0), (3.0, 2.4, 25.0)])
        self.assertEqual(cmds[0], "no")
        self.assertIn("ta145", cmds)
        self.assertIn("nc", cmds)
        self.assertIn("u", cmds)
        self.assertIn("ta90", cmds)
        self.assertIn("d", cmds)
        self.assertEqual(cmds[-2:], ["u", "s"])
        self.assertEqual(result["steps"][-1]["step"], "stop")
        self.assertEqual(ex.status()["state"], "done")
        self.assertTrue(ex.status()["success"])

    def test_command_failure_marks_failed(self):
        ex = PickPlaceExecutor(send_command=lambda cmd: False, sleep_fn=lambda s: None)
        result = ex.execute({"pickup": {"x": 0, "y": 0}, "place": {"x": 1, "y": 0}})
        self.assertFalse(result["success"])
        self.assertEqual(result["error"], "command failed")
        self.assertEqual(ex.status()["state"], "failed")

    def test_cancel_aborts_sequence(self):
        cmds, moves = [], []
        ex = self.make_executor(cmds, moves, cancel_on_move=True)
        result = ex.execute({"pickup": {"x": 0, "y": 0}})
        self.assertFalse(result["success"])
        self.assertIn("cancel", str(result["error"]).lower())
        self.assertFalse(ex.busy)

    def test_navigation_timeout_is_failure(self):
        cmds = []
        ex = PickPlaceExecutor(send_command=lambda c: cmds.append(c) or True,
                               move_to=lambda x, y, t: False, sleep_fn=lambda s: None)
        result = ex.execute({"pickup": {"x": 1, "y": 1}, "place": {"x": 2, "y": 2}})
        self.assertFalse(result["success"])
        self.assertEqual(result["error"], "navigation timeout")


class FsmBehaviorTests(unittest.TestCase):
    def test_estop_release_and_line_loss_transitions_work(self):
        fsm = RobotFSM(State.MANUAL)
        fsm.tick_line_sensors(False, True, False)  # center line -> auto engage
        self.assertEqual(fsm.state, State.LINE_FOLLOW)
        # Wall follow cannot preempt line follow.
        self.assertFalse(fsm.request(State.WALL_FOLLOW, "lower priority"))
        # Losing the line must drop back to previous MANUAL state.
        fsm.tick_line_sensors(False, False, False)
        self.assertEqual(fsm.state, State.MANUAL)
        self.assertTrue(fsm.request(State.ESTOP, "estop"))
        self.assertTrue(fsm.release_estop())
        self.assertEqual(fsm.state, State.MANUAL)

    def test_wall_follow_preempts_lower_states(self):
        fsm = RobotFSM(State.IDLE)
        self.assertTrue(fsm.request(State.WALL_FOLLOW, "test"))
        self.assertEqual(fsm.state, State.WALL_FOLLOW)
        self.assertFalse(fsm.request(State.TASK_SEQ, "task cannot preempt wall"))
        self.assertEqual(fsm.state, State.WALL_FOLLOW)


if __name__ == "__main__":
    unittest.main()
