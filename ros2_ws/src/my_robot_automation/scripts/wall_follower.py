"""Wall-following controller — keeps the robot at a target distance from a side wall.

Uses the two IR sensors on the chosen side for distance regulation and the front
ultrasonic/ToF pair for corner/door handling. Pure Python (no hardware or ROS
imports) so it can be unit-tested and reused in simulation.
"""

import logging
import time
from typing import Any, Callable, Dict, Optional

logger = logging.getLogger(__name__)


class WallFollower:
    """PID wall follower for a 3-wheel omni robot.

    Sensor keys accepted (flat dict or nested):
      laser_left_front, laser_left_back, laser_right_front, laser_right_back,
      ultra_front_left, ultra_front_right, tf_luna_distance
    Commands emitted are the firmware movement commands:
      f forward, q forward-left, e forward-right, t turn-left, y turn-right, s stop
    """

    def __init__(
        self,
        side: str = "left",
        target_distance_mm: float = 350.0,
        front_stop_mm: float = 260.0,
        lost_distance_mm: float = 1200.0,
        kp: float = 0.35,
        ki: float = 0.04,
        kd: float = 0.06,
        integral_limit: float = 40.0,
        output_limit: float = 100.0,
        deadband: float = 8.0,
        time_fn: Optional[Callable[[], float]] = None,
    ):
        self._time = time_fn or time.monotonic
        self.output_limit = max(1.0, float(output_limit))
        self.integral_limit = max(0.0, float(integral_limit))
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.deadband = max(0.0, float(deadband))
        self.active = False
        self.side = "left"
        self.target_distance_mm = 350.0
        self.front_stop_mm = 260.0
        self.lost_distance_mm = 1200.0
        self.configure(side=side, target_distance_mm=target_distance_mm,
                       front_stop_mm=front_stop_mm, lost_distance_mm=lost_distance_mm)
        self._integral = 0.0
        self._prev_error = 0.0
        self._last_time = self._time()
        self.last_command = "s"
        self.state = "idle"
        self.last_side_mm: Optional[float] = None
        self.last_front_mm: Optional[float] = None

    def configure(self, side: Optional[str] = None,
                  target_distance_mm: Optional[float] = None,
                  front_stop_mm: Optional[float] = None,
                  lost_distance_mm: Optional[float] = None) -> None:
        if side is not None:
            if side not in ("left", "right"):
                raise ValueError("side must be 'left' or 'right'")
            self.side = side
        if target_distance_mm is not None:
            value = float(target_distance_mm)
            if not (60.0 <= value <= 1400.0):
                raise ValueError("target_distance_mm must be between 60 and 1400")
            self.target_distance_mm = value
        if front_stop_mm is not None:
            value = float(front_stop_mm)
            if not (50.0 <= value <= 1500.0):
                raise ValueError("front_stop_mm must be between 50 and 1500")
            self.front_stop_mm = value
        if lost_distance_mm is not None:
            value = float(lost_distance_mm)
            if not (self.target_distance_mm <= value <= 1500.0):
                raise ValueError("lost_distance_mm must be >= target_distance_mm and <= 1500")
            self.lost_distance_mm = value

    def engage(self) -> None:
        self.active = True
        self.reset()

    def disengage(self) -> None:
        self.active = False
        self.last_command = "s"
        self.state = "disabled"

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = 0.0
        self._last_time = self._time()
        self.last_command = "f" if self.active else "s"
        self.state = "tracking" if self.active else "idle"

    @staticmethod
    def _valid_mm(value: Any, default: float) -> float:
        try:
            number = float(value)
        except (TypeError, ValueError):
            return default
        if number != number or number <= 0:
            return default
        return number

    @staticmethod
    def extract(sensors: Dict[str, Any]) -> Dict[str, float]:
        """Normalize flat or nested sensor payloads to flat millimetre values."""
        if not isinstance(sensors, dict):
            return {}
        laser_nested = sensors.get("laser_sensors") if isinstance(sensors.get("laser_sensors"), dict) else {}
        ultra_nested = sensors.get("ultrasonic_sensors") if isinstance(sensors.get("ultrasonic_sensors"), dict) else {}

        def pick(flat_key: str, nested: Dict[str, Any], nested_key: str, default: float) -> float:
            if flat_key in sensors:
                return WallFollower._valid_mm(sensors.get(flat_key), default)
            return WallFollower._valid_mm(nested.get(nested_key), default)

        return {
            "laser_left_front": pick("laser_left_front", laser_nested, "left_front", 1500.0),
            "laser_left_back": pick("laser_left_back", laser_nested, "left_back", 1500.0),
            "laser_right_front": pick("laser_right_front", laser_nested, "right_front", 1500.0),
            "laser_right_back": pick("laser_right_back", laser_nested, "right_back", 1500.0),
            "ultra_front_left": pick("ultra_front_left", ultra_nested, "front_left", 4000.0),
            "ultra_front_right": pick("ultra_front_right", ultra_nested, "front_right", 4000.0),
            "tf_luna_distance": pick("tf_luna_distance", {}, "distance", 4000.0),
        }

    def _pid(self, error: float) -> float:
        now = self._time()
        dt = now - self._last_time
        if dt <= 0 or dt > 1.0:
            dt = 0.05
        self._last_time = now
        self._integral = max(-self.integral_limit,
                             min(self.integral_limit, self._integral + error * dt))
        derivative = (error - self._prev_error) / dt
        self._prev_error = error
        output = self.kp * error + self.ki * self._integral + self.kd * derivative
        return max(-self.output_limit, min(self.output_limit, output))

    def tick(self, sensors: Dict[str, Any]) -> str:
        """Compute and remember the next movement command from a sensor payload."""
        if not self.active:
            self.last_command = "s"
            return "s"

        data = self.extract(sensors)
        if self.side == "left":
            side_mm = min(data["laser_left_front"], data["laser_left_back"])
        else:
            side_mm = min(data["laser_right_front"], data["laser_right_back"])
        front_mm = min(data["ultra_front_left"], data["ultra_front_right"], data["tf_luna_distance"])
        self.last_side_mm = side_mm
        self.last_front_mm = front_mm

        # 1) Corner / dead-end: turn away from the wall we are following.
        if front_mm < self.front_stop_mm:
            self.state = "corner-turn"
            self._integral = 0.0
            self._prev_error = 0.0
            cmd = "y" if self.side == "left" else "t"
            self.last_command = cmd
            return cmd

        # 2) Wall lost: rotate toward the wall side until it is visible again.
        if side_mm >= self.lost_distance_mm:
            self.state = "wall-search"
            self._integral = 0.0
            self._prev_error = 0.0
            cmd = "t" if self.side == "left" else "y"
            self.last_command = cmd
            return cmd

        # 3) Track target distance using side sensors.
        self.state = "tracking"
        error = side_mm - self.target_distance_mm  # + means too far from wall
        output = self._pid(error)
        if abs(output) <= self.deadband:
            cmd = "f"
        elif self.side == "left":
            # Need closer -> steer left; too close -> steer right.
            cmd = ("t" if output > 60 else "q") if output > 0 else ("y" if output < -60 else "e")
        else:
            # Mirror for right-side wall following.
            cmd = ("y" if output > 60 else "e") if output > 0 else ("t" if output < -60 else "q")
        self.last_command = cmd
        return cmd

    def status(self) -> Dict[str, Any]:
        return {
            "active": self.active,
            "side": self.side,
            "state": self.state,
            "target_distance_mm": self.target_distance_mm,
            "side_distance_mm": self.last_side_mm,
            "front_distance_mm": self.last_front_mm,
            "last_command": self.last_command,
        }
