"""Pick-and-place sequence executor for the omni mobile manipulator.

Runs a safe, validated sequence of firmware commands:
  open gripper -> tilt/approach -> close gripper -> lift -> transport -> lower ->
  open gripper -> retract.
Navigation is injected via a `move_to(x, y, timeout)` callback; when absent the
manipulation sequence runs at the current pose (useful for teleop/bench tests).
"""

import logging
import math
import threading
import time
import uuid
from typing import Any, Callable, Dict, List, Optional

logger = logging.getLogger(__name__)

MAX_LIFT_SECONDS = 5.0
MAX_COORD_M = 5.0


class PickPlaceExecutor:
    """Validated pick-and-place state machine."""

    def __init__(
        self,
        send_command: Callable[[str], bool],
        move_to: Optional[Callable[[float, float, float], bool]] = None,
        sleep_fn: Callable[[float], None] = time.sleep,
        time_fn: Callable[[], float] = time.monotonic,
    ):
        self.send_command = send_command
        self.move_to = move_to
        self._sleep = sleep_fn
        self._time = time_fn
        self._lock = threading.Lock()
        self._cancel_event = threading.Event()
        self.busy = False
        self.last_status: Dict[str, Any] = {
            "state": "idle",
            "success": False,
            "task_id": None,
            "steps": [],
            "error": None,
        }

    # ---- validation -------------------------------------------------------
    @staticmethod
    def _point(value: Any, name: str) -> Optional[Dict[str, float]]:
        if value is None:
            return None
        if not isinstance(value, dict):
            raise ValueError(f"{name} must be an object with x/y")
        x, y = value.get("x"), value.get("y")
        if isinstance(x, bool) or isinstance(y, bool):
            raise ValueError(f"{name} coordinates must be numbers")
        try:
            fx, fy = float(x), float(y)
        except (TypeError, ValueError):
            raise ValueError(f"{name} coordinates must be numbers")
        if not (math.isfinite(fx) and math.isfinite(fy)):
            raise ValueError(f"{name} coordinates must be finite")
        if abs(fx) > MAX_COORD_M or abs(fy) > MAX_COORD_M:
            raise ValueError(f"{name} outside +/-{MAX_COORD_M}m workspace")
        return {"x": fx, "y": fy}

    @staticmethod
    def _bounded(value: Any, name: str, default: float, lo: float, hi: float) -> float:
        if value is None:
            return default
        if isinstance(value, bool):
            raise ValueError(f"{name} must be a number")
        try:
            number = float(value)
        except (TypeError, ValueError):
            raise ValueError(f"{name} must be a number")
        if not math.isfinite(number) or not (lo <= number <= hi):
            raise ValueError(f"{name} must be between {lo} and {hi}")
        return number

    def validate(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        if not isinstance(payload, dict):
            raise ValueError("payload must be an object")
        pickup = self._point(payload.get("pickup"), "pickup")
        place = self._point(payload.get("place"), "place")
        options = payload.get("options") or {}
        if not isinstance(options, dict):
            raise ValueError("options must be an object")
        opts = {
            "tilt_pick": self._bounded(options.get("tilt_pick"), "tilt_pick", 145, 0, 145),
            "tilt_carry": self._bounded(options.get("tilt_carry"), "tilt_carry", 90, 0, 145),
            "tilt_place": self._bounded(options.get("tilt_place"), "tilt_place", 145, 0, 145),
            "lift_seconds": self._bounded(options.get("lift_seconds"), "lift_seconds", 0.8, 0.05, MAX_LIFT_SECONDS),
            "lower_seconds": self._bounded(options.get("lower_seconds"), "lower_seconds", 0.8, 0.05, MAX_LIFT_SECONDS),
            "settle_seconds": self._bounded(options.get("settle_seconds"), "settle_seconds", 0.25, 0.0, 5.0),
            "move_timeout": self._bounded(options.get("move_timeout"), "move_timeout", 25.0, 1.0, 120.0),
        }
        return {"pickup": pickup, "place": place, "options": opts}

    # ---- execution --------------------------------------------------------
    def cancel(self) -> None:
        self._cancel_event.set()

    def is_cancelled(self) -> bool:
        return self._cancel_event.is_set()

    def _wait(self, seconds: float) -> None:
        if seconds <= 0:
            return
        if self._cancel_event.is_set():
            raise RuntimeError("cancelled")
        if self._sleep is not time.sleep:
            self._sleep(seconds)
        elif self._cancel_event.wait(seconds):
            raise RuntimeError("cancelled")

    def _emit(self, command: str, steps: List[Dict[str, Any]], label: str) -> bool:
        if self._cancel_event.is_set():
            raise RuntimeError("cancelled")
        ok = bool(self.send_command(command))
        steps.append({"step": label, "command": command, "ok": ok})
        return ok

    def execute(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        task_id = uuid.uuid4().hex[:12]
        started = self._time()
        steps: List[Dict[str, Any]] = []
        try:
            job = self.validate(payload)
        except ValueError as exc:
            return {"success": False, "task_id": task_id, "error": str(exc), "steps": steps,
                    "execution_time": 0.0}

        with self._lock:
            if self.busy:
                return {"success": False, "task_id": task_id, "error": "Pick-place already running",
                        "steps": steps, "execution_time": 0.0}
            self.busy = True
            self._cancel_event.clear()
            self.last_status = {"state": "running", "success": False, "task_id": task_id,
                                "steps": steps, "error": None}

        pickup, place, opts = job["pickup"], job["place"], job["options"]
        warnings: List[str] = []
        try:
            # 1) Prepare at pickup
            self._emit("no", steps, "gripper-open")
            self._emit(f"ta{int(opts['tilt_pick'])}", steps, "tilt-pick")
            self._emit("s", steps, "stop")
            self._wait(opts["settle_seconds"])
            if pickup is not None:
                if self.move_to is not None:
                    if not self.move_to(pickup["x"], pickup["y"], opts["move_timeout"]):
                        warnings.append("pickup navigation timed out")
                else:
                    warnings.append("no navigation callback; picking at current pose")

            # 2) Pick
            self._emit("nc", steps, "gripper-close")
            self._wait(opts["settle_seconds"])
            self._emit("u", steps, "lifter-up")
            self._wait(opts["lift_seconds"])
            self._emit("s", steps, "lifter-stop")
            self._emit(f"ta{int(opts['tilt_carry'])}", steps, "tilt-carry")

            # 3) Transport
            if place is not None:
                if self.move_to is not None:
                    if not self.move_to(place["x"], place["y"], opts["move_timeout"]):
                        warnings.append("place navigation timed out")
                else:
                    warnings.append("no navigation callback; placing at current pose")

            # 4) Place
            self._emit(f"ta{int(opts['tilt_place'])}", steps, "tilt-place")
            self._emit("d", steps, "lifter-down")
            self._wait(opts["lower_seconds"])
            self._emit("s", steps, "lifter-stop")
            self._emit("no", steps, "gripper-open")
            self._wait(opts["settle_seconds"])
            self._emit("u", steps, "retract")
            self._wait(min(opts["lift_seconds"], 0.4))
            self._emit("s", steps, "stop")

            failed = [s for s in steps if not s["ok"]]
            success = not failed and not any("timed out" in w for w in warnings)
            result = {
                "success": success,
                "task_id": task_id,
                "steps": steps,
                "warnings": warnings,
                "error": None if success else ("command failed" if failed else "navigation timeout"),
                "execution_time": round(self._time() - started, 3),
            }
        except Exception as exc:
            if str(exc) == "cancelled":
                logger.info("Pick-place sequence cancelled")
            else:
                logger.exception("Pick-place sequence failed")
            try:
                self.send_command("s")
            except Exception:
                pass
            result = {"success": False, "task_id": task_id, "steps": steps,
                      "warnings": warnings, "error": str(exc),
                      "execution_time": round(self._time() - started, 3)}
        finally:
            with self._lock:
                self.busy = False
                self.last_status = {
                    "state": "done" if result.get("success") else "failed",
                    "success": bool(result.get("success")),
                    "task_id": task_id,
                    "steps": steps,
                    "warnings": warnings,
                    "error": result.get("error"),
                    "execution_time": result.get("execution_time"),
                }
        return result

    def status(self) -> Dict[str, Any]:
        with self._lock:
            return dict(self.last_status)
