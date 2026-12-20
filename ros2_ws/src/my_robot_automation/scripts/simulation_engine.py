import math
import random
import re
import logging
import threading
import time
from typing import List, Dict, Optional, Tuple

import perception

logger = logging.getLogger(__name__)

# Robot frame: +X right, +Y forward. World heading 0 = +Y, clockwise (toward +X) positive.
CMD_VEL = {
    'f': (0, 0.3), 'b': (0, -0.3),
    'q': (-0.21, 0.21), 'e': (0.21, 0.21),
    'z': (-0.21, -0.21), 'x': (0.21, -0.21),
    't': (0, 0), 'y': (0, 0), 's': (0, 0),
}
CMD_OMEGA = {'t': -60, 'y': 60}
COMMANDS = list(CMD_VEL)
STOP_COMMANDS = ('s', 'v', 'wstop')

FIRMWARE_COMMANDS = frozenset(COMMANDS) | frozenset((
    'p', 'v', 'u', 'd', 'o', 'g', 'h', '1', '2', '3', '4', '5', '6', '7', '8', '9', '0',
    'sr', 'se', 'sd', 'spe', 'spd', 'ls', 'no', 'nc', 'nh', 'mu', 'md', 'mc',
))
_SERVO_ANGLE = re.compile(r'(?:ta|ga)([0-9]{1,3})')

SENSOR_GEOMETRY = {
    'laser': {
        'left_front':  {'x': -0.19, 'y': 0.045, 'angle': -90},
        'left_back':   {'x': -0.19, 'y': -0.045, 'angle': -90},
        'right_front': {'x': 0.19, 'y': 0.045, 'angle': 90},
        'right_back':  {'x': 0.19, 'y': -0.045, 'angle': 90},
        'back_left':   {'x': -0.095, 'y': -0.1645, 'angle': -135},
        'back_right':  {'x': 0.095, 'y': -0.1645, 'angle': 135},
    },
    'ultra': {
        'front_left':  {'x': -0.095, 'y': 0.1645, 'angle': -30},
        'front_right': {'x': 0.095, 'y': 0.1645, 'angle': 30},
    },
}

LINE_SENSORS = {'line_left': -0.048, 'line_center': 0.0, 'line_right': 0.048}
LINE_SENSOR_Y = 0.15
LINE_ADC_FLOOR = 200
LINE_ADC_MARK = 900

LASER_MAX_MM = 1500
ULTRA_MAX_MM = 4000
TF_LUNA_MAX_MM = int(perception.TF_LUNA_MAX_RANGE_M * 1000)

ROBOT_RADIUS = 0.23
OBSTACLE_CLEARANCE = 0.35
MAX_STEP_DT = 0.2
TICK_S = 1.0 / 30.0
MAX_OBSTACLES = 1000

DEFAULT_OBSTACLES: List[Dict] = [
    {'x': 0.8, 'y': 0.0, 'w': 0.4, 'h': 0.4},
    {'x': -0.6, 'y': 1.2, 'w': 0.4, 'h': 0.4},
    {'x': 0.5, 'y': 2.5, 'w': 0.4, 'h': 0.4},
    {'x': -0.8, 'y': 3.5, 'w': 0.4, 'h': 0.4},
]

DEFAULT_BOUNDS = {'x_min': -5.0, 'x_max': 5.0, 'y_min': -5.0, 'y_max': 5.0}


def is_valid_command(command) -> bool:
    if not isinstance(command, str):
        return False
    if command in FIRMWARE_COMMANDS:
        return True
    match = _SERVO_ANGLE.fullmatch(command)
    return bool(match) and int(match.group(1)) <= 180


def _is_finite_number(value) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def validate_obstacles(obstacles) -> Optional[List[Dict]]:
    """Return normalized obstacle boxes, or None if the payload is invalid."""
    if not isinstance(obstacles, list) or len(obstacles) > MAX_OBSTACLES:
        return None
    cleaned = []
    for o in obstacles:
        if not isinstance(o, dict) or not all(_is_finite_number(o.get(k)) for k in ('x', 'y', 'w', 'h')):
            return None
        if o['w'] <= 0 or o['h'] <= 0:
            return None
        cleaned.append({k: float(o[k]) for k in ('x', 'y', 'w', 'h')})
    return cleaned


def _wrap180(angle: float) -> float:
    return (angle + 180) % 360 - 180


class SimulationEngine:
    def __init__(self):
        self._lock = threading.RLock()
        self._ticker: Optional[threading.Thread] = None
        self.reset()

    def drive(self, command: str):
        """Latch a motion command until the next stop, as the firmware does."""
        with self._lock:
            if command in STOP_COMMANDS:
                self._active_cmd = 's'
                self.step('s')
            elif command in CMD_VEL:
                self._active_cmd = command
                if self._ticker is None:
                    self._ticker = threading.Thread(target=self._run_ticker, daemon=True, name='sim-ticker')
                    self._ticker.start()

    def _run_ticker(self):
        last = time.monotonic()
        while True:
            time.sleep(TICK_S)
            with self._lock:
                if self._active_cmd == 's':
                    self._ticker = None
                    return
                now = time.monotonic()
                self.step(self._active_cmd, min(now - last, MAX_STEP_DT))
                last = now

    def reset(self, obstacles: Optional[List[Dict]] = None):
        with self._lock:
            self._active_cmd = 's'
            self.x = 0.0
            self.y = -2.0
            self.heading = 0.0
            self._heading_offset = 0.0
            self.vx = 0.0
            self.vy = 0.0
            self.omega = 0.0
            self.total_distance = 0.0
            self.collisions = 0
            self.steps = 0
            self._time = 0.0

            self.navigation_goal: Optional[Tuple[float, float]] = None
            self.goal_reached = False
            self._stuck_counter = 0
            self._last_pos = (0.0, -2.0)
            self._last_cmd = 's'
            self._avoid_timer = 0
            self._advance_timer = 0
            self._avoid_direction = 1

            source = DEFAULT_OBSTACLES if obstacles is None else obstacles
            self.obstacles = [dict(o) for o in source]
            self.bounds = dict(DEFAULT_BOUNDS)

    def set_obstacles(self, obstacles: List[Dict]):
        with self._lock:
            self.obstacles = [dict(o) for o in obstacles]

    def get_obstacles(self) -> List[Dict]:
        with self._lock:
            return [dict(o) for o in self.obstacles]

    def calibrate_heading(self):
        with self._lock:
            self._heading_offset = self.heading
            logger.info(f"sim heading calibrated: {self.heading:.1f}° -> 0°")

    def get_heading(self) -> float:
        with self._lock:
            return _wrap180(self.heading - self._heading_offset)

    def set_position(self, x: float, y: float, heading: float):
        with self._lock:
            self.x = x
            self.y = y
            self.heading = heading % 360

    def navigate_to(self, x: float, y: float):
        with self._lock:
            self.navigation_goal = (float(x), float(y))
            self.goal_reached = False
            self._last_pos = (self.x, self.y)
            self._stuck_counter = 0
            self._avoid_timer = 0
            self._advance_timer = 0
        logger.info(f"nav goal: ({x:.3f}, {y:.3f})")

    def clear_goal(self):
        with self._lock:
            self.navigation_goal = None
            self.goal_reached = False
            self._avoid_timer = 0
            self._advance_timer = 0

    def step(self, command: str, dt: float = TICK_S):
        if not _is_finite_number(dt) or dt <= 0:
            return
        dt = min(dt, MAX_STEP_DT)
        with self._lock:
            self._last_cmd = command
            self.steps += 1
            self._time += dt

            vx, vy = CMD_VEL.get(command, (0, 0))
            omega = CMD_OMEGA.get(command, 0)

            wx, wy = self._local_to_world(vx, vy)
            dx = (wx - self.x) * dt
            dy = (wy - self.y) * dt
            nx = self.x + dx
            ny = self.y + dy

            if self._check_collision(nx, ny):
                self.collisions += 1
            else:
                self.x = nx
                self.y = ny
                self.total_distance += math.hypot(dx, dy)

            self.heading = (self.heading + omega * dt) % 360
            self.vx = vx
            self.vy = vy
            self.omega = omega

            if self.navigation_goal and not self.goal_reached:
                gx, gy = self.navigation_goal
                if math.hypot(gx - self.x, gy - self.y) < 0.3:
                    self.goal_reached = True
                    logger.info(f"goal reached ({self.x:.3f}, {self.y:.3f})")

    def _local_to_world(self, right: float, forward: float) -> Tuple[float, float]:
        h = math.radians(self.heading)
        return (
            self.x + right * math.cos(h) + forward * math.sin(h),
            self.y - right * math.sin(h) + forward * math.cos(h),
        )

    def _check_collision(self, x: float, y: float) -> bool:
        b = self.bounds
        if not (b['x_min'] + ROBOT_RADIUS <= x <= b['x_max'] - ROBOT_RADIUS):
            return True
        if not (b['y_min'] + ROBOT_RADIUS <= y <= b['y_max'] - ROBOT_RADIUS):
            return True
        for o in self.obstacles:
            ow = o.get('w', 0.3) / 2
            oh = o.get('h', 0.3) / 2
            cx = max(o['x'] - ow, min(x, o['x'] + ow))
            cy = max(o['y'] - oh, min(y, o['y'] + oh))
            if math.hypot(x - cx, y - cy) < ROBOT_RADIUS:
                return True
        return False

    def _sensor_obstacles(self) -> List[Dict]:
        """User obstacles plus the four arena boundary walls."""
        return self.obstacles + perception.arena_walls(self.bounds)

    def _range_mm(self, mount: Dict, max_mm: int) -> float:
        ox, oy = self._local_to_world(mount['x'], mount['y'])
        bearing = math.radians(self.heading + mount['angle'])
        return self._raycast(ox, oy, math.sin(bearing), math.cos(bearing), max_mm / 1000.0) * 1000.0

    def _raycast(self, ox: float, oy: float, dx: float, dy: float, max_m: float) -> float:
        """Distance in metres to the nearest obstacle box (slab test), capped at max_m."""
        nearest = max_m
        for o in self._sensor_obstacles():
            enter, leave = 0.0, nearest
            for origin, direction, center, size in (
                (ox, dx, o['x'], o.get('w', 0.3)),
                (oy, dy, o['y'], o.get('h', 0.3)),
            ):
                low, high = center - size / 2, center + size / 2
                if abs(direction) < 1e-9:
                    if not low <= origin <= high:
                        break
                    continue
                t1, t2 = (low - origin) / direction, (high - origin) / direction
                enter = max(enter, min(t1, t2))
                leave = min(leave, max(t1, t2))
                if enter > leave:
                    break
            else:
                nearest = enter
        return nearest

    @staticmethod
    def _noisy_mm(distance: float, sigma: float, max_mm: int) -> int:
        value = distance + random.gauss(0, sigma)
        if not math.isfinite(value):
            return max_mm
        return round(max(0.0, min(float(max_mm), value)))

    def get_lidar_reading(self, tilt_deg: float = perception.DEFAULT_TILT_DEG,
                          lifter_pct: float = perception.DEFAULT_LIFTER_PCT) -> float:
        """Noiseless TF-Luna distance in metres along the arm-mounted beam."""
        with self._lock:
            return perception.tf_luna_range(
                self.x, self.y, self.heading, self._sensor_obstacles(),
                max_range_m=TF_LUNA_MAX_MM / 1000.0,
                tilt_deg=tilt_deg, lifter_pct=lifter_pct)

    def get_perception(self, tilt_deg: float = perception.DEFAULT_TILT_DEG,
                       lifter_pct: float = perception.DEFAULT_LIFTER_PCT) -> Dict:
        with self._lock:
            distance = self.get_lidar_reading(tilt_deg, lifter_pct)
            camera = perception.camera_vision(
                self.x, self.y, self.heading, self._sensor_obstacles(),
                tilt_deg=tilt_deg, lifter_pct=lifter_pct)
        pose = camera['pose']
        return {
            'lidar': {
                'type': 'tf_luna',
                'single_point': True,
                'mount': {
                    'frame': 'gripper_arm',
                    'x': perception.TF_LUNA_OFFSET[0],
                    'y': perception.TF_LUNA_OFFSET[1],
                    'z': perception.TF_LUNA_OFFSET[2],
                    'pivot': {
                        'x': 0.0,
                        'y': perception.GRIPPER_PIVOT_Y,
                        'z': round(perception.GRIPPER_PIVOT_BASE_Z
                                   + pose['lifter_pct'] / 100 * perception.LIFTER_TRAVEL_M, 4),
                    },
                    'tilt_deg': pose['tilt_deg'],
                    'lifter_pct': pose['lifter_pct'],
                },
                'max_range_m': perception.TF_LUNA_MAX_RANGE_M,
                'distance_m': round(distance, 3),
            },
            'camera': camera,
        }

    def get_sensors(self, tilt_deg: float = perception.DEFAULT_TILT_DEG,
                    lifter_pct: float = perception.DEFAULT_LIFTER_PCT) -> Dict:
        with self._lock:
            sensors = {}
            for name, mount in SENSOR_GEOMETRY['laser'].items():
                dist = self._noisy_mm(self._range_mm(mount, LASER_MAX_MM), 15, LASER_MAX_MM)
                if random.random() < 0.02:
                    dist = LASER_MAX_MM
                sensors[f'laser_{name}'] = dist

            for name, mount in SENSOR_GEOMETRY['ultra'].items():
                sensors[f'ultra_{name}'] = self._noisy_mm(
                    self._range_mm(mount, ULTRA_MAX_MM), 30, ULTRA_MAX_MM)

            if min(sensors['ultra_front_left'], sensors['ultra_front_right']) < 200:
                for u in ('ultra_front_left', 'ultra_front_right'):
                    if random.random() < 0.3:
                        sensors[u] = min(ULTRA_MAX_MM, round(sensors[u] + random.uniform(100, 300)))

            for name, offset in LINE_SENSORS.items():
                on_mark = self._point_in_obstacle(*self._local_to_world(offset, LINE_SENSOR_Y))
                base = LINE_ADC_MARK if on_mark else LINE_ADC_FLOOR
                sensors[name] = round(base + random.uniform(-20, 20))

            sensors['imu_heading'] = round(_wrap180(self.get_heading() + random.gauss(0, 2)), 1)
            sensors['imu_pitch'] = round(math.sin(self._time * 0.1) * 3.0, 1)
            sensors['imu_roll'] = round(math.cos(self._time * 0.1) * 5.0, 1)

            tf_range_mm = perception.tf_luna_range(
                self.x, self.y, self.heading, self._sensor_obstacles(),
                max_range_m=TF_LUNA_MAX_MM / 1000.0,
                tilt_deg=tilt_deg, lifter_pct=lifter_pct) * 1000.0
            sensors['tf_luna_distance'] = self._noisy_mm(tf_range_mm, 10, TF_LUNA_MAX_MM)

            return sensors

    def _point_in_obstacle(self, x: float, y: float) -> bool:
        for o in self.obstacles:
            ow = o.get('w', 0.3) / 2
            oh = o.get('h', 0.3) / 2
            if (o['x'] - ow <= x <= o['x'] + ow) and (o['y'] - oh <= y <= o['y'] + oh):
                return True
        return False

    def compute_command(self) -> str:
        with self._lock:
            sensors = self.get_sensors()

            if self.goal_reached or self.navigation_goal is None:
                return 's'

            gx, gy = self.navigation_goal
            dx = gx - self.x
            dy = gy - self.y

            if math.hypot(dx, dy) < 0.3:
                self.goal_reached = True
                return 's'

            heading_error = _wrap180(math.degrees(math.atan2(dx, dy)) - self.heading)

            moved = math.hypot(self.x - self._last_pos[0], self.y - self._last_pos[1])
            self._last_pos = (self.x, self.y)
            self._stuck_counter = self._stuck_counter + 1 if moved < 0.002 and self._last_cmd == 'f' else 0

            min_front = min(
                sensors['ultra_front_left'],
                sensors['ultra_front_right'],
                sensors['tf_luna_distance'],
            )
            blocked = min_front < OBSTACLE_CLEARANCE * 1000 or self._stuck_counter > 5
            turn = 'y' if self._avoid_direction > 0 else 't'

            if self._avoid_timer > 0:
                self._avoid_timer -= 1
                return turn

            if blocked:
                min_left = min(sensors['laser_left_front'], sensors['laser_left_back'])
                min_right = min(sensors['laser_right_front'], sensors['laser_right_back'])
                self._avoid_direction = 1 if min_right >= min_left else -1
                self._avoid_timer = random.randint(15, 30)
                self._advance_timer = 30
                return 'y' if self._avoid_direction > 0 else 't'

            if self._advance_timer > 0:
                self._advance_timer -= 1
                return 'f'

            if abs(heading_error) > 5:
                return 'y' if heading_error > 0 else 't'

            return 'f'

    def get_state(self) -> Dict:
        with self._lock:
            return {
                'x': round(self.x, 3),
                'y': round(self.y, 3),
                'heading': round(self.heading, 1),
                'vx': round(self.vx, 3),
                'vy': round(self.vy, 3),
                'omega': round(self.omega, 1),
                'total_distance': round(self.total_distance, 2),
                'collisions': self.collisions,
                'steps': self.steps,
                'obstacles': [dict(o) for o in self.obstacles],
                'bounds': dict(self.bounds),
                'navigation_goal': self.navigation_goal,
                'goal_reached': self.goal_reached,
            }


_inst: Optional[SimulationEngine] = None
_inst_lock = threading.Lock()


def get_engine() -> SimulationEngine:
    global _inst
    with _inst_lock:
        if _inst is None:
            _inst = SimulationEngine()
        return _inst


def reset_engine(obstacles: Optional[List[Dict]] = None):
    get_engine().reset(obstacles)
