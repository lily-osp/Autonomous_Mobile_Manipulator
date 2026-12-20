"""Deterministic arm-mounted TF-Luna and camera perception geometry for the simulation.

Robot frame: +X right, +Y forward, +Z up. Headings and bearings are clockwise from +Y.
Obstacle boxes are {x, y, w, h} in metres, where w/h are the X/Y footprint extents
and the optional 'height' is the vertical size.
"""

import math
from typing import Dict, List, Optional, Sequence, Tuple

GRIPPER_PIVOT_Y = 0.185
GRIPPER_PIVOT_BASE_Z = 0.19
LIFTER_TRAVEL_M = 0.16
# Both sensors sit on the tilting gripper arm, beam/optical axis along arm local +Z.
CAMERA_OFFSET = (-0.020, 0.020, 0.002)
TF_LUNA_OFFSET = (0.020, 0.020, 0.002)
TF_LUNA_MAX_RANGE_M = 1.5
CAMERA_FOV_H_DEG = 60.0
CAMERA_FOV_V_DEG = 46.0
CAMERA_MAX_RANGE_M = 3.0
ARENA_WALL_HEIGHT_M = 0.4
ARENA_WALL_THICKNESS_M = 0.1
TILT_MAX_DEG = 145.0
DEFAULT_TILT_DEG = 90.0
DEFAULT_LIFTER_PCT = 50.0
DEFAULT_BOX_SIZE = 0.3

Point = Tuple[float, float]
Vector = Tuple[float, ...]
Box = Tuple[int, float, float, float, float, float]


def _number(value, default: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return default
    try:
        return float(value) if math.isfinite(value) else default
    except OverflowError:
        return default


def _clamp(value, low: float, high: float, default: float) -> float:
    return max(low, min(high, _number(value, default)))


def _require_pose(x, y, heading_deg) -> Tuple[float, float, float]:
    px, py, heading = (_number(v, math.nan) for v in (x, y, heading_deg))
    if math.isnan(px) or math.isnan(py) or math.isnan(heading):
        raise ValueError('pose must contain finite numbers')
    return px, py, heading


def _wrap180(angle: float) -> float:
    return (angle + 180) % 360 - 180


def _to_world(x: float, y: float, heading_deg: float, right: float, forward: float) -> Point:
    h = math.radians(heading_deg)
    return (
        x + right * math.cos(h) + forward * math.sin(h),
        y - right * math.sin(h) + forward * math.cos(h),
    )


def arena_walls(bounds) -> List[Dict]:
    """Four boundary wall boxes whose inner faces sit on the arena bounds."""
    if not isinstance(bounds, dict):
        return []
    values = []
    for key, default in (('x_min', -5.0), ('x_max', 5.0), ('y_min', -5.0), ('y_max', 5.0)):
        value = _number(bounds.get(key), default)
        values.append(value)
    x_min, x_max, y_min, y_max = values
    if x_max <= x_min or y_max <= y_min:
        return []
    t, h = ARENA_WALL_THICKNESS_M, ARENA_WALL_HEIGHT_M
    cx, cy = (x_min + x_max) / 2, (y_min + y_max) / 2
    span_x, span_y = (x_max - x_min) + 2 * t, (y_max - y_min) + 2 * t
    return [
        {'id': 'arena_north', 'x': cx, 'y': y_max + t / 2, 'w': span_x, 'h': t, 'height': h},
        {'id': 'arena_south', 'x': cx, 'y': y_min - t / 2, 'w': span_x, 'h': t, 'height': h},
        {'id': 'arena_east', 'x': x_max + t / 2, 'y': cy, 'w': t, 'h': span_y, 'height': h},
        {'id': 'arena_west', 'x': x_min - t / 2, 'y': cy, 'w': t, 'h': span_y, 'height': h},
    ]


def _boxes(obstacles, origin: Point, max_range: float) -> List[Box]:
    """Valid boxes within range as (index, cx, cy, w, h, height)."""
    boxes = []
    for index, o in enumerate(obstacles or ()):
        if not isinstance(o, dict):
            continue
        cx, cy = _number(o.get('x'), math.nan), _number(o.get('y'), math.nan)
        w = _number(o.get('w', DEFAULT_BOX_SIZE), math.nan)
        h = _number(o.get('h', DEFAULT_BOX_SIZE), math.nan)
        height = _number(o.get('height', DEFAULT_BOX_SIZE), DEFAULT_BOX_SIZE)
        if math.isnan(cx) or math.isnan(cy) or not (w > 0 and h > 0 and height > 0):
            continue
        gap = math.hypot(max(abs(cx - origin[0]) - w / 2, 0), max(abs(cy - origin[1]) - h / 2, 0))
        if gap <= max_range:
            boxes.append((index, cx, cy, w, h, height))
    return boxes


def _ray_box(origin: Vector, direction: Vector, box: Box) -> Optional[float]:
    """3D slab test: entry distance along a unit ray, 0 if inside, None on miss."""
    _, cx, cy, w, h, height = box
    enter, leave = 0.0, math.inf
    bounds = ((cx - w / 2, cx + w / 2), (cy - h / 2, cy + h / 2), (0.0, height))
    for start, step, (low, high) in zip(origin, direction, bounds):
        if abs(step) < 1e-9:
            if not low <= start <= high:
                return None
            continue
        t1, t2 = (low - start) / step, (high - start) / step
        enter = max(enter, min(t1, t2))
        leave = min(leave, max(t1, t2))
        if enter > leave:
            return None
    return enter


def _arm_pose(x, y, heading_deg, offset, tilt_deg, lifter_pct) -> Dict:
    x, y, heading_deg = _require_pose(x, y, heading_deg)
    tilt = _clamp(tilt_deg, 0.0, TILT_MAX_DEG, DEFAULT_TILT_DEG)
    lifter = _clamp(lifter_pct, 0.0, 100.0, DEFAULT_LIFTER_PCT)
    sin_t, cos_t = math.sin(math.radians(tilt)), math.cos(math.radians(tilt))
    off_x, off_y, off_z = offset
    wx, wy = _to_world(x, y, heading_deg, off_x, GRIPPER_PIVOT_Y + off_y * cos_t + off_z * sin_t)
    wz = GRIPPER_PIVOT_BASE_Z + lifter / 100 * LIFTER_TRAVEL_M - off_y * sin_t + off_z * cos_t
    fx, fy = _to_world(0.0, 0.0, heading_deg, 0.0, sin_t)
    return {
        'position': {'x': wx, 'y': wy, 'z': wz},
        'forward': {'x': fx, 'y': fy, 'z': cos_t},
        'tilt_deg': tilt,
        'lifter_pct': lifter,
    }


def tf_luna_range(x, y, heading_deg, obstacles, max_range_m=TF_LUNA_MAX_RANGE_M,
                  tilt_deg=DEFAULT_TILT_DEG, lifter_pct=DEFAULT_LIFTER_PCT) -> float:
    """Noiseless single-point range in metres along the arm beam, or max_range_m on a miss."""
    x, y, heading_deg = _require_pose(x, y, heading_deg)
    max_range = max(0.0, _number(max_range_m, TF_LUNA_MAX_RANGE_M))
    pose = _arm_pose(x, y, heading_deg, TF_LUNA_OFFSET, tilt_deg, lifter_pct)
    origin = tuple(pose['position'][k] for k in ('x', 'y', 'z'))
    direction = tuple(pose['forward'][k] for k in ('x', 'y', 'z'))
    hits = (_ray_box(origin, direction, box)
            for box in _boxes(obstacles, (origin[0], origin[1]), max_range))
    return min([max_range, *(d for d in hits if d is not None)])


def camera_pose(x, y, heading_deg, tilt_deg=DEFAULT_TILT_DEG, lifter_pct=DEFAULT_LIFTER_PCT) -> Dict:
    """Optical centre and view axis; tilt 0 looks up, 90 forward, 145 down-forward."""
    x, y, heading_deg = _require_pose(x, y, heading_deg)
    pose = _arm_pose(x, y, heading_deg, CAMERA_OFFSET, tilt_deg, lifter_pct)
    return {
        **pose,
        'yaw_deg': heading_deg % 360,
        'pitch_deg': 90.0 - pose['tilt_deg'],
    }


def _closest_visible(start: Vector, end: Vector, slopes: Sequence[float]) -> Optional[float]:
    """Range to the nearest in-frustum point of a segment in camera (right, up, depth) axes."""
    delta = tuple(e - s for s, e in zip(start, end))
    low, high = 0.0, 1.0
    for sign in (-1, 1):
        for axis, slope in enumerate(slopes):
            value = slope * start[2] + sign * start[axis]
            rate = slope * delta[2] + sign * delta[axis]
            if rate > 0:
                low = max(low, -value / rate)
            elif rate < 0:
                high = min(high, -value / rate)
            elif value < 0:
                return None
            if low > high:
                return None
    length_sq = sum(d * d for d in delta)
    t = max(low, min(high, -sum(s * d for s, d in zip(start, delta)) / (length_sq or 1.0)))
    point = tuple(s + d * t for s, d in zip(start, delta))
    return math.hypot(*point) if point[2] > 0 else None


def camera_vision(x, y, heading_deg, obstacles, tilt_deg=DEFAULT_TILT_DEG, lifter_pct=DEFAULT_LIFTER_PCT,
                  fov_h_deg=CAMERA_FOV_H_DEG, fov_v_deg=CAMERA_FOV_V_DEG,
                  max_range_m=CAMERA_MAX_RANGE_M) -> Dict:
    """Obstacles inside the tilted camera frustum (no occlusion), as in the frontend.

    distance_m is the 3D range to the nearest visible sample; bearing_deg is the
    obstacle centre seen from the robot centre, relative to the heading.
    """
    x, y, heading_deg = _require_pose(x, y, heading_deg)
    pose = camera_pose(x, y, heading_deg, tilt_deg, lifter_pct)
    slopes = tuple(
        math.tan(math.radians(_clamp(fov, 0.0, 179.0, default)) / 2)
        for fov, default in ((fov_h_deg, CAMERA_FOV_H_DEG), (fov_v_deg, CAMERA_FOV_V_DEG))
    )
    max_range = max(0.0, _number(max_range_m, CAMERA_MAX_RANGE_M))
    cam = tuple(pose['position'][k] for k in ('x', 'y', 'z'))
    look = tuple(pose['forward'][k] for k in ('x', 'y', 'z'))
    tilt = math.radians(pose['tilt_deg'])
    right = (*_to_world(0.0, 0.0, heading_deg, 1.0, 0.0), 0.0)
    up = (*_to_world(0.0, 0.0, heading_deg, 0.0, -math.cos(tilt)), math.sin(tilt))

    def project(px: float, py: float, pz: float) -> Vector:
        offset = (px - cam[0], py - cam[1], pz - cam[2])
        return tuple(sum(o * a for o, a in zip(offset, axis)) for axis in (right, up, look))

    visible = []
    for index, cx, cy, w, h, height in _boxes(obstacles, (cam[0], cam[1]), max_range):
        half_w, half_h = w / 2, h / 2
        near_x = max(cx - half_w, min(cam[0], cx + half_w))
        near_y = max(cy - half_h, min(cam[1], cy + half_h))
        columns = [(cx, cy)] + [
            (px, py)
            for px in (cx - half_w, near_x, cx + half_w)
            for py in (cy - half_h, near_y, cy + half_h)
        ]
        ranges = (_closest_visible(project(px, py, 0.0), project(px, py, height), slopes) for px, py in columns)
        nearest = min((r for r in ranges if r is not None), default=math.inf)
        if nearest > max_range:
            continue
        visible.append({
            'index': index,
            'x': round(cx, 3),
            'y': round(cy, 3),
            'distance_m': round(nearest, 3),
            'bearing_deg': round(_wrap180(math.degrees(math.atan2(cx - x, cy - y)) - heading_deg), 1),
        })

    return {
        'pose': pose,
        'visible_objects': visible,
        'nearest_obstacle_m': min((o['distance_m'] for o in visible), default=None),
        'visible_count': len(visible),
    }
