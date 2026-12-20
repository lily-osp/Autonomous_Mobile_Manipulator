import type { Obstacle } from '../types/twin';
import type { KinematicState } from './physics';
import type { ScenarioObject } from './scenario';
import { CAMERA_MOUNT as mount, GRIPPER_PIVOT, localToWorld, pivotHeight } from './sensor-layout';

type Pose2D = Pick<KinematicState, 'x' | 'y' | 'heading'>;
type Point = { x: number; y: number };
type Vector = Point & { z: number };
const rad = Math.PI / 180;
const halfWidth = Math.tan(mount.fovDeg * rad / 2);
const halfHeight = Math.tan(mount.verticalFovDeg * rad / 2);

export function cameraPose(robot: Pose2D, tiltAngle: number, lifterHeight: number) {
  const s = Math.sin(tiltAngle * rad), c = Math.cos(tiltAngle * rad);
  const offset = localToWorld(GRIPPER_PIVOT.x + mount.x,
    GRIPPER_PIVOT.y + mount.y * c + mount.z * s, robot.heading);
  return {
    x: robot.x + offset.x * 1000, y: robot.y + offset.y * 1000,
    z: (pivotHeight(lifterHeight) - mount.y * s + mount.z * c) * 1000,
    look: { ...localToWorld(0, s, robot.heading), z: c },
    right: { ...localToWorld(1, 0, robot.heading), z: 0 },
    up: { ...localToWorld(0, -c, robot.heading), z: s },
  };
}

const dot = (a: Vector, b: Vector) => a.x * b.x + a.y * b.y + a.z * b.z;

// Clip the segment against the four frustum planes, then minimize range on the visible interval.
function closestVisible(a: Vector, b: Vector) {
  const d = { x: b.x - a.x, y: b.y - a.y, z: b.z - a.z };
  let lo = 0, hi = 1;
  for (const sign of [-1, 1]) {
    for (const horizontal of [true, false]) {
      const slope = horizontal ? halfWidth : halfHeight;
      const start = slope * a.z + sign * (horizontal ? a.x : a.y);
      const delta = slope * d.z + sign * (horizontal ? d.x : d.y);
      if (delta > 0) lo = Math.max(lo, -start / delta);
      else if (delta < 0) hi = Math.min(hi, -start / delta);
      else if (start < 0) return null;
      if (lo > hi) return null;
    }
  }
  const t = Math.max(lo, Math.min(hi, -dot(a, d) / (dot(d, d) || 1)));
  const x = a.x + d.x * t, y = a.y + d.y * t, z = a.z + d.z * t;
  const distanceMm = Math.hypot(x, y, z);
  return z > 0 && distanceMm <= mount.maxRangeMm ? { distanceMm, t } : null;
}

interface VisibleObject {
  id: string;
  distanceMm: number;
  bearingDeg: number;
  offset: number;
}

export function cameraVision(robot: Pose2D, tiltAngle: number, lifterHeight: number,
  obstacles: readonly Obstacle[], targets: readonly ScenarioObject[] = [], lineTrack: readonly Point[] = []) {
  const cam = cameraPose(robot, tiltAngle, lifterHeight);
  function project(x: number, y: number, z: number) {
    const v = { x: x - cam.x, y: y - cam.y, z: z - cam.z };
    return { x: dot(v, cam.right), y: dot(v, cam.up), z: dot(v, cam.look) };
  }
  function bearing(x: number, y: number) {
    return ((Math.atan2(x - robot.x, y - robot.y) / rad - robot.heading + 540) % 360 + 360) % 360 - 180;
  }

  const visibleObjects: VisibleObject[] = [];
  let nearestObstacleMm: number | null = null;
  function detect(obj: Obstacle | ScenarioObject, cylinder: boolean, obstacle: boolean) {
    const rx = obj.width / 2, ry = obj.depth / 2;
    const dx = cam.x - obj.x, dy = cam.y - obj.y;
    let best = Infinity;
    function column(x: number, y: number) {
      const hit = closestVisible(project(x, y, 0), project(x, y, obj.height));
      if (hit) best = Math.min(best, hit.distanceMm);
    }
    column(obj.x, obj.y);
    if (cylinder) {
      const scale = Math.min(1, rx / (Math.hypot(dx, dy) || 1));
      column(obj.x + dx * scale, obj.y + dy * scale);
      for (let i = 0; i < 12; i++) {
        const angle = i * Math.PI / 6;
        column(obj.x + rx * Math.cos(angle), obj.y + rx * Math.sin(angle));
      }
    } else {
      const nx = Math.max(-rx, Math.min(rx, dx)), ny = Math.max(-ry, Math.min(ry, dy));
      for (const x of [-rx, nx, rx]) for (const y of [-ry, ny, ry]) column(obj.x + x, obj.y + y);
    }
    if (!Number.isFinite(best)) return;
    const center = project(obj.x, obj.y, obj.height / 2);
    visibleObjects.push({ id: obj.id, distanceMm: best, bearingDeg: bearing(obj.x, obj.y),
      offset: center.x / (Math.max(1, center.z) * halfWidth) });
    if (obstacle) nearestObstacleMm = Math.min(nearestObstacleMm ?? Infinity, best);
  }
  for (const obj of obstacles) detect(obj, obj.type === 'cylinder', true);
  for (const obj of targets) if (obj.type === 'target') detect(obj, obj.obstacleType === 'cylinder', false);

  let lineDistanceMm: number | null = null, lineBearingDeg = 0;
  for (let i = 0; i < lineTrack.length; i++) {
    const a = lineTrack[Math.max(0, i - 1)], b = lineTrack[i];
    const hit = closestVisible(project(a.x, a.y, 0), project(b.x, b.y, 0));
    if (!hit || hit.distanceMm >= (lineDistanceMm ?? Infinity)) continue;
    lineDistanceMm = hit.distanceMm;
    lineBearingDeg = bearing(a.x + (b.x - a.x) * hit.t, a.y + (b.y - a.y) * hit.t);
  }
  return { visibleObjects, nearestObstacleMm, lineVisible: lineDistanceMm !== null,
    lineBearingDeg, lineDistanceMm, lineError: Math.max(-1, Math.min(1, lineBearingDeg / (mount.fovDeg / 2))) };
}
