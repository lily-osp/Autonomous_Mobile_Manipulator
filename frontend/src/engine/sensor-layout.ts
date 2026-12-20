// Robot-local mounts in meters; bearings and heading clockwise from +Y.
export interface SensorMount { x: number; y: number; z: number; bearingDeg: number; maxRange: number; maxRangeMm: number; kind: 'ir' | 'ultra' | 'line'; }
const mount = (x: number, y: number, bearingDeg = 0, maxRange = 0, z = 0.12, kind: SensorMount['kind'] = 'ir'): Readonly<SensorMount> =>
  Object.freeze({ x, y, z, bearingDeg, maxRange, maxRangeMm: maxRange, kind });
export const SENSOR_MOUNTS = Object.freeze({
  laser_left_front: mount(-0.190, 0.045, -90, 1500),
  laser_left_back: mount(-0.190, -0.045, -90, 1500),
  laser_right_front: mount(0.190, 0.045, 90, 1500),
  laser_right_back: mount(0.190, -0.045, 90, 1500),
  laser_back_left: mount(-0.095, -0.1645, -135, 1500),
  laser_back_right: mount(0.095, -0.1645, 135, 1500),
  ultra_front_left: mount(-0.095, 0.1645, -30, 4000, 0.1, 'ultra'),
  ultra_front_right: mount(0.095, 0.1645, 30, 4000, 0.1, 'ultra'),
  line_left: mount(-0.048, 0.15, 0, 0, 0.025, 'line'),
  line_center: mount(0, 0.15, 0, 0, 0.025, 'line'),
  line_right: mount(0.048, 0.15, 0, 0, 0.025, 'line'),
});
export function headingToDir(heading: number) {
  const h = heading * Math.PI / 180;
  return { x: Math.sin(h), y: Math.cos(h) };
}
export function localToWorld(lx: number, ly: number, heading: number) {
  const h = heading * Math.PI / 180, c = Math.cos(h), s = Math.sin(h);
  return { x: lx * c + ly * s, y: -lx * s + ly * c };
}
export function worldToLocal(wx: number, wy: number, heading: number) {
  return localToWorld(wx, wy, -heading);
}
export const localDirFromBearing = headingToDir;
export function worldDirFromBearing(bearingDeg: number, heading: number) {
  return headingToDir(heading + bearingDeg);
}

export type SensorName = keyof typeof SENSOR_MOUNTS;

// Gripper assembly pivots around robot-local X; tilt 0 points the arm up (+Z),
// 90 points it forward (+Y), and 145 points it down-forward.
export const GRIPPER_PIVOT = Object.freeze({ x: 0, y: 0.185, baseZ: 0.19, travel: 0.16 });
export function pivotHeight(lifterPct: number) {
  return GRIPPER_PIVOT.baseZ + Math.max(0, Math.min(100, lifterPct)) / 100 * GRIPPER_PIVOT.travel;
}
export interface ArmMount { x: number; y: number; z: number; maxRangeMm: number; }
export interface ArmPose {
  x: number; y: number; z: number;
  forward: { x: number; y: number; z: number };
  right: { x: number; y: number; z: number };
  up: { x: number; y: number; z: number };
}
// Offsets are gripper-assembly local coordinates (metres); the beam/optical axis is local +Z.
export const CAMERA_MOUNT = Object.freeze({
  x: -0.020, y: 0.020, z: 0.002, fovDeg: 60, verticalFovDeg: 46, maxRangeMm: 3000, kind: 'camera',
});
export const TF_LUNA_MOUNT = Object.freeze({
  x: 0.020, y: 0.020, z: 0.002, maxRangeMm: 1500, kind: 'tof',
});
export function armMountPose(
  robot: { x: number; y: number; heading: number },
  mount: { x: number; y: number; z: number },
  tiltAngle: number,
  lifterHeight: number
): ArmPose {
  const rad = Math.PI / 180;
  const s = Math.sin(tiltAngle * rad), c = Math.cos(tiltAngle * rad);
  const offset = localToWorld(
    GRIPPER_PIVOT.x + mount.x,
    GRIPPER_PIVOT.y + mount.y * c + mount.z * s,
    robot.heading
  );
  return {
    x: robot.x + offset.x * 1000,
    y: robot.y + offset.y * 1000,
    z: (pivotHeight(lifterHeight) - mount.y * s + mount.z * c) * 1000,
    forward: { ...localToWorld(0, s, robot.heading), z: c },
    right: { ...localToWorld(1, 0, robot.heading), z: 0 },
    up: { ...localToWorld(0, -c, robot.heading), z: s },
  };
}
