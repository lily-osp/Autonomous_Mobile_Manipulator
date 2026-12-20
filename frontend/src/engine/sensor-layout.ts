// Robot-local mounts in meters; bearings and heading clockwise from +Y.
export interface SensorMount { x: number; y: number; z: number; bearingDeg: number; maxRange: number; maxRangeMm: number; kind: 'ir' | 'ultra' | 'line' | 'tof'; }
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
  tf_luna: mount(0, 0.28, 0, 1500, 0.13, 'tof'),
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

export const GRIPPER_PIVOT = Object.freeze({ x: 0, y: 0.185, baseZ: 0.19, travel: 0.16 });
export function pivotHeight(lifterPct: number) {
  return GRIPPER_PIVOT.baseZ + Math.max(0, Math.min(100, lifterPct)) / 100 * GRIPPER_PIVOT.travel;
}
// Optical centre relative to the pivot before Rx(-tilt).
export const CAMERA_MOUNT = Object.freeze({
  x: -0.020, y: 0.020, z: 0.002, fovDeg: 60, verticalFovDeg: 46, maxRangeMm: 3000, kind: 'camera',
});
