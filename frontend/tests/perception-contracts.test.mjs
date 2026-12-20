// Executable contracts for the digital twin engine. Run with `npm test`.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';

const require = createRequire(import.meta.url);
const ts = require('typescript');
const here = path.dirname(fileURLToPath(import.meta.url));
const srcRoot = path.resolve(here, '../src');

// Load TS modules directly with Node's CJS require + TypeScript transpile.
require.extensions['.ts'] = (module, filename) => {
  const source = fs.readFileSync(filename, 'utf8');
  const output = ts.transpileModule(source, {
    compilerOptions: {
      module: ts.ModuleKind.CommonJS,
      target: ts.ScriptTarget.ES2022,
      esModuleInterop: true,
    },
    fileName: filename,
  }).outputText;
  module._compile(output, filename);
};

const engine = (name) => require(path.join(srcRoot, 'engine', name));

const THREE = require('three');
const { cameraPose, cameraVision } = engine('camera-vision.ts');
const { SENSOR_MOUNTS, CAMERA_MOUNT, TF_LUNA_MOUNT, armMountPose } = engine('sensor-layout.ts');
const origin = { x: 0, y: 0, heading: 0 };
const box = (x, y, id = 'box') => ({ id, x, y, width: 200, depth: 100, height: 300, type: 'box' });
const close = (a, b) => assert.ok(Math.abs(a - b) < 1e-6, `${a} != ${b}`);

test('TF-Luna lens and beam sit on the gripper arm next to the camera', () => {
  assert.deepEqual(TF_LUNA_MOUNT, { x: 0.020, y: 0.020, z: 0.002, maxRangeMm: 1500, kind: 'tof' });
  assert.equal(SENSOR_MOUNTS.tf_luna, undefined);
  assert.equal(TF_LUNA_MOUNT.y, CAMERA_MOUNT.y);
  assert.equal(TF_LUNA_MOUNT.z, CAMERA_MOUNT.z);
  const model = engine('robot-model.ts');
  const { group, parts } = model.createRobotModel();
  const tf = group.getObjectByName('tf_luna');
  assert.equal(tf.parent, parts.gripperAssembly);
  const lens = tf.getObjectByName('tf_luna_lens');
  const { createTfLunaRay, updateTfLunaRay } = engine('sensor-viz.ts');
  const ray = createTfLunaRay();
  parts.gripperAssembly.add(ray.group);
  assert.deepEqual(ray.group.position.toArray(), [TF_LUNA_MOUNT.x, TF_LUNA_MOUNT.y, TF_LUNA_MOUNT.z]);
  for (const [tilt, height] of [[90, 50], [0, 0], [145, 100]]) {
    model.updateTiltServo(tilt, parts);
    model.updateLifter(height, parts);
    const expected = armMountPose(origin, TF_LUNA_MOUNT, tilt, height);
    const wp = tf.getWorldPosition(new THREE.Vector3());
    close(wp.x * 1000, expected.x); close(wp.y * 1000, expected.y); close(wp.z * 1000, expected.z);
    const wd = lens.getWorldDirection(new THREE.Vector3());
    close(wd.x, expected.forward.x); close(wd.y, expected.forward.y); close(wd.z, expected.forward.z);
    const rp = ray.group.getWorldPosition(new THREE.Vector3());
    close(rp.x, wp.x); close(rp.y, wp.y); close(rp.z, wp.z);
    updateTfLunaRay(ray, 500);
    const end = ray.hitPoint.getWorldPosition(new THREE.Vector3());
    close(end.x, wp.x + expected.forward.x * 0.5);
    close(end.y, wp.y + expected.forward.y * 0.5);
    close(end.z, wp.z + expected.forward.z * 0.5);
  }
});

test('arm-mounted TF-Luna ray accounts for offset, tilt, lifter, heading and range', () => {
  const { MockSensorGenerator, setNoiseConfig, resetNoiseConfig } = engine('mock-sensors.ts');
  setNoiseConfig({ laserSigma: 0, dropoutProb: 0 });
  try {
    const mock = new MockSensorGenerator();
    const wall = new THREE.Mesh(new THREE.BoxGeometry(.1, .1, .3), new THREE.MeshStandardMaterial());
    wall.position.set(0, .95, .15);
    mock.setObstacleMeshes([wall]);
    const read = (heading, tilt = 90, lift = 50) =>
      mock.generate({ ...origin, heading, vx: 0, vy: 0, omega: 0 }, undefined, .033,
        { tiltAngle: tilt, lifterHeight: lift }).tf_luna_distance;
    // Arm mount at y=0.187, z=0.25; wall face y=0.90 -> 713mm.
    assert.equal(read(0), 713);
    assert.equal(read(90), 1500);
    wall.position.set(.95, 0, .15);
    assert.equal(read(90), 713);
    assert.equal(read(90, 0), 1500);
    assert.equal(read(90, 90, 100), 1500);
    assert.equal(read(90, 90, 0), 713);
    wall.position.set(2.5, 0, .15);
    assert.equal(read(90, 90, 50), 1500);
  } finally {
    resetNoiseConfig();
  }
});

test('camera pivot, arm rotation, heading, travel and model agree', () => {
  const up = cameraPose(origin, 0, 0);
  close(up.y, 205); close(up.z, 192); close(up.look.z, 1);
  const forward = cameraPose(origin, 90, 50);
  close(forward.x, -20); close(forward.y, 187); close(forward.z, 250);
  const east = cameraPose({ ...origin, heading: 90 }, 90, 100);
  close(east.x, 187); close(east.y, 20); close(east.z, 330); close(east.look.x, 1);
  const source = fs.readFileSync(path.join(srcRoot, 'engine/robot-model.ts'), 'utf8');
  for (const name of ['TF_LUNA_MOUNT', 'CAMERA_MOUNT', 'pivotHeight']) assert.ok(source.includes(name));
  const model = engine('robot-model.ts');
  const { parts } = model.createRobotModel();
  const frustum = engine('sensor-labels.ts').createCameraFrustum();
  parts.gripperAssembly.add(frustum);
  close(frustum.position.x, CAMERA_MOUNT.x);
  model.updateLifter(75, parts);
  model.updateTiltServo(145, parts);
  const down = cameraPose(origin, 145, 75);
  const pos = frustum.getWorldPosition(frustum.position.clone());
  const look = frustum.getWorldDirection(pos.clone());
  close(pos.y * 1000, down.y); close(pos.z * 1000, down.z);
  close(look.y, down.look.y); close(look.z, down.look.z);
  assert.ok(look.z < 0 && look.y > 0);
});

test('camera clips full tape segments to vertical and horizontal FOV and 3m range', () => {
  const visible = (track, tilt = 90, lift = 50, heading = 0) =>
    cameraVision({ ...origin, heading }, tilt, lift, [], [], track).lineVisible;
  const ahead = [{ x: 0, y: 300 }, { x: 0, y: 1500 }];
  assert.ok(visible(ahead));
  assert.ok(!visible(ahead, 0) && !visible(ahead, 90, 50, 180));
  assert.ok(visible([{ x: -5000, y: 1100 }, { x: 5000, y: 1100 }]));
  assert.ok(!visible([{ x: 1000, y: 1100 }]));
  assert.ok(!visible([{ x: 0, y: 3500 }]));
  assert.ok(visible([{ x: 0, y: 700 }], 90, 0));
  assert.ok(!visible([{ x: 0, y: 700 }], 90, 100));
  const recovery = cameraVision(origin, 125, 50, [], [], [{ x: -80, y: 500 }]);
  assert.ok(recovery.lineVisible && recovery.lineBearingDeg < 0 && recovery.lineError < 0);
});

test('camera detects obstacle footprints and targets, filters short, rear and distant objects', () => {
  const result = cameraVision(origin, 90, 50, [
    box(0, 1200), box(0, -700), box(0, 4000), { ...box(0, 450), height: 20 },
    box(650, 1200, 'edge'), box(2000, 1200),
  ], [{ ...box(-120, 800, 'goal'), type: 'target' }]);
  assert.deepEqual(result.visibleObjects.map(o => o.id), ['box', 'edge', 'goal']);
  close(result.nearestObstacleMm, 963);
  assert.ok(result.visibleObjects[2].offset < 0);
});

test('camera only overrides blind search, physical tape retains PID priority', () => {
  const { LineFollowerController } = engine('line-follower.ts');
  const follower = new LineFollowerController();
  const sensors = { line_left: 100, line_center: 100, line_right: 100 };
  const camera = cameraVision(origin, 125, 50, [], [], [{ x: 80, y: 500 }]);
  const cmd = follower.update(sensors, .033, camera);
  assert.ok(cmd.vx > 0 && cmd.omega > 0 && cmd.vy > 0);
  sensors.line_left = 800;
  assert.deepEqual(follower.update(sensors, .033, camera), new LineFollowerController().update(sensors, .033));
});

test('wall following uses side IR and the nearest valid TF-Luna or ultrasonic return', () => {
  const { TwinWallFollower } = engine('wall-follower.ts');
  const follower = new TwinWallFollower();
  const sensors = { laser_left_front: 460, laser_left_back: 470, laser_right_front: 900,
    laser_right_back: 910, ultra_front_left: 800, ultra_front_right: 900 };
  const front = follower.update({ ...sensors, tf_luna_distance: 180 }, .033);
  assert.equal(front.sideDistance, 460);
  assert.equal(front.frontDistance, 180);
  assert.equal(front.state, 'corner');
  assert.equal(follower.update(sensors, .033).frontDistance, 800);
  assert.equal(follower.update({ ...sensors, tf_luna_distance: 0 }, .033).frontDistance, 800);
  assert.equal(follower.update({ ...sensors, tf_luna_distance: 950, ultra_front_right: 230 }, .033).frontDistance, 230);
});


test('arena boundary walls render flush with bounds and register on sensors and camera', () => {
  const { ARENA_WALLS, ARENA_HALF_SIZE, ARENA_WALL_HEIGHT } = engine('collision.ts');
  const scene = new THREE.Scene();
  const walls = engine('environment.ts').createEnvironment(scene);
  assert.equal(walls.length, 4);
  const half = ARENA_HALF_SIZE * 0.001, height = ARENA_WALL_HEIGHT * 0.001;
  const bounds = walls.map((mesh) => {
    mesh.updateWorldMatrix(true, true);
    return new THREE.Box3().setFromObject(mesh);
  });
  const north = bounds.find((b) => Math.abs(b.min.y - half) < 1e-6);
  const south = bounds.find((b) => Math.abs(b.max.y + half) < 1e-6);
  const east = bounds.find((b) => Math.abs(b.min.x - half) < 1e-6);
  const west = bounds.find((b) => Math.abs(b.max.x + half) < 1e-6);
  for (const b of [north, south, east, west]) {
    assert.ok(b);
    close(b.min.z, 0); close(b.max.z, height);
  }
  const { MockSensorGenerator, setNoiseConfig, resetNoiseConfig } = engine('mock-sensors.ts');
  setNoiseConfig({ laserSigma: 0, ultraSigma: 0, lineFlipProb: 0, dropoutProb: 0, headingDriftDegPerSec: 0, ultraCrosstalkInfluence: 0 });
  try {
    const mock = new MockSensorGenerator();
    mock.setObstacleMeshes(walls);
    // Left IR housing at x=-4840mm, west inner face at -5000mm.
    const westRead = mock.generate({ x: -4650, y: 0, heading: 0, vx: 0, vy: 0, omega: 0 },
      undefined, .033, { tiltAngle: 90, lifterHeight: 50 });
    assert.equal(westRead.laser_left_front, 160);
    // Arm TF-Luna origin y=4887mm, north inner face at 5000mm.
    const northRead = mock.generate({ x: 0, y: 4700, heading: 0, vx: 0, vy: 0, omega: 0 },
      undefined, .033, { tiltAngle: 90, lifterHeight: 50 });
    assert.equal(northRead.tf_luna_distance, 113);
    const vision = cameraVision({ x: 0, y: 4600, heading: 0 }, 90, 50, [...ARENA_WALLS], [], []);
    assert.ok(vision.visibleObjects.some((o) => o.id === 'arena_north'));
  } finally {
    resetNoiseConfig();
  }
});
