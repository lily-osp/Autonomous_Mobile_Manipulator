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

test('sensor layout uses +X right, +Y forward, clockwise heading', () => {
  const { SENSOR_MOUNTS, localToWorld, worldDirFromBearing, headingToDir } = engine('sensor-layout.ts');
  assert.ok(SENSOR_MOUNTS.laser_left_front.x < 0);
  assert.ok(SENSOR_MOUNTS.laser_right_front.x > 0);
  assert.ok(SENSOR_MOUNTS.ultra_front_left.y > 0);
  assert.deepEqual(headingToDir(0), { x: 0, y: 1 });
  const east = headingToDir(90);
  assert.ok(Math.abs(east.x - 1) < 1e-9 && Math.abs(east.y) < 1e-9);
  const w = localToWorld(1, 0, 0);
  assert.ok(Math.abs(w.x - 1) < 1e-9);
  const left = worldDirFromBearing(-90, 0);
  assert.ok(Math.abs(left.x + 1) < 1e-9 && Math.abs(left.y) < 1e-9);
});

test('collision is circular and segment sweep catches rounded-corner clipping', () => {
  const { collidesAt, segmentCollides } = engine('collision.ts');
  const box = { id: 'b', x: 0, y: 1000, width: 400, depth: 400, height: 200, type: 'box' };
  assert.equal(collidesAt(0, 569, [box], 230), false);
  assert.equal(collidesAt(0, 571, [box], 230), true);
  // Segment chord cuts the rounded-corner exclusion circle while both endpoints are outside.
  const small = { id: 's', x: 0, y: 0, width: 20, depth: 20, height: 20, type: 'box' };
  assert.equal(segmentCollides(30.86, 313.7, 313.7, 30.86, [small], 230), true);
  assert.equal(segmentCollides(-300, 0, -239, 0, [small], 230), true);
  assert.equal(segmentCollides(400, 400, 500, 400, [small], 230), false);
});

test('physics keeps velocity vector within max speed and wheel speed in mm/s', () => {
  const { PhysicsEngine } = engine('physics.ts');
  const p = new PhysicsEngine();
  p.command(500, 500, 0);
  for (let i = 0; i < 100; i++) p.step(0.033);
  const s = p.getState();
  assert.ok(Math.hypot(s.vx, s.vy) <= 500.0001);
  const r = new PhysicsEngine();
  r.setState({ x: 0, y: 0, heading: 0, vx: 0, vy: 0, omega: 90 });
  r.command(0, 0, 90);
  r.step(0.033);
  const speeds = r.getWheelSpeeds();
  for (const v of speeds) assert.ok(v > 300 && v < 400, `wheel speed ${v}`);
});

test('wheel rolling signs match omni geometry and visual spin direction', () => {
  const { PhysicsEngine } = engine('physics.ts');
  // Pure forward: FL wheel (150°) rolls forward (+), FR (30°) rolls backward (-), back (270°) is neutral.
  const fwd = new PhysicsEngine();
  fwd.setState({ x: 0, y: 0, heading: 0, vx: 0, vy: 300, omega: 0 });
  const fw = fwd.getWheelSpeeds();
  assert.ok(fw[0] < -200 && fw[1] > 200 && Math.abs(fw[2]) < 1, `forward speeds ${fw}`);
  // Pure right strafe: both front wheels roll positive, back wheel rolls negative.
  const right = new PhysicsEngine();
  right.setState({ x: 0, y: 0, heading: 0, vx: 300, vy: 0, omega: 0 });
  const rw = right.getWheelSpeeds();
  assert.ok(rw[0] > 100 && rw[1] > 100 && rw[2] < -200, `right speeds ${rw}`);
  // Pure clockwise rotation: all three wheels roll positive (clockwise tangent).
  const rot = new PhysicsEngine();
  rot.setState({ x: 0, y: 0, heading: 0, vx: 0, vy: 0, omega: 90 });
  for (const v of rot.getWheelSpeeds()) assert.ok(v > 300, `rotation speed ${v}`);
});

test('physics heading convention: heading 90 moves toward +X', () => {
  const { PhysicsEngine } = engine('physics.ts');
  const p = new PhysicsEngine();
  p.setState({ x: 0, y: 0, heading: 90, vx: 0, vy: 0, omega: 0 });
  p.command(0, 300, 0);
  for (let i = 0; i < 30; i++) p.step(1 / 30);
  assert.ok(p.getState().x > 50);
  assert.ok(Math.abs(p.getState().y) < 1);
});

test('RRT rejects occupied goals and returns straight collision-free connection', () => {
  const { planRRT } = engine('rrt.ts');
  const blocked = { id: 'b', x: 600, y: 0, width: 20, depth: 20, height: 200, type: 'box' };
  const occupied = planRRT({ x: 0, y: 0 }, { x: 600, y: 0 }, [blocked], { maxIterations: 50 });
  assert.equal(occupied.reached, false);
  assert.equal(occupied.path.length, 0);

  const free = planRRT({ x: 0, y: 0 }, { x: 200, y: 0 }, [], { maxIterations: 20, goalTolerance: 300 });
  assert.equal(free.reached, true);
  assert.deepEqual(free.path[0], { x: 0, y: 0 });
  assert.deepEqual(free.path[free.path.length - 1], { x: 200, y: 0 });
});

test('RRT path stays collision-free after simplification', () => {
  const { planRRT } = engine('rrt.ts');
  const { segmentCollides } = engine('collision.ts');
  const obstacles = [
    { id: 'wall', x: 800, y: 0, width: 100, depth: 1200, height: 200, type: 'box' },
  ];
  const result = planRRT({ x: 0, y: 0 }, { x: 1600, y: 0 }, obstacles, {
    maxIterations: 2000, goalBias: 0.15, stepSize: 150, goalTolerance: 150,
  });
  assert.equal(result.reached, true);
  for (let i = 1; i < result.path.length; i++) {
    const a = result.path[i - 1];
    const b = result.path[i];
    assert.equal(segmentCollides(a.x, a.y, b.x, b.y, obstacles, 230), false);
  }
});

test('mock sensors use sensor mounts, obstacle-only rays and arm TF-Luna', () => {
  const THREE = require('three');
  const { MockSensorGenerator, setNoiseConfig, resetNoiseConfig } = engine('mock-sensors.ts');
  resetNoiseConfig();
  setNoiseConfig({ laserSigma: 0, ultraSigma: 0, lineFlipProb: 0, dropoutProb: 0, headingDriftDegPerSec: 0, ultraCrosstalkInfluence: 0 });
  const wall = new THREE.Mesh(
    new THREE.BoxGeometry(2, 0.2, 0.4),
    new THREE.MeshStandardMaterial({ color: 0x888888 })
  );
  wall.position.set(0, 1.0, 0.2);
  wall.updateMatrixWorld(true);
  const gen = new MockSensorGenerator();
  gen.setObstacleMeshes([wall]);
  const state = { x: 0, y: 0, heading: 0, vx: 0, vy: 0, omega: 0 };
  const data = gen.generate(state, undefined, 1 / 30, { tiltAngle: 90, lifterHeight: 50 });
  // Front face at y=0.9; sensor at y=0.1645, bearing ±30°.
  const expected = (0.9 - 0.1645) / Math.cos(Math.PI / 6) * 1000;
  assert.ok(Math.abs(data.ultra_front_left - expected) < 45, `got ${data.ultra_front_left} expected ~${expected}`);
  assert.ok(Math.abs(data.ultra_front_right - expected) < 45);
  // Arm mount at y=0.187; wall face at y=0.9; horizontal beam -> ~713mm.
  assert.ok(data.tf_luna_distance > 690 && data.tf_luna_distance < 740, `tf ${data.tf_luna_distance}`);
  // Side IR sensors point sideways; wall ahead must not be seen.
  assert.equal(data.laser_left_front, 1500);
  assert.equal(data.laser_right_front, 1500);
  // Off-line baseline (firmware polarity: on-line > 512).
  assert.ok(data.line_center < 512);
  resetNoiseConfig();
});

test('occupancy grid renderer replaces instances and clears cells', () => {
  const THREE = require('three');
  const scene = new THREE.Scene();
  const { createOccupancyGridRenderer } = engine('occupancy-grid.ts');
  const r = createOccupancyGridRenderer(scene);
  r.updateGrid(new Float32Array([1]), 1, 1, -5, -5, 0.1, 0.1);
  const mesh = scene.children.find((c) => c.name === 'occupancy-grid');
  assert.ok(mesh);
  assert.equal(mesh.count, 1);
  const firstOccluded = mesh;
  r.updateGrid(new Float32Array([0]), 1, 1, -5, -5, 0.1, 0.1);
  assert.equal(firstOccluded.count, 0);
  r.updateGrid(new Float32Array([1, 0, 1, 0]), 2, 2, -5, -5, 0.1, 0.1);
  assert.equal(scene.children.filter((c) => c.name === 'occupancy-grid').length, 1);
  r.dispose();
  assert.equal(scene.children.length, 0);
});

test('recording validation rejects malformed frames and stores metadata', () => {
  const { SessionRecorder, validateRecording } = engine('recording.ts');
  const rec = new SessionRecorder(30);
  assert.equal(rec.start('chosen'), 'chosen');
  const sensors = {
    laser_left_front: 100, laser_left_back: 100, laser_right_front: 100, laser_right_back: 100,
    laser_back_left: 100, laser_back_right: 100, ultra_front_left: 100, ultra_front_right: 100,
    line_left: 100, line_center: 100, line_right: 100, tf_luna_distance: 100,
  };
  rec.addFrame({
    position: { x: 10, y: 20, z: 0, roll: 0, pitch: 0, yaw: 0 }, heading: 0, sensors,
    gripperOpen: true, tiltAngle: 45, lifterHeight: 50, connected: true, mode: 'simulation',
  }, sensors);
  const out = rec.stop();
  assert.equal(out.name, 'chosen');
  assert.ok(Date.parse(out.startedAt) > Date.parse('2020-01-01'));
  assert.ok(validateRecording(out));
  assert.equal(validateRecording({ frames: [null] }), null);
});

test('safety regressions: E-stop, hardware-free local sim, firmware line polarity', () => {
  const controls = fs.readFileSync(path.join(srcRoot, 'components/twin-controls.ts'), 'utf8');
  const twin = fs.readFileSync(path.join(srcRoot, 'components/digital-twin.ts'), 'utf8');
  const model = fs.readFileSync(path.join(srcRoot, 'engine/robot-model.ts'), 'utf8');
  assert.ok(controls.includes('emergencyStop()'));
  assert.ok(!/sendMovementCommand\(['"]x['"]\)/.test(controls));
  assert.ok(controls.includes("'no'") && controls.includes("'nc'"));
  assert.ok(!twin.includes('sendContinuousCommand'));
  assert.ok(/line_left: v > threshold|const on = v > threshold/.test(model));
});

test('every preset has a collision-free example path or autopilot scenario', () => {
  const { PRESETS, EXAMPLE_PATHS, scenarioToObstacles } = engine('scenario.ts');
  const { collidesAt, segmentCollides, ARENA_HALF_SIZE } = engine('collision.ts');
  assert.ok(PRESETS.length >= 10);
  for (const preset of PRESETS) {
    const obstacles = scenarioToObstacles(preset.scenario);
    const start = preset.scenario.robotStart;
    assert.equal(collidesAt(start.x, start.y, obstacles, 230), false, `${preset.name} start collides`);
    const paths = EXAMPLE_PATHS.filter((p) => p.scenarioName === preset.name);
    if (preset.scenario.autopilot) {
      assert.ok(['line', 'wall'].includes(preset.scenario.autopilot));
      if (preset.scenario.autopilot === 'line') {
        assert.ok((preset.scenario.lineTrack?.length ?? 0) > 10, 'line course needs tape');
        assert.ok((preset.scenario.lineWidth ?? 0) > 0);
      }
    } else {
      assert.ok(paths.length >= 1, `${preset.name} has no example path`);
    }
    for (const example of paths) {
      assert.ok(example.waypoints.length >= 2, example.name);
      let prev = null;
      example.waypoints.forEach((w, i) => {
        const x = w.x * 1000;
        const y = w.y * 1000;
        assert.ok(Math.abs(x) <= ARENA_HALF_SIZE - 230 && Math.abs(y) <= ARENA_HALF_SIZE - 230,
          `${example.name} wp${i} outside arena`);
        assert.equal(collidesAt(x, y, obstacles, 230), false, `${example.name} wp${i} collides`);
        if (prev) {
          assert.equal(segmentCollides(prev.x * 1000, prev.y * 1000, x, y, obstacles, 230), false,
            `${example.name} segment ${i - 1}->${i} collides`);
        }
        prev = w;
      });
    }
  }
  const freight = EXAMPLE_PATHS.find((p) => p.name === 'Freight Mission');
  assert.ok(freight);
  assert.ok(freight.waypoints.some((w) => w.action === 'pick'));
  assert.ok(freight.waypoints.some((w) => w.action === 'place'));
});

test('line follower PID directions and search behaviour use firmware polarity', () => {
  const { LineFollowerController } = engine('line-follower.ts');
  const ctrl = new LineFollowerController();
  const cmd = ctrl.update({ line_left: 180, line_center: 900, line_right: 180 }, 1 / 30);
  assert.equal(cmd.onLine, true);
  assert.equal(cmd.state, 'tracking');
  assert.ok(Math.abs(cmd.vx) < 30);
  assert.ok(cmd.vy > 150);
  const left = new LineFollowerController().update({ line_left: 900, line_center: 180, line_right: 180 }, 1 / 30);
  assert.ok(left.vx < -50, `expected left strafe, got ${left.vx}`);
  const right = new LineFollowerController().update({ line_left: 180, line_center: 180, line_right: 900 }, 1 / 30);
  assert.ok(right.vx > 50, `expected right strafe, got ${right.vx}`);
  const lost = new LineFollowerController().update({ line_left: 180, line_center: 180, line_right: 180 }, 1 / 30);
  assert.equal(lost.onLine, false);
  assert.ok(lost.omega !== 0);
});

test('wall follower regulates side distance and turns away from front blockage', () => {
  const { TwinWallFollower } = engine('wall-follower.ts');
  const base = {
    laser_left_front: 360, laser_left_back: 360,
    laser_right_front: 360, laser_right_back: 360,
    ultra_front_left: 2000, ultra_front_right: 2000, tf_luna_distance: 2000,
  };
  const ctrl = new TwinWallFollower({ side: 'left', targetDistance: 360 });
  const ok = ctrl.update(base, 1 / 30);
  assert.equal(ok.state, 'tracking');
  assert.ok(Math.abs(ok.vx) < 10);
  const far = ctrl.update({ ...base, laser_left_front: 800, laser_left_back: 800 }, 1 / 30);
  assert.ok(far.vx < -50, `expected strafe left, got ${far.vx}`);
  ctrl.reset();
  const close = ctrl.update({ ...base, laser_left_front: 120, laser_left_back: 120 }, 1 / 30);
  assert.ok(close.vx > 50, `expected strafe away, got ${close.vx}`);
  const corner = ctrl.update({ ...base, ultra_front_left: 180, ultra_front_right: 180 }, 1 / 30);
  assert.equal(corner.state, 'corner');
  assert.ok(corner.omega > 0);
  const mirror = new TwinWallFollower({ side: 'right', targetDistance: 360 });
  const rfar = mirror.update({ ...base, laser_right_front: 800, laser_right_back: 800 }, 1 / 30);
  assert.ok(rfar.vx > 50);
  const rcorner = mirror.update({ ...base, ultra_front_left: 180 }, 1 / 30);
  assert.ok(rcorner.omega < 0);
});

test('playback holds current frame until its timestamp is reached', () => {
  const { PlaybackEngine } = engine('playback.ts');
  const sensors = {
    laser_left_front: 100, laser_left_back: 100, laser_right_front: 100, laser_right_back: 100,
    laser_back_left: 100, laser_back_right: 100, ultra_front_left: 100, ultra_front_right: 100,
    line_left: 100, line_center: 100, line_right: 100, tf_luna_distance: 100,
  };
  const frame = (t) => ({
    t, x: t, y: 0, heading: 0, sensors, gripperOpen: true, tiltAngle: 45, lifterHeight: 50, aiMode: 'simulation',
  });
  const recording = { version: 1, name: 'r', startedAt: new Date().toISOString(), frames: [frame(0), frame(1000)], duration: 1000, sampleRate: 10 };
  const enginePb = new PlaybackEngine();
  enginePb.load(recording);
  globalThis.requestAnimationFrame = () => 1;
  globalThis.cancelAnimationFrame = () => {};
  const seen = [];
  enginePb.play((f) => seen.push([f.t, enginePb.getState()]));
  assert.equal(seen.length, 1);
  assert.deepEqual(seen[0], [0, 'playing']);
  assert.equal(enginePb.getState(), 'playing');
  enginePb.stop();
  // Empty recording validation
  assert.throws(() => new PlaybackEngine().load({ ...recording, frames: [null] }));
});
