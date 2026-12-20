// Digital Twin — main 3D scene controller

import * as THREE from 'three';
import { createScene, type TwinScene } from '../engine/scene';
import { createRobotModel, updateGripper, updateTiltServo, updateLifter, updateLineSensors, updateWheelRotation } from '../engine/robot-model';
import { createEnvironment } from '../engine/environment';
import { cameraVision } from '../engine/camera-vision';
import { segmentCollides, ARENA_WALLS } from '../engine/collision';
import { createLaserArcs, createUltrasonicCones, createTfLunaRay, updateSensorArcs, updateTfLunaRay, addLaserArcsToScene, addUltrasonicConesToScene, type SensorArcMesh } from '../engine/sensor-viz';
import { createPathLine, createReplayMarker } from '../engine/waypoint-viz';
import { createCameraFrustum, createSensorLabel, updateSensorLabel, disposeSensorLabel } from '../engine/sensor-labels';
import { scenarioToObstacles, PRESETS, type Scenario, type ScenarioObject } from '../engine/scenario';
import { SessionRecorder, saveRecording, type Recording } from '../engine/recording';
import { PlaybackEngine, type PlaybackProgress } from '../engine/playback';
import { onTwinStateChange, getTwinState, updateTwinState } from '../state/twin-state';
import { fetchRobotPosition, fetchSensors, fetchPath, syncSimObstacles, fetchSimObstacles, sendNavigationGoal } from '../api';
import { processArduinoMega, type VffResult } from '../engine/arduino-mega';
import type { RobotModelParts, Obstacle } from '../types/twin';
import { PhysicsEngine } from '../engine/physics';
import { planRRT, type RRTResult, type Point, type RRTNode } from '../engine/rrt';
import { WorldState } from '../state/world-state';
import { createOccupancyGridRenderer, type OccupancyGridRenderer } from '../engine/occupancy-grid';
import { MockSensorGenerator, type MockSensorData } from '../engine/mock-sensors';
import { SENSOR_MOUNTS, TF_LUNA_MOUNT, type SensorName } from '../engine/sensor-layout';
import { LineFollowerController } from '../engine/line-follower';
import { TwinWallFollower } from '../engine/wall-follower';

let scene: TwinScene | null = null;
let robotGroup: THREE.Group | null = null;
let robotParts: RobotModelParts | null = null;
let laserArcs: Map<string, SensorArcMesh> | null = null;
let ultraCones: Map<string, SensorArcMesh> | null = null;
let tfLuna: { group: THREE.Group; line: THREE.Line; hitPoint: THREE.Mesh } | null = null;
let unsubscribe: (() => void) | null = null;
let containerEl: HTMLElement | null = null;
let manualTilt: number | undefined;

function restoreManualTilt() {
  if (manualTilt !== undefined && getTwinState().tiltAngle === 125) updateTwinState({ tiltAngle: manualTilt });
  manualTilt = undefined;
}

function clearPerception() {
  updateTwinState({ perception: undefined });
}

function showPerception(enabled: boolean) {
  if (cameraFrustum) cameraFrustum.visible = enabled;
}

let cameraFrustum: THREE.Group | null = null;
let sensorLabels: Map<string, THREE.Sprite> | null = null;
let currentPathGroup: THREE.Group | null = null;
let replayMarker: THREE.Group | null = null;
let simMode: 'real' | 'simulation' = 'real';
let simInterval: ReturnType<typeof setInterval> | null = null;
let realPollInterval: ReturnType<typeof setInterval> | null = null;
let pollInFlight = false;
let recorder: SessionRecorder | null = null;
let playback: PlaybackEngine | null = null;
let playbackActive = false;
let occGrid: OccupancyGridRenderer | null = null;
let lastGridVersion = -1;
let gridVisible = false;
let mockSensors: MockSensorGenerator | null = null;
let clickAbort: AbortController | null = null;
let targetMarker: THREE.Mesh | null = null;
let targetMarkerTimer: ReturnType<typeof setTimeout> | null = null;
let simGeneration = 0;
let lastSimTick = 0;

// ── Obstacles ──
let baseObstacles: Obstacle[] = [];
let mapObstacles: Obstacle[] = [];
let obstacleMeshes: THREE.Mesh[] = [];
let arenaWallMeshes: THREE.Mesh[] = [];
let followCamera = true;
let labelsVisible = false;
const lastFollowTarget = { x: 0, y: 0 };
let lineGroup: THREE.Group | null = null;
let lineMeshes: THREE.Mesh[] = [];
let autoMode: 'none' | 'line' | 'wall' = 'none';
let autoStatus: { mode: 'none' | 'line' | 'wall'; state: string; detail: string } = { mode: 'none', state: 'idle', detail: '' };
const lineController = new LineFollowerController();
const wallController = new TwinWallFollower({ side: 'left', targetDistance: 360 });


// ── RRT* state ──
let rrtObstacles: Obstacle[] = [];
let rrtResult: RRTResult | null = null;
let rrtPathMesh: THREE.Line | null = null;
let rrtTreeGroup: THREE.Group | null = null;

export function initDigitalTwin(container: HTMLElement) {
  containerEl = container;

  scene = createScene(container);

  const model = createRobotModel();
  robotGroup = model.group;
  robotParts = model.parts;
  scene.scene.add(robotGroup);

  arenaWallMeshes = createEnvironment(scene.scene);

  occGrid = createOccupancyGridRenderer(scene.scene);
  occGrid.setVisible(false);
  WorldState.subscribe('digital-twin', (state) => {
    if (!occGrid || !gridVisible) return;
    if (state.gridVersion === lastGridVersion) return;
    lastGridVersion = state.gridVersion;
    occGrid.updateGrid(
      state.occupancyGrid,
      state.gridWidth,
      state.gridHeight,
      state.gridOriginX,
      state.gridOriginY,
      state.gridResolutionX,
      state.gridResolutionY
    );
  });

  laserArcs = createLaserArcs();
  ultraCones = createUltrasonicCones();
  tfLuna = createTfLunaRay();

  addLaserArcsToScene(laserArcs, robotGroup);
  addUltrasonicConesToScene(ultraCones, robotGroup);
  robotParts.gripperAssembly.add(tfLuna.group);

  cameraFrustum = createCameraFrustum();
  cameraFrustum.visible = false;
  robotParts.gripperAssembly.add(cameraFrustum);

  sensorLabels = new Map();
  (Object.keys(SENSOR_MOUNTS) as SensorName[]).forEach((key) => {
    const mount = SENSOR_MOUNTS[key];
    if (mount.kind === 'line') return;
    const z = mount.kind === 'ultra' ? 0.20 : 0.22;
    const label = createSensorLabel('---', new THREE.Vector3(mount.x, mount.y, z));
    label.visible = labelsVisible;
    sensorLabels!.set(key, label);
    robotGroup!.add(label);
  });
  const tfLabel = createSensorLabel('---', new THREE.Vector3(
    TF_LUNA_MOUNT.x, TF_LUNA_MOUNT.y + 0.035, TF_LUNA_MOUNT.z + 0.020
  ));
  tfLabel.visible = labelsVisible;
  sensorLabels.set('tf_luna', tfLabel);
  robotParts.gripperAssembly.add(tfLabel);

  setupClickToMove(scene);

  recorder = new SessionRecorder(30);
  playback = new PlaybackEngine();

  // Subscribe to state changes — update 3D model
  unsubscribe = onTwinStateChange((state) => {
    if (!robotGroup || !robotParts) return;

    robotGroup.position.set(
      state.position.x * 0.001,
      state.position.y * 0.001,
      0
    );

    if (followCamera && scene) {
      const rx = robotGroup.position.x;
      const ry = robotGroup.position.y;
      const dx = rx - lastFollowTarget.x;
      const dy = ry - lastFollowTarget.y;
      if (Math.abs(dx) > 1e-5 || Math.abs(dy) > 1e-5) {
        scene.camera.position.x += dx;
        scene.camera.position.y += dy;
        scene.controls.target.x += dx;
        scene.controls.target.y += dy;
        lastFollowTarget.x = rx;
        lastFollowTarget.y = ry;
        scene.controls.update();
      }
    }

    // Positive heading is clockwise from +Y, i.e. negative Z rotation.
    robotGroup.rotation.z = -(state.heading * Math.PI) / 180;

    updateGripper(state.gripperOpen, robotParts);
    updateTiltServo(state.tiltAngle, robotParts);
    updateLifter(state.lifterHeight, robotParts);

    updateLineSensors(
      {
        line_left: state.sensors.line_left,
        line_center: state.sensors.line_center,
        line_right: state.sensors.line_right,
      },
      robotParts
    );

    if (laserArcs) {
      updateSensorArcs(
        {
          laser_left_front: state.sensors.laser_left_front,
          laser_left_back: state.sensors.laser_left_back,
          laser_right_front: state.sensors.laser_right_front,
          laser_right_back: state.sensors.laser_right_back,
          laser_back_left: state.sensors.laser_back_left,
          laser_back_right: state.sensors.laser_back_right,
        },
        laserArcs,
        1500
      );
    }

    if (ultraCones) {
      updateSensorArcs(
        {
          ultra_front_left: state.sensors.ultra_front_left,
          ultra_front_right: state.sensors.ultra_front_right,
        },
        ultraCones,
        4000
      );
    }

    if (tfLuna) {
      updateTfLunaRay(tfLuna, state.sensors.tf_luna_distance);
    }

    if (sensorLabels) {
      const allSensors: Record<string, number> = {
        tf_luna: state.sensors.tf_luna_distance,
        laser_left_front: state.sensors.laser_left_front,
        laser_left_back: state.sensors.laser_left_back,
        laser_right_front: state.sensors.laser_right_front,
        laser_right_back: state.sensors.laser_right_back,
        laser_back_left: state.sensors.laser_back_left,
        laser_back_right: state.sensors.laser_back_right,
        ultra_front_left: state.sensors.ultra_front_left,
        ultra_front_right: state.sensors.ultra_front_right,
      };
      Object.entries(allSensors).forEach(([key, dist]) => {
        const label = sensorLabels!.get(key);
        if (label) {
          const maxRange = key.startsWith('ultra') ? 4000 : 1500;
          updateSensorLabel(label, dist, maxRange);
        }
      });
    }

    showPerception(!!state.perception && (labelsVisible || state.mode === 'ai'));

    if (simMode === 'real') {
      updateWheelRotation(0, robotParts);
    }
  });

  // Auto-start simulation so the twin is immediately drivable.
  startSimulation('Empty Room');
}

export function destroyDigitalTwin() {
  simGeneration++;

  if (simInterval) {
    clearInterval(simInterval);
    simInterval = null;
  }
  stopRealPolling();
  physicsEngine.stop();
  followActive = false;
  followWaypoints = [];
  followIndex = 0;
  stuckFrameCount = 0;

  if (recorder?.isRecording()) {
    recorder.stop();
  }
  playback?.stop();
  playbackActive = false;
  playback = null;
  recorder = null;

  if (unsubscribe) {
    unsubscribe();
    unsubscribe = null;
  }
  WorldState.unsubscribe('digital-twin');

  occGrid?.dispose();
  occGrid = null;
  gridVisible = false;
  lastGridVersion = -1;

  if (targetMarkerTimer) {
    clearTimeout(targetMarkerTimer);
    targetMarkerTimer = null;
  }
  if (targetMarker && scene) {
    scene.scene.remove(targetMarker);
    targetMarker.geometry.dispose();
    (targetMarker.material as THREE.Material).dispose();
  }
  targetMarker = null;

  clickAbort?.abort();
  clickAbort = null;

  if (sensorLabels) {
    sensorLabels.forEach((label) => disposeSensorLabel(label));
    sensorLabels = null;
  }

  clearRRTVisualization();
  clearLineTrack();
  clearObstacleMeshes();
  arenaWallMeshes = [];
  restoreManualTilt();
  autoMode = 'none';
  autoStatus = { mode: 'none', state: 'idle', detail: '' };
  baseObstacles = [];
  mapObstacles = [];
  rrtObstacles = [];

  currentPathGroup = null;
  replayMarker = null;
  cameraFrustum = null;
  tfLuna = null;
  laserArcs = null;
  ultraCones = null;
  mockSensors = null;
  robotGroup = null;
  robotParts = null;
  containerEl = null;
  followCamera = true;
  labelsVisible = false;
  lastFollowTarget.x = 0;
  lastFollowTarget.y = 0;
  simMode = 'real';
  physicsEngine = new PhysicsEngine();

  if (scene) {
    scene.dispose();
    scene = null;
  }
  updateTwinState({ mode: 'idle', connected: false, perception: undefined });
}

// --- Polling ---

function startRealPolling() {
  stopRealPolling();
  refreshTwinData();
  realPollInterval = setInterval(() => {
    if (simMode === 'real' && !pollInFlight) {
      refreshTwinData();
    }
  }, 200);
}

function stopRealPolling() {
  if (realPollInterval) {
    clearInterval(realPollInterval);
    realPollInterval = null;
  }
}

export function refreshTwinData(): Promise<void> {
  const pos = fetchRobotPosition().then((pos) => {
    if (!pos.success || simMode !== 'real') return;
    // Backend position is metres; twin state is millimetres.
    const mmPos = {
      x: pos.position.x * 1000,
      y: pos.position.y * 1000,
      z: pos.position.z * 1000,
      roll: pos.orientation.roll,
      pitch: pos.orientation.pitch,
      yaw: pos.orientation.yaw,
    };
    updateTwinState({
      position: mmPos,
      heading: pos.orientation.yaw,
      connected: true,
    });
    WorldState.update('real', {
      robotPosition: { x: mmPos.x, y: mmPos.y, heading: mmPos.yaw },
      robotPosition3D: mmPos,
    });
  }).catch(() => {});

  const sen = fetchSensors().then((sensors) => {
    if (simMode !== 'real') return;
    const readings = {
      laser_left_front: sensors.laser_left_front,
      laser_left_back: sensors.laser_left_back,
      laser_right_front: sensors.laser_right_front,
      laser_right_back: sensors.laser_right_back,
      laser_back_left: sensors.laser_back_left,
      laser_back_right: sensors.laser_back_right,
      ultra_front_left: sensors.ultra_front_left,
      ultra_front_right: sensors.ultra_front_right,
      line_left: sensors.line_left,
      line_center: sensors.line_center,
      line_right: sensors.line_right,
      tf_luna_distance: sensors.tf_luna_distance,
    };
    updateTwinState({ sensors: readings });
    WorldState.update('real', { sensors: readings });
  }).catch(() => {});

  pollInFlight = true;
  return Promise.allSettled([pos, sen]).then(() => {
    pollInFlight = false;
  });
}

export async function loadWaypointPath(pathId: number) {
  if (!scene) return;

  clearWaypointPath();

  try {
    const data = await fetchPath(pathId);
    if (!scene) return;
    if (data.waypoints && data.waypoints.length > 0) {
      const waypoints = data.waypoints.map((wp) => ({
        x: wp.x,
        y: wp.y,
        z: 0,
        heading: wp.heading,
        order: wp.order,
        actions: wp.actions as Record<string, unknown> | undefined,
      }));

      currentPathGroup = createPathLine(waypoints);
      scene.scene.add(currentPathGroup);
    }
  } catch {
    // Path not loaded
  }
}

export function clearWaypointPath() {
  if (scene && currentPathGroup) {
    scene.scene.remove(currentPathGroup);
    currentPathGroup = null;
  }
}

/** Render a built-in example path (waypoints in metres). */
export function loadLocalWaypointPath(waypoints: Array<{ x: number; y: number; heading?: number }>) {
  if (!scene || waypoints.length === 0) return;
  clearWaypointPath();
  const wps = waypoints.map((w, i) => ({
    x: w.x, y: w.y, z: 0,
    heading: w.heading ?? 0,
    order: i,
  }));
  currentPathGroup = createPathLine(wps);
  scene.scene.add(currentPathGroup);
}

/** Follow a built-in example path (waypoints in metres) in local simulation. */
export function startLocalPathFollowing(
  waypoints: Array<{ x: number; y: number; action?: string }>
): boolean {
  if (simMode !== 'simulation' || waypoints.length < 2) return false;
  followWaypoints = waypoints.map((w) => ({
    x: w.x * 1000,
    y: w.y * 1000,
    action: w.action === 'pick' || w.action === 'place' ? w.action : undefined,
  }));
  followIndex = 0;
  followActive = true;
  stuckFrameCount = 0;
  lastFollowPos = { x: simPos.x, y: simPos.y };
  clearRRTVisualization();
  return true;
}

export function showReplayMarker(x: number, y: number, heading: number) {
  if (!scene) return;

  if (replayMarker) {
    scene.scene.remove(replayMarker);
  }

  replayMarker = createReplayMarker({ x, y }, heading);
  scene.scene.add(replayMarker);
}

export function hideReplayMarker() {
  if (scene && replayMarker) {
    scene.scene.remove(replayMarker);
    replayMarker = null;
  }
}

// --- Click-to-move ---

function setupClickToMove(twinScene: TwinScene) {
  const raycaster = new THREE.Raycaster();
  const mouse = new THREE.Vector2();
  const groundPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
  clickAbort = new AbortController();
  const opts = { signal: clickAbort.signal };
  const canvas = twinScene.renderer.domElement;
  let downX = 0;
  let downY = 0;
  let downButton = -1;

  canvas.addEventListener('pointerdown', (event) => {
    downX = event.clientX;
    downY = event.clientY;
    downButton = event.button;
  }, opts);

  canvas.addEventListener('click', (event) => {
    if (event.button !== 0 || downButton !== 0) return;
    if (Math.hypot(event.clientX - downX, event.clientY - downY) > 5) return;

    const rect = canvas.getBoundingClientRect();
    mouse.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
    mouse.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;

    raycaster.setFromCamera(mouse, twinScene.camera);
    const intersection = new THREE.Vector3();
    raycaster.ray.intersectPlane(groundPlane, intersection);
    if (!intersection) return;

    showTargetMarker(intersection.x, intersection.y);

    if (simMode === 'simulation') {
      planAndFollow(intersection.x * 1000, intersection.y * 1000);
    } else {
      sendNavigationGoal(intersection.x, intersection.y).catch(() => {});
    }
  }, opts);

  canvas.addEventListener('contextmenu', (event) => {
    event.preventDefault();
    const rect = canvas.getBoundingClientRect();
    mouse.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
    mouse.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;

    raycaster.setFromCamera(mouse, twinScene.camera);
    const intersection = new THREE.Vector3();
    raycaster.ray.intersectPlane(groundPlane, intersection);
    if (intersection) {
      showTargetMarker(intersection.x, intersection.y);
    }
  }, opts);
}

function showTargetMarker(x: number, y: number) {
  if (!scene) return;

  if (targetMarker) {
    scene.scene.remove(targetMarker);
    targetMarker.geometry.dispose();
    (targetMarker.material as THREE.Material).dispose();
    targetMarker = null;
  }
  if (targetMarkerTimer) {
    clearTimeout(targetMarkerTimer);
    targetMarkerTimer = null;
  }

  const geo = new THREE.RingGeometry(0.04, 0.06, 24);
  const mat = new THREE.MeshStandardMaterial({
    color: 0xf1c21b,
    emissive: 0xf1c21b,
    emissiveIntensity: 0.8,
    transparent: true,
    opacity: 0.8,
    side: THREE.DoubleSide,
  });
  targetMarker = new THREE.Mesh(geo, mat);
  targetMarker.position.set(x, y, 0.005);
  scene.scene.add(targetMarker);

  targetMarkerTimer = setTimeout(() => {
    if (scene && targetMarker) {
      scene.scene.remove(targetMarker);
      targetMarker.geometry.dispose();
      (targetMarker.material as THREE.Material).dispose();
      targetMarker = null;
    }
    targetMarkerTimer = null;
  }, 3000);
}

// --- Obstacles ---

function clearLineTrack() {
  if (lineGroup && scene) {
    scene.scene.remove(lineGroup);
    lineGroup.traverse((node) => {
      const mesh = node as THREE.Mesh;
      if (mesh.geometry) mesh.geometry.dispose();
      const mat = mesh.material as THREE.Material | THREE.Material[] | undefined;
      if (Array.isArray(mat)) mat.forEach((m) => m.dispose());
      else mat?.dispose();
    });
  }
  lineGroup = null;
  lineMeshes = [];
  mockSensors?.setLineMeshes([]);
}

function renderLineTrack(points: Array<{ x: number; y: number }>, widthMm = 60) {
  clearLineTrack();
  if (!scene || points.length < 2) return;
  const widthM = Math.max(0.02, widthMm * 0.001);
  const mat = new THREE.MeshStandardMaterial({
    color: 0x05070d,
    emissive: 0x1c4c8a,
    emissiveIntensity: 0.7,
    roughness: 0.72,
    metalness: 0.15,
  });
  lineGroup = new THREE.Group();
  lineGroup.name = 'line-track';
  for (let i = 1; i < points.length; i++) {
    const ax = points[i - 1].x * 0.001, ay = points[i - 1].y * 0.001;
    const bx = points[i].x * 0.001, by = points[i].y * 0.001;
    const dx = bx - ax, dy = by - ay;
    const len = Math.hypot(dx, dy);
    if (len < 1e-4) continue;
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(widthM, len + 0.012), mat);
    mesh.position.set((ax + bx) / 2, (ay + by) / 2, 0.0034);
    mesh.rotation.z = Math.atan2(-dx, dy);
    mesh.receiveShadow = true;
    lineGroup.add(mesh);
    lineMeshes.push(mesh);
  }
  scene.scene.add(lineGroup);
  mockSensors?.setLineMeshes(lineMeshes);
}

function clearObstacleMeshes(preserveDecor = false) {
  if (scene) {
    // Copy first: scene.remove() mutates scene.scene.children while iterating.
    const stale = scene.scene.children.filter(
      (child) => child.userData.isTwinObstacle || (!preserveDecor && child.userData.isTwinDecor)
    );
    stale.forEach((child) => {
      scene!.scene.remove(child);
      child.traverse((node) => {
        const mesh = node as THREE.Mesh;
        if (mesh.geometry) mesh.geometry.dispose();
        const mat = mesh.material as THREE.Material | THREE.Material[] | undefined;
        if (Array.isArray(mat)) mat.forEach((m) => m.dispose());
        else mat?.dispose();
      });
    });
  }
  obstacleMeshes = [];
}

function addObstacleMesh(obs: Obstacle, tag: 'isTwinObstacle' | 'isTwinDecor' = 'isTwinObstacle', registered: boolean = true): THREE.Mesh {
  const w = Math.max(0.001, obs.width * 0.001);
  const d = Math.max(0.001, obs.depth * 0.001);
  const h = Math.max(0.001, obs.height * 0.001);
  let geo: THREE.BufferGeometry;
  if (obs.type === 'cylinder') {
    geo = new THREE.CylinderGeometry(Math.max(0.001, obs.width * 0.0005), Math.max(0.001, obs.width * 0.0005), h, 16);
  } else {
    geo = new THREE.BoxGeometry(w, d, h);
  }
  const baseColor = obs.color ?? 0x8b4513;
  const mat = new THREE.MeshStandardMaterial({
    color: baseColor,
    emissive: baseColor,
    emissiveIntensity: tag === 'isTwinDecor' ? 0.35 : 0.12,
    roughness: 0.55,
    metalness: 0.25,
    transparent: true,
    opacity: tag === 'isTwinDecor' ? 0.92 : 0.9,
  });
  const mesh = new THREE.Mesh(geo, mat);
  if (obs.type === 'cylinder') mesh.rotation.x = Math.PI / 2;
  mesh.position.set(obs.x * 0.001, obs.y * 0.001, h / 2);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  mesh.userData[tag] = true;
  const edges = new THREE.LineSegments(
    new THREE.EdgesGeometry(geo),
    new THREE.LineBasicMaterial({ color: tag === 'isTwinDecor' ? 0x9fd3ff : 0x6fa8ff, transparent: true, opacity: 0.28 })
  );
  mesh.add(edges);
  if (scene) scene.scene.add(mesh);
  if (registered) obstacleMeshes.push(mesh);
  return mesh;
}

function rebuildSceneObstacles() {
  clearPerception();
  clearObstacleMeshes(true);
  const all = [...baseObstacles, ...mapObstacles];
  all.forEach((obs) => addObstacleMesh(obs, 'isTwinObstacle', true));

  rrtObstacles = all;
  physicsEngine.setObstacles(all);
  mockSensors?.setObstacleMeshes([...obstacleMeshes, ...arenaWallMeshes]);

  if (all.length > 0) {
    syncSimObstacles(all.map((obs) => ({
      x: obs.x * 0.001,
      y: obs.y * 0.001,
      w: obs.width * 0.001,
      h: obs.depth * 0.001,
    }))).catch(() => {});
  }
}

function renderScenarioObjects(scenario: Scenario) {
  const obstacleIds = new Set(scenarioToObstacles(scenario).map((o) => o.id));
  scenario.objects.forEach((obj: ScenarioObject) => {
    const isCollision = obj.type === 'obstacle' && obstacleIds.has(obj.id);
    addObstacleMesh(
      {
        id: obj.id,
        x: obj.x,
        y: obj.y,
        width: obj.width,
        height: obj.height,
        depth: obj.depth,
        type: obj.obstacleType || 'box',
        color: obj.color,
      },
      isCollision ? 'isTwinObstacle' : 'isTwinDecor',
      isCollision
    );
  });
}

function validateBackendObstacles(raw: unknown): Obstacle[] {
  if (!Array.isArray(raw)) return [];
  const out: Obstacle[] = [];
  raw.forEach((o, i) => {
    if (!o || typeof o !== 'object') return;
    const rec = o as Record<string, unknown>;
    const x = Number(rec.x), y = Number(rec.y), w = Number(rec.w), h = Number(rec.h);
    if (![x, y, w, h].every(Number.isFinite) || w <= 0 || h <= 0) return;
    out.push({
      id: `sim_${i}`,
      x: x * 1000,
      y: y * 1000,
      width: w * 1000,
      height: 300,
      depth: h * 1000,
      type: 'box',
      color: 0x8b4513,
    });
  });
  return out;
}

// --- Simulation Mode ---

let physicsEngine = new PhysicsEngine();
let simPos = { x: 0, y: 0, heading: 0 };

function simStep(dt: number) {
  const s = physicsEngine.step(dt);
  simPos.x = s.x;
  simPos.y = s.y;
  simPos.heading = s.heading;
}

export function startSimulation(presetName?: string) {
  if (!scene) return;

  clearPerception();
  simMode = 'simulation';
  stopRealPolling();
  const gen = ++simGeneration;
  followActive = false;
  followWaypoints = [];
  followIndex = 0;
  stuckFrameCount = 0;
  restoreManualTilt();
  autoMode = 'none';
  autoStatus = { mode: 'none', state: 'idle', detail: '' };
  lineController.reset();
  wallController.reset();
  clearLineTrack();
  clearWaypointPath();
  if (targetMarkerTimer) {
    clearTimeout(targetMarkerTimer);
    targetMarkerTimer = null;
  }
  if (targetMarker && scene) {
    scene.scene.remove(targetMarker);
    targetMarker.geometry.dispose();
    (targetMarker.material as THREE.Material).dispose();
    targetMarker = null;
  }

  let scenario: Scenario | null = null;
  if (presetName) {
    const preset = PRESETS.find((p) => p.name === presetName);
    if (preset) scenario = preset.scenario;
  }

  clearObstacleMeshes();
  physicsEngine = new PhysicsEngine();
  mockSensors = new MockSensorGenerator();

  let start = {
    x: getTwinState().position.x,
    y: getTwinState().position.y,
    heading: getTwinState().heading,
  };
  let physObstacles: Obstacle[] = [];

  if (scenario) {
    physObstacles = scenarioToObstacles(scenario);
    baseObstacles = physObstacles;
    renderScenarioObjects(scenario);
    if (scenario.lineTrack && scenario.lineTrack.length > 1) {
      renderLineTrack(scenario.lineTrack, scenario.lineWidth ?? 60);
    }
    rrtObstacles = [...baseObstacles, ...mapObstacles];
    // Add any map obstacles too.
    mapObstacles.forEach((obs) => addObstacleMesh(obs, 'isTwinObstacle', true));
    physicsEngine.setObstacles(rrtObstacles);
    mockSensors.setObstacleMeshes([...obstacleMeshes, ...arenaWallMeshes]);
    const rs = scenario.robotStart;
    start = { x: rs.x, y: rs.y, heading: rs.heading };
    syncSimObstacles(rrtObstacles.map((o) => ({
      x: o.x * 0.001, y: o.y * 0.001, w: o.width * 0.001, h: o.depth * 0.001,
    }))).catch(() => {});
  } else {
    baseObstacles = [];
    mapObstacles.forEach(obs => addObstacleMesh(obs));
    physicsEngine.setObstacles(mapObstacles);
    mockSensors.setObstacleMeshes([...obstacleMeshes, ...arenaWallMeshes]);
    // No preset — sync the backend simulation's current obstacles into scene,
    // physics and planner together.
    fetchSimObstacles().then((res) => {
      if (gen !== simGeneration || simMode !== 'simulation' || !scene) return;
      baseObstacles = validateBackendObstacles(res.obstacles);
      rebuildSceneObstacles();
    }).catch(() => {});
  }

  physicsEngine.setState({
    x: start.x,
    y: start.y,
    heading: start.heading,
    vx: 0, vy: 0, omega: 0,
  });
  simPos = { x: start.x, y: start.y, heading: start.heading };
  lastFollowPos = { x: start.x, y: start.y };
  rrtObstacles = [...baseObstacles, ...mapObstacles];
  clearRRTVisualization();
  updateTwinState({
    position: { x: start.x, y: start.y, z: 0, roll: 0, pitch: 0, yaw: start.heading },
    heading: start.heading,
    mode: 'simulation',
    connected: true,
  });

  if (simInterval) clearInterval(simInterval);

  const targets = scenario?.objects.filter(obj => obj.type === 'target');
  lastSimTick = performance.now();
  simInterval = setInterval(() => {
    if (!robotGroup || !scene || playbackActive) return;

    const now = performance.now();
    const dt = Math.max(0.001, Math.min(0.1, (now - lastSimTick) / 1000));
    lastSimTick = now;

    simStep(dt);

    const state = getTwinState();
    const visionObstacles = [...rrtObstacles, ...ARENA_WALLS];
    const vision = cameraVision(simPos, state.tiltAngle, state.lifterHeight, visionObstacles, targets, scenario?.lineTrack);
    let sensorReadings: MockSensorData | null = null;
    if (mockSensors) {
      sensorReadings = mockSensors.generate(
        physicsEngine.getState(), undefined, dt,
        { tiltAngle: state.tiltAngle, lifterHeight: state.lifterHeight }
      );
    }

    if (autoMode === 'line' && sensorReadings) {
      const cmd = lineController.update(sensorReadings, dt, vision);
      physicsEngine.command(cmd.vx, cmd.vy, cmd.omega);
      autoStatus = {
        mode: 'line',
        state: cmd.state,
        detail: cmd.onLine ? (vision.lineVisible ? 'tape + CAM' : 'tracking tape') : vision.lineVisible ? 'CAM recovery' : 'CAM searching',
      };
      if (simPos.y > 3500) {
        restoreManualTilt();
        autoMode = 'none';
        physicsEngine.stop();
        autoStatus = { ...autoStatus, state: 'done' };
      }
    } else if (autoMode === 'wall' && sensorReadings) {
      const cmd = wallController.update(sensorReadings, dt);
      physicsEngine.command(cmd.vx, cmd.vy, cmd.omega);
      autoStatus = {
        mode: 'wall',
        state: cmd.state,
        detail: `IR ${cmd.sideDistance}mm · TF ${sensorReadings.tf_luna_distance}mm`,
      };
      if (simPos.y > 4450) {
        autoMode = 'none';
        physicsEngine.stop();
        autoStatus = { ...autoStatus, state: 'done' };
      }
    } else {
      if (sensorReadings) followStep(sensorReadings);
    }

    const nextSensors = sensorReadings
      ? {
          laser_left_front: sensorReadings.laser_left_front,
          laser_left_back: sensorReadings.laser_left_back,
          laser_right_front: sensorReadings.laser_right_front,
          laser_right_back: sensorReadings.laser_right_back,
          laser_back_left: sensorReadings.laser_back_left,
          laser_back_right: sensorReadings.laser_back_right,
          ultra_front_left: sensorReadings.ultra_front_left,
          ultra_front_right: sensorReadings.ultra_front_right,
          line_left: sensorReadings.line_left,
          line_center: sensorReadings.line_center,
          line_right: sensorReadings.line_right,
          tf_luna_distance: sensorReadings.tf_luna_distance,
        }
      : state.sensors;

    updateTwinState({
      position: { x: simPos.x, y: simPos.y, z: 0, roll: 0, pitch: 0, yaw: simPos.heading },
      heading: simPos.heading,
      sensors: nextSensors,
      perception: {
        lidarDistanceMm: nextSensors.tf_luna_distance,
        cameraVisibleObjects: vision.visibleObjects.length,
        cameraLineVisible: vision.lineVisible,
        cameraNearestMm: vision.nearestObstacleMm,
      },
      mode: state.mode === 'ai' ? 'ai' : 'simulation',
    });

    if (robotParts) {
      updateWheelRotation(physicsEngine.getWheelSpeeds(), robotParts, dt);
    }

    const latest = getTwinState();
    WorldState.update('sim', {
      robotPosition: { x: latest.position.x, y: latest.position.y, heading: latest.heading },
      robotPosition3D: { x: latest.position.x, y: latest.position.y, z: 0, roll: 0, pitch: 0, yaw: latest.heading },
      sensors: latest.sensors,
    });

    if (recorder?.isRecording()) {
      recorder.addFrame(latest, latest.sensors);
    }
  }, 33);
}

export function stopSimulation() {
  simGeneration++;
  simMode = 'real';
  followActive = false;
  playbackActive = false;
  restoreManualTilt();
  autoMode = 'none';
  autoStatus = { mode: 'none', state: 'idle', detail: '' };
  physicsEngine.stop();
  physicsEngine = new PhysicsEngine();
  clearLineTrack();
  simPos = { x: 0, y: 0, heading: 0 };
  clearRRTVisualization();
  rrtObstacles = [];
  mockSensors = null;
  if (simInterval) { clearInterval(simInterval); simInterval = null; }
  clearPerception();
  updateTwinState({ mode: 'idle' });
  startRealPolling();
}

export function showOccupancyGrid(visible: boolean) {
  gridVisible = visible;
  occGrid?.setVisible(visible);
  if (visible) {
    const state = WorldState.get();
    if (state.gridVersion !== lastGridVersion) {
      lastGridVersion = state.gridVersion;
      occGrid?.updateGrid(
        state.occupancyGrid,
        state.gridWidth,
        state.gridHeight,
        state.gridOriginX,
        state.gridOriginY,
        state.gridResolutionX,
        state.gridResolutionY
      );
    }
  }
}

export function syncMapObstaclesToTwin(obstacles: Array<{ x: number; y: number; width: number; height: number; depth: number }>) {
  if (!scene) return;
  mapObstacles = obstacles.map((o, i) => ({
    id: `map_${i}`,
    x: o.x, y: o.y,
    width: o.width, height: o.height, depth: o.depth,
    type: 'box' as const,
    color: 0x6666ff,
  }));
  rebuildSceneObstacles();
}

export function setTwinCameraView(view: 'perspective' | 'top' = 'perspective') {
  if (!scene) return;
  const { camera, controls } = scene;
  const rx = robotGroup?.position.x ?? 0;
  const ry = robotGroup?.position.y ?? 0;
  lastFollowTarget.x = rx;
  lastFollowTarget.y = ry;
  if (view === 'top') {
    camera.up.set(0, 1, 0);
    camera.position.set(rx, ry + 0.001, 15.5);
    controls.target.set(rx, ry, 0);
  } else {
    camera.up.set(0, 0, 1);
    camera.position.set(rx + 1.6, ry + 2.7, 1.95);
    controls.target.set(rx, ry, 0.22);
  }
  camera.lookAt(controls.target);
  controls.update();
}

export function setSensorLabelsVisible(visible: boolean) {
  labelsVisible = visible;
  const state = getTwinState();
  showPerception(!!state.perception && (visible || state.mode === 'ai'));
  sensorLabels?.forEach((label) => { label.visible = visible; });
}

export function setTwinCameraFollow(enabled: boolean) {
  followCamera = enabled;
  if (!enabled) return;
  const rx = robotGroup?.position.x ?? 0;
  const ry = robotGroup?.position.y ?? 0;
  if (scene) {
    const dx = rx - lastFollowTarget.x;
    const dy = ry - lastFollowTarget.y;
    scene.camera.position.x += dx;
    scene.camera.position.y += dy;
    scene.controls.target.x += dx;
    scene.controls.target.y += dy;
    lastFollowTarget.x = rx;
    lastFollowTarget.y = ry;
    scene.controls.update();
  }
}

export function getSimulationMode(): 'real' | 'simulation' {
  return simMode;
}

export function getSimulationPresets() {
  return PRESETS.map((p) => ({ name: p.name, description: p.description, autopilot: p.scenario.autopilot ?? null }));
}

export function commandSimulation(vx: number, vy: number, omega: number) {
  if (simMode === 'simulation') {
    physicsEngine.command(vx, vy, omega);
  }
}

export function stopSimulationRobot() {
  followActive = false;
  physicsEngine.stop();
}

export function startLineFollow(): boolean {
  if (simMode !== 'simulation') return false;
  followActive = false;
  manualTilt ??= getTwinState().tiltAngle;
  updateTwinState({ tiltAngle: 125 });
  autoMode = 'line';
  lineController.reset();
  physicsEngine.stop();
  autoStatus = { mode: 'line', state: 'tracking', detail: 'following tape' };
  return true;
}

export function startWallFollow(side: 'left' | 'right' = 'left'): boolean {
  if (simMode !== 'simulation') return false;
  followActive = false;
  restoreManualTilt();
  autoMode = 'wall';
  wallController.side = side;
  wallController.reset();
  physicsEngine.stop();
  autoStatus = { mode: 'wall', state: 'tracking', detail: 'following wall' };
  return true;
}

export function stopAutoMode() {
  restoreManualTilt();
  autoMode = 'none';
  autoStatus = { mode: 'none', state: 'idle', detail: '' };
  physicsEngine.stop();
}

export function getAutoModeStatus() {
  return { ...autoStatus };
}

// --- Autonomous Waypoint Following ---

const DEG2RAD_FOLLOW = Math.PI / 180;
const FOLLOW_REACH_DIST = 400; // mm

let followActive = false;
let followWaypoints: Array<{ x: number; y: number; action?: 'pick' | 'place' }> = [];
let followIndex = 0;

// Stuck detection
let stuckFrameCount = 0;
let lastFollowPos = { x: 0, y: 0 };
const STUCK_THRESHOLD = 15;  // frames without movement = stuck

export function getFollowStatus() {
  return { active: followActive, index: followIndex, total: followWaypoints.length };
}

export async function startPathFollowing(pathId: number): Promise<boolean> {
  try {
    const data = await fetchPath(pathId);
    if (!data.waypoints || data.waypoints.length < 2) return false;
    followWaypoints = [...data.waypoints]
      .sort((a, b) => a.order - b.order)
      .map((wp) => ({ x: wp.x * 1000, y: wp.y * 1000 }));
    followIndex = 0;
    followActive = true;
    stuckFrameCount = 0;
    lastFollowPos = { x: simPos.x, y: simPos.y };
    return true;
  } catch {
    return false;
  }
}

export function stopPathFollowing() {
  followActive = false;
  followWaypoints = [];
  followIndex = 0;
  physicsEngine.stop();
  clearRRTVisualization();
}

function followStep(sensors: MockSensorData) {
  if (!followActive) return;
  if (followIndex >= followWaypoints.length) {
    followActive = false;
    physicsEngine.stop();
    stuckFrameCount = 0;
    return;
  }

  const target = followWaypoints[followIndex];
  const dx = target.x - simPos.x;
  const dy = target.y - simPos.y;
  const dist = Math.sqrt(dx * dx + dy * dy);

  if (dist < FOLLOW_REACH_DIST) {
    if (target.action) applyWaypointAction(target.action);
    followIndex++;
    stuckFrameCount = 0;
    return;
  }

  const movedDist = Math.sqrt(
    (simPos.x - lastFollowPos.x) ** 2 +
    (simPos.y - lastFollowPos.y) ** 2
  );
  lastFollowPos = { x: simPos.x, y: simPos.y };

  if (movedDist < 3) {
    stuckFrameCount++;
  } else {
    stuckFrameCount = Math.max(0, stuckFrameCount - 2);
  }

  const hRad = simPos.heading * DEG2RAD_FOLLOW;
  const cosH = Math.cos(hRad);
  const sinH = Math.sin(hRad);

  if (stuckFrameCount > STUCK_THRESHOLD) {
    // Phase 1: wall-slide — move perpendicular to the desired direction.
    if (stuckFrameCount < STUCK_THRESHOLD + 40) {
      const wDx = dx / dist;
      const wDy = dy / dist;
      const slideDir = (stuckFrameCount % 40 < 20) ? 1 : -1;
      const slideWx = -wDy * slideDir;
      const slideWy = wDx * slideDir;
      const slideVx = slideWx * cosH - slideWy * sinH;
      const slideVy = slideWx * sinH + slideWy * cosH;
      physicsEngine.command(slideVx * 120, slideVy * 120, 0);
      return;
    }
    // Phase 2: retry slowly, then skip the waypoint.
    if (stuckFrameCount < STUCK_THRESHOLD + 60) {
      physicsEngine.command(0, 80, 0);
      return;
    }
    console.warn(`[Follow] stuck at wp ${followIndex}/${followWaypoints.length}, skipping`);
    followIndex++;
    stuckFrameCount = 0;
    return;
  }

  // Desired direction toward target in robot frame (robot +X right, +Y forward).
  const idealVx = (dx * cosH - dy * sinH) / dist;
  const idealVy = (dx * sinH + dy * cosH) / dist;
  const speed = Math.min(MAX_SPEED * 0.8, Math.max(100, dist * 0.3));
  let cmdVx = idealVx * speed;
  let cmdVy = idealVy * speed;
  const front = sensors.tf_luna_distance;
  const nearNose = idealVy > 0.5 && front < 390;
  const left = Math.min(sensors.laser_left_front, sensors.laser_left_back,
    sensors.laser_back_left, sensors.ultra_front_left);
  const right = Math.min(sensors.laser_right_front, sensors.laser_right_back,
    sensors.laser_back_right, sensors.ultra_front_right);
  if (nearNose) {
    const urgency = Math.min(1, (390 - front) / 300);
    const slowdown = 1 - 0.60 * urgency;
    cmdVx *= slowdown;
    cmdVy *= slowdown;
    // Slow on a clear path, deflect only when the planned sweep is blocked.
    if (Math.max(left, right) > 150 && segmentCollides(simPos.x, simPos.y, target.x, target.y, rrtObstacles)) {
      const side = right >= left ? 1 : -1;
      cmdVx = cmdVx * (1 - urgency) + side * speed * urgency;
    }
  }

  // Arduino Mega emulation: VFF + perimeter safety.
  const result = processArduinoMega(
    cmdVx, cmdVy, 0,
    simPos.x, simPos.y,
    simPos.heading,
    (x: number, y: number) => physicsEngine.wouldCollide(x, y),
  );

  if (result.braking) {
    const wDx = dx / dist;
    const wDy = dy / dist;
    const turn = nearNose && right >= left ? -1 : 1;
    for (const offset of [0.4, -0.4, 0.8, -0.8, 1.2, -1.2]) {
      const angle = turn * offset;
      const rotX = wDx * Math.cos(angle) - wDy * Math.sin(angle);
      const rotY = wDx * Math.sin(angle) + wDy * Math.cos(angle);
      const testX = simPos.x + rotX * 100;
      const testY = simPos.y + rotY * 100;
      if (!physicsEngine.wouldCollide(testX, testY)) {
        // World -> robot frame.
        const rvx = rotX * cosH - rotY * sinH;
        const rvy = rotX * sinH + rotY * cosH;
        const slowSpeed = speed * 0.5;
        physicsEngine.command(rvx * slowSpeed, rvy * slowSpeed, 0);
        return;
      }
    }
    physicsEngine.command(0, 0, 0);
    return;
  }

  const wVx = result.vx * cosH + result.vy * sinH;
  const wVy = -result.vx * sinH + result.vy * cosH;
  let headingDelta = 0;
  if (Math.abs(result.vx) > 1 || Math.abs(result.vy) > 1) {
    const moveWorldAngle = (Math.atan2(wVx, wVy) * 180 / Math.PI + 360) % 360;
    headingDelta = moveWorldAngle - simPos.heading;
    if (headingDelta > 180) headingDelta -= 360;
    if (headingDelta < -180) headingDelta += 360;
  }

  physicsEngine.command(result.vx, result.vy, Math.sign(headingDelta) * Math.min(50, Math.abs(headingDelta) * 1.5));
}

function applyWaypointAction(action: 'pick' | 'place') {
  if (action === 'pick') {
    // Close gripper, raise lifter and bring arm to carry pose.
    updateTwinState({ gripperOpen: false, tiltAngle: 90, lifterHeight: 65 });
    console.log('[Freight] pick: gripper closed, lifter raised');
  } else if (action === 'place') {
    // Tilt down, lower lifter, release cargo.
    updateTwinState({ gripperOpen: true, tiltAngle: 145, lifterHeight: 15 });
    console.log('[Freight] place: gripper opened, lifter lowered');
  }
}

const MAX_SPEED = 450;      // mm/s
const MAX_ROT_SPEED = 150;  // deg/s

// ── RRT* Path Planning ────────────────────────────────────────────────────

/** Plan an RRT* path from current position to a goal (mm) and start following it. */
export function planAndFollow(goalX: number, goalY: number): RRTResult | null {
  if (simMode !== 'simulation') return null;

  const start: Point = { x: simPos.x, y: simPos.y };
  const goal: Point = { x: goalX, y: goalY };

  rrtResult = planRRT(start, goal, rrtObstacles);

  console.log(`[RRT] planned: ${rrtResult.path.length} waypoints, reached=${rrtResult.reached}, tree=${rrtResult.tree.length} nodes`);

  if (rrtResult.path.length < 2) {
    drawRRTVisualization(rrtResult);
    return rrtResult;
  }

  drawRRTVisualization(rrtResult);

  if (!rrtResult.reached) {
    // Show partial plan but never drive to an unreachable goal.
    return rrtResult;
  }

  followWaypoints = rrtResult.path.map((p) => ({ x: p.x, y: p.y, action: undefined }));
  followIndex = 0;
  followActive = true;
  stuckFrameCount = 0;
  lastFollowPos = { x: simPos.x, y: simPos.y };

  return rrtResult;
}

/** Plan an RRT* path without starting to follow (just visualise or inspect). */
export function planRRTPath(goalX: number, goalY: number): RRTResult | null {
  const start: Point = { x: simPos.x, y: simPos.y };
  rrtResult = planRRT(start, { x: goalX, y: goalY }, rrtObstacles);
  drawRRTVisualization(rrtResult);
  return rrtResult;
}

function drawRRTVisualization(result: RRTResult) {
  clearRRTTree();
  rrtResult = result;
  if (!scene || result.tree.length === 0) return;

  rrtTreeGroup = new THREE.Group();
  const treeMat = new THREE.LineBasicMaterial({ color: 0x888888, transparent: true, opacity: 0.25 });
  const treeGeo = new THREE.BufferGeometry();

  const verts: number[] = [];
  for (const node of result.tree) {
    if (node.parent !== null) {
      const p = result.tree[node.parent];
      verts.push(p.x * 0.001, p.y * 0.001, 0.02,
                  node.x * 0.001, node.y * 0.001, 0.02);
    }
  }
  treeGeo.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
  const treeLine = new THREE.LineSegments(treeGeo, treeMat);
  rrtTreeGroup.add(treeLine);

  if (result.path.length >= 2) {
    const pathMat = new THREE.LineBasicMaterial({ color: 0x00e5ff, linewidth: 2 });
    const pathGeo = new THREE.BufferGeometry();
    const pathVerts: number[] = [];
    for (const p of result.path) {
      pathVerts.push(p.x * 0.001, p.y * 0.001, 0.03);
    }
    pathGeo.setAttribute('position', new THREE.Float32BufferAttribute(pathVerts, 3));
    const pathLine = new THREE.Line(pathGeo, pathMat);
    rrtTreeGroup.add(pathLine);

    const sphereGeo = new THREE.SphereGeometry(0.04, 8, 8);
    const sphereMat = new THREE.MeshStandardMaterial({ color: 0x00e5ff, emissive: 0x00e5ff, emissiveIntensity: 0.5 });
    for (let i = 1; i < result.path.length - 1; i++) {
      const sphere = new THREE.Mesh(sphereGeo, sphereMat);
      sphere.position.set(result.path[i].x * 0.001, result.path[i].y * 0.001, 0.04);
      rrtTreeGroup.add(sphere);
    }
  }

  scene.scene.add(rrtTreeGroup);
}

function clearRRTTree() {
  if (rrtTreeGroup && scene) {
    scene.scene.remove(rrtTreeGroup);
    rrtTreeGroup.traverse((child: THREE.Object3D) => {
      const mesh = child as THREE.Mesh;
      if (mesh.geometry) mesh.geometry.dispose();
      if (mesh.material) {
        if (Array.isArray(mesh.material)) mesh.material.forEach((m: THREE.Material) => m.dispose());
        else mesh.material.dispose();
      }
    });
    rrtTreeGroup = null;
  }
  rrtPathMesh = null;
}

function clearRRTVisualization() {
  clearRRTTree();
  rrtResult = null;
}

export function getRRTObstacles(): Obstacle[] { return rrtObstacles; }
export function getRRTResult(): RRTResult | null { return rrtResult; }

// --- Recording ---

export function startRecording(name?: string): string {
  if (!recorder) return '';
  return recorder.start(name);
}

export function stopRecording(): Recording | null {
  if (!recorder) return null;
  const recording = recorder.stop();
  if (recording) {
    saveRecording(recording);
  }
  return recording;
}

export function isRecording(): boolean {
  return recorder?.isRecording() ?? false;
}

export function getRecordingFrameCount(): number {
  return recorder?.getFrameCount() ?? 0;
}

// --- Playback ---

export function loadPlayback(recording: Recording) {
  if (!playback) return;
  playback.load(recording);
}

export function startPlayback(
  onFrame: (frame: unknown, progress: PlaybackProgress) => void,
  onComplete?: () => void
) {
  if (!playback) return;
  clearPerception();
  playbackActive = true;
  playback.play(onFrame as any, () => {
    playbackActive = false;
    onComplete?.();
  });
}

export function pausePlayback() {
  playback?.pause();
}

export function resumePlayback() {
  if (!playback) return;
  clearPerception();
  playbackActive = true;
  playback.resume();
}

export function stopPlayback() {
  playback?.stop();
  playbackActive = false;
  if (robotGroup) {
    robotGroup.position.set(0, 0, 0);
    robotGroup.rotation.z = 0;
  }
}

export function seekPlayback(timeMs: number) {
  playback?.seek(timeMs);
}

export function seekPlaybackPercent(pct: number) {
  playback?.seekPercent(pct);
}

export function setPlaybackSpeed(speed: number) {
  playback?.setSpeed(speed);
}

export function getPlaybackProgress(): PlaybackProgress | null {
  return playback?.getProgress() ?? null;
}

export function getPlaybackState() {
  return playback?.getState() ?? 'idle';
}
