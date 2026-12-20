// Robot 3D model — hexagonal chassis, 3 omni wheels with rollers, 6 IR sensors,
// 2 ultrasonic modules, 3 line sensors, twin lifter rails + carriage, tilting
// gripper arm with camera and TF-Luna single-point LiDAR.
//
// Coordinate system (Z-up, matches ROS2):
//   +Y = FRONT   +X = RIGHT   +Z = UP
//   Body: hexagon, vertex pointing in +Y (front is a point, not a flat face)
//   Body occupies z = 0 → 0.12  (12cm tall)

import * as THREE from 'three';
import { SENSOR_MOUNTS, CAMERA_MOUNT, TF_LUNA_MOUNT, GRIPPER_PIVOT, pivotHeight } from './sensor-layout';
import type { RobotModelParts } from '../types/twin';

const DEG = Math.PI / 180;

// ─── Material factory ────────────────────────────────────────────────────────
function mkMat(
  color: number,
  emissive: number,
  emissiveIntensity: number,
  roughness = 0.5,
  metalness = 0.25
): THREE.MeshStandardMaterial {
  return new THREE.MeshStandardMaterial({
    color,
    emissive,
    emissiveIntensity,
    roughness,
    metalness,
  });
}

function hexShape(radius: number): THREE.Shape {
  const shape = new THREE.Shape();
  for (let i = 0; i <= 6; i++) {
    const a = (i / 6) * Math.PI * 2 - Math.PI / 6; // -30° offset → vertex at +Y
    const x = Math.cos(a) * radius;
    const y = Math.sin(a) * radius;
    if (i === 0) shape.moveTo(x, y);
    else shape.lineTo(x, y);
  }
  return shape;
}

// Hex body vertices (pointy-top, vertex at +Y):
const HEX_R = 0.22;       // hexagon circumradius (m)
const BODY_H = 0.12;      // body height (m)
const WHEEL_DIST = 0.248; // centre-to-wheel distance (m)

export function createRobotModel(): { group: THREE.Group; parts: RobotModelParts } {
  const group = new THREE.Group();

  const darkMetal = mkMat(0x162238, 0x0a1424, 0.25, 0.55, 0.45);
  const shellBlue = mkMat(0x244a8f, 0x0b1e45, 0.45, 0.4, 0.5);
  const shellLight = mkMat(0x2f5ea8, 0x102a5c, 0.4, 0.38, 0.45);
  const steel = mkMat(0x8aa6c8, 0x244a75, 0.35, 0.3, 0.75);
  const orange = mkMat(0xffa94d, 0x7a3f00, 0.55, 0.4, 0.35);
  const amber = mkMat(0xffd166, 0x8a5500, 0.45, 0.4, 0.35);
  const rubber = mkMat(0x0c1220, 0x060a12, 0.2, 0.88, 0.15);
  const cyanGlow = new THREE.MeshStandardMaterial({
    color: 0x7dd3fc, emissive: 0x38bdf8, emissiveIntensity: 1.3, roughness: 0.25, metalness: 0.2,
  });

  // ── 1. BODY — lower base slab + upper hexagonal shell ────────────────────
  const base = new THREE.Mesh(
    new THREE.ExtrudeGeometry(hexShape(HEX_R * 1.015), {
      depth: 0.036, bevelEnabled: true, bevelSize: 0.004, bevelThickness: 0.003, bevelSegments: 1,
    }),
    darkMetal
  );
  base.castShadow = true;
  base.receiveShadow = true;
  group.add(base);

  const body = new THREE.Mesh(
    new THREE.ExtrudeGeometry(hexShape(HEX_R * 0.97), {
      depth: 0.068, bevelEnabled: true, bevelSize: 0.006, bevelThickness: 0.005, bevelSegments: 1,
    }),
    shellBlue
  );
  body.position.z = 0.036;
  body.castShadow = true;
  body.receiveShadow = true;
  group.add(body);

  // Inset top plate + neon perimeter line + central LED ring
  const topPlate = new THREE.Mesh(
    new THREE.ExtrudeGeometry(hexShape(HEX_R * 0.78), { depth: 0.007, bevelEnabled: false }),
    shellLight
  );
  topPlate.position.z = 0.105;
  topPlate.castShadow = true;
  topPlate.receiveShadow = true;
  group.add(topPlate);

  const hexOutlinePts: THREE.Vector3[] = [];
  for (let i = 0; i <= 6; i++) {
    const a = (i / 6) * Math.PI * 2 - Math.PI / 6;
    hexOutlinePts.push(new THREE.Vector3(Math.cos(a) * HEX_R * 0.975, Math.sin(a) * HEX_R * 0.975, 0.108));
  }
  const hexOutline = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints(hexOutlinePts),
    new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.7 })
  );
  group.add(hexOutline);

  // Top deck core: dark disc + glowing ring + status LEDs
  const coreDisc = new THREE.Mesh(new THREE.CylinderGeometry(0.058, 0.062, 0.010, 32), darkMetal);
  coreDisc.rotation.x = Math.PI / 2;
  coreDisc.position.set(0, 0.012, BODY_H + 0.003);
  coreDisc.castShadow = true;
  group.add(coreDisc);

  const coreRing = new THREE.Mesh(new THREE.TorusGeometry(0.040, 0.0045, 8, 32), cyanGlow);
  coreRing.position.set(0, 0.012, BODY_H + 0.0095);
  group.add(coreRing);

  const coreDot = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.006, 20), cyanGlow);
  coreDot.rotation.x = Math.PI / 2;
  coreDot.position.set(0, 0.012, BODY_H + 0.0105);
  group.add(coreDot);

  // Top bolts around the shell
  for (let i = 0; i < 6; i++) {
    const a = (i / 6) * Math.PI * 2 + 0.26;
    const bolt = new THREE.Mesh(new THREE.CylinderGeometry(0.007, 0.007, 0.006, 8), steel);
    bolt.position.set(Math.cos(a) * HEX_R * 0.84, Math.sin(a) * HEX_R * 0.84, BODY_H + 0.003);
    group.add(bolt);
  }

  // Front bumper strip with LED accent
  const bumper = new THREE.Mesh(new THREE.BoxGeometry(0.15, 0.016, 0.022), darkMetal);
  bumper.position.set(0, HEX_R * 0.86, 0.036);
  group.add(bumper);
  const bumperLed = new THREE.Mesh(new THREE.BoxGeometry(0.085, 0.004, 0.006), cyanGlow);
  bumperLed.position.set(0, HEX_R * 0.86 + 0.009, 0.036);
  group.add(bumperLed);

  // ── 2. WHEELS — 3 omni wheels with roller rings, hubs and brackets ──────
  const wheels: THREE.Mesh[] = [];
  const WHEEL_ANGLES = [
    Math.PI / 6,          // FR  30°
    (5 * Math.PI) / 6,   // FL  150°
    (3 * Math.PI) / 2,   // Back 270°
  ];

  const rollerGeo = new THREE.CylinderGeometry(0.0072, 0.0072, 0.024, 10);
  rollerGeo.rotateZ(Math.PI / 2); // roller axle lies in the wheel plane

  WHEEL_ANGLES.forEach((angle) => {
    const wx = Math.cos(angle) * WHEEL_DIST;
    const wy = Math.sin(angle) * WHEEL_DIST;

    // Main wheel rim (rotates around local Y axle; oriented radially in XY plane)
    const wheel = new THREE.Mesh(
      new THREE.CylinderGeometry(0.044, 0.044, 0.030, 24),
      rubber
    );
    wheel.position.set(wx, wy, 0.047);
    wheel.rotation.order = 'ZYX';
    wheel.rotation.z = angle - Math.PI / 2;
    wheel.castShadow = true;
    wheel.receiveShadow = true;

    // Rollers around the circumference — tangent barrels, flush with the rim
    const rollerMat = mkMat(0x6f8fb8, 0x1e3a5f, 0.3, 0.42, 0.55);
    for (let k = 0; k < 12; k++) {
      const phi = (k / 12) * Math.PI * 2;
      const roller = new THREE.Mesh(rollerGeo, rollerMat);
      roller.position.set(Math.cos(phi) * 0.040, 0, Math.sin(phi) * 0.040);
      roller.rotation.y = phi + Math.PI / 2; // axle tangent to the wheel
      roller.castShadow = true;
      wheel.add(roller);
    }

    // Rounded tire shoulder + hub + cap accent
    const shoulder = new THREE.Mesh(new THREE.TorusGeometry(0.0435, 0.0035, 8, 28), mkMat(0x26364f, 0x0e1a2c, 0.3, 0.7, 0.3));
    shoulder.rotation.x = Math.PI / 2;
    wheel.add(shoulder);
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.016, 0.034, 16), steel);
    hub.castShadow = true;
    wheel.add(hub);
    const hubRing = new THREE.Mesh(new THREE.TorusGeometry(0.012, 0.0022, 8, 20), cyanGlow);
    hubRing.rotation.x = Math.PI / 2;
    hubRing.position.y = 0.018;
    wheel.add(hubRing);

    group.add(wheel);
    wheels.push(wheel);

    // Mount bracket + motor housing
    const bx = Math.cos(angle) * (HEX_R - 0.015);
    const by = Math.sin(angle) * (HEX_R - 0.015);
    const bracket = new THREE.Mesh(new THREE.BoxGeometry(0.060, 0.030, 0.032), darkMetal);
    bracket.position.set(bx + (wx - bx) * 0.5, by + (wy - by) * 0.5, 0.055);
    bracket.rotation.z = angle - Math.PI / 2;
    bracket.castShadow = true;
    group.add(bracket);

    const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.048, 12), steel);
    motor.position.set(bx, by, 0.068);
    motor.rotation.z = angle - Math.PI / 2;
    group.add(motor);
  });

  // ── 3. HEADING ARROW (front indicator, glowing red) ─────────────────────
  const arrowS = new THREE.Shape();
  arrowS.moveTo(0, 0.065); arrowS.lineTo(-0.022, 0.014); arrowS.lineTo(0.022, 0.014);
  arrowS.closePath();
  const headingArrow = new THREE.Mesh(
    new THREE.ExtrudeGeometry(arrowS, { depth: 0.006, bevelEnabled: false }),
    mkMat(0xff4d5f, 0xff3344, 0.95)
  );
  headingArrow.position.set(0, 0.135, 0.119);
  headingArrow.castShadow = true;
  group.add(headingArrow);

  // ── 4. IR SENSORS — dark housings with glowing lens + mount plate ───────
  const laserSensors: THREE.Mesh[] = [];
  const lensGeo = new THREE.CylinderGeometry(0.005, 0.005, 0.006, 12);
  lensGeo.rotateZ(Math.PI / 2);
  const irHousingMat = mkMat(0x111a2c, 0x0a1220, 0.3, 0.45, 0.5);
  const irLensMat = new THREE.MeshStandardMaterial({
    color: 0x4ade80, emissive: 0x22c55e, emissiveIntensity: 1.2, roughness: 0.25,
  });

  Object.values(SENSOR_MOUNTS).filter(mount => mount.kind === 'ir').forEach(({ x, y, bearingDeg }) => {
    const s = new THREE.Mesh(new THREE.BoxGeometry(0.030, 0.018, 0.018), irHousingMat);
    s.position.set(x, y, 0.085);
    s.rotation.z = Math.PI / 2 - bearingDeg * DEG;
    s.castShadow = true;
    const lens = new THREE.Mesh(lensGeo, irLensMat);
    lens.position.set(0.016, 0, 0);
    s.add(lens);
    group.add(s);
    laserSensors.push(s);
  });

  // ── 5. ULTRASONIC MODULES — HC-SR04: board + pair of transducers ────────
  const ultraSensors: THREE.Mesh[] = [];
  const usBoardMat = mkMat(0x0b1322, 0x050a14, 0.25, 0.55, 0.3);
  const usCylMat = mkMat(0xcbd5e1, 0x334155, 0.25, 0.32, 0.8);
  const usLensMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.35, metalness: 0.5 });

  Object.values(SENSOR_MOUNTS).filter(mount => mount.kind === 'ultra').forEach(({ x, y, bearingDeg }) => {
    const s = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.046, 0.020), usBoardMat);
    s.position.set(x, y, 0.092);
    s.rotation.z = Math.PI / 2 - bearingDeg * DEG;
    s.castShadow = true;
    for (const side of [-1, 1]) {
      const cyl = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, 0.013, 16), usCylMat);
      cyl.rotation.z = Math.PI / 2;
      cyl.position.set(0.006, side * 0.012, 0);
      const face = new THREE.Mesh(new THREE.CircleGeometry(0.0065, 16), usLensMat);
      face.rotation.y = Math.PI / 2;
      face.position.set(0.0126, 0, 0);
      cyl.add(face);
      s.add(cyl);
    }
    group.add(s);
    ultraSensors.push(s);
  });

  // ── 6. LINE SENSORS — 3 downward emitters under the nose ────────────────
  const lineSensors: THREE.Mesh[] = [];
  Object.values(SENSOR_MOUNTS).filter(mount => mount.kind === 'line').forEach(({ x, y }) => {
    const housing = new THREE.Mesh(new THREE.CylinderGeometry(0.013, 0.015, 0.010, 16), darkMetal);
    housing.position.set(x, y, 0.014);
    group.add(housing);
    const s = new THREE.Mesh(
      new THREE.CircleGeometry(0.0085, 12),
      mkMat(0xffcc4d, 0xd99a00, 0.65, 0.45, 0.2)
    );
    s.position.set(x, y, 0.0085);
    s.rotation.x = Math.PI; // face downward
    group.add(s);
    lineSensors.push(s);
  });

  // ── 7. LIFTER MASTS — twin rails with base feet + top beam ──────────────
  const MAST_H = 0.34;
  const MAST_BOT = 0.10;
  const MAST_TOP = MAST_BOT + MAST_H;
  const MAST_CY = MAST_BOT + MAST_H / 2;
  const MAST_Y = GRIPPER_PIVOT.y - 0.030;
  const MAST_X = 0.050;

  [-MAST_X, MAST_X].forEach((mx) => {
    const rail = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.016, MAST_H), orange);
    rail.position.set(mx, MAST_Y, MAST_CY);
    rail.castShadow = true;
    group.add(rail);

    const groove = new THREE.Mesh(new THREE.BoxGeometry(0.007, 0.002, MAST_H - 0.04), darkMetal);
    groove.position.set(mx, MAST_Y + 0.0085, MAST_CY);
    group.add(groove);

    const foot = new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.036, 0.022), darkMetal);
    foot.position.set(mx, MAST_Y, MAST_BOT);
    foot.castShadow = true;
    group.add(foot);

    const topCap = new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.024, 0.014), darkMetal);
    topCap.position.set(mx, MAST_Y, MAST_TOP);
    group.add(topCap);
  });

  const crossBeam = new THREE.Mesh(
    new THREE.BoxGeometry(MAST_X * 2 + 0.050, 0.022, 0.022),
    orange
  );
  crossBeam.position.set(0, MAST_Y, MAST_TOP + 0.004);
  crossBeam.castShadow = true;
  group.add(crossBeam);

  // ── 8. CARRIAGE — slides vertically on the rails ────────────────────────
  const carriage = new THREE.Mesh(
    new THREE.BoxGeometry(MAST_X * 2 + 0.034, 0.024, 0.042),
    darkMetal
  );
  carriage.position.set(0, MAST_Y, pivotHeight(50));
  carriage.castShadow = true;
  for (const side of [-1, 1]) {
    const clamp = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.028, 0.032), orange);
    clamp.position.set(side * MAST_X, 0.002, 0);
    carriage.add(clamp);
  }
  const carriageLed = new THREE.Mesh(new THREE.BoxGeometry(0.058, 0.004, 0.010), cyanGlow);
  carriageLed.position.set(0, 0.016, 0.006);
  carriage.add(carriageLed);
  group.add(carriage);

  // ── 9. GRIPPER ASSEMBLY — pivots at carriage height ─────────────────────
  const gripperAssembly = new THREE.Group();
  gripperAssembly.position.set(GRIPPER_PIVOT.x, GRIPPER_PIVOT.y, pivotHeight(50));

  // Tilt servo housing with side caps + axle
  const servoMesh = new THREE.Mesh(new THREE.BoxGeometry(0.036, 0.024, 0.032), darkMetal);
  gripperAssembly.add(servoMesh);
  for (const side of [-1, 1]) {
    const cap = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.011, 0.008, 14), orange);
    cap.rotation.z = Math.PI / 2;
    cap.position.set(side * 0.022, 0, 0);
    gripperAssembly.add(cap);
  }

  // Arm — dark carbon column with orange spine accent
  const armColumn = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.014, 0.118), darkMetal);
  armColumn.position.set(0, 0, 0.060);
  armColumn.castShadow = true;
  gripperAssembly.add(armColumn);
  const armAccent = new THREE.Mesh(new THREE.BoxGeometry(0.006, 0.004, 0.095), orange);
  armAccent.position.set(0, 0.009, 0.060);
  gripperAssembly.add(armAccent);

  // Gripper base crossbar + carriage block
  const gripperBase = new THREE.Mesh(new THREE.BoxGeometry(0.078, 0.022, 0.018), shellLight);
  gripperBase.position.set(0, 0, 0.124);
  gripperBase.castShadow = true;
  gripperAssembly.add(gripperBase);
  const gripperRail = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.072, 8), steel);
  gripperRail.rotation.z = Math.PI / 2;
  gripperRail.position.set(0, 0.01, 0.132);
  gripperAssembly.add(gripperRail);

  // Fingers with dark grip pads (open/close in ±X)
  const fingerGeo = new THREE.BoxGeometry(0.008, 0.013, 0.044);
  const fingerMat = mkMat(0xdbeafe, 0x3b6ea8, 0.32, 0.35, 0.5);
  const padMat = mkMat(0x0b1220, 0x05080f, 0.2, 0.9, 0.1);

  const leftFinger = new THREE.Mesh(fingerGeo, fingerMat);
  leftFinger.position.set(-0.028, 0, 0.146);
  leftFinger.castShadow = true;
  const leftPad = new THREE.Mesh(new THREE.BoxGeometry(0.003, 0.013, 0.028), padMat);
  leftPad.position.set(0.0045, 0, 0.003);
  leftFinger.add(leftPad);
  gripperAssembly.add(leftFinger);

  const rightFinger = new THREE.Mesh(fingerGeo, fingerMat);
  rightFinger.position.set(0.028, 0, 0.146);
  rightFinger.castShadow = true;
  const rightPad = new THREE.Mesh(new THREE.BoxGeometry(0.003, 0.013, 0.028), padMat);
  rightPad.position.set(-0.0045, 0, 0.003);
  rightFinger.add(rightPad);
  gripperAssembly.add(rightFinger);

  const camera = new THREE.Group();
  camera.position.set(CAMERA_MOUNT.x, CAMERA_MOUNT.y, CAMERA_MOUNT.z);
  const housing = new THREE.Mesh(new THREE.BoxGeometry(0.028, 0.016, 0.014), darkMetal);
  housing.position.z = -0.011;
  const bezel = new THREE.Mesh(new THREE.CylinderGeometry(0.007, 0.007, 0.004, 24), steel);
  bezel.rotation.x = Math.PI / 2;
  bezel.position.z = -0.002;
  const lens = new THREE.Mesh(new THREE.CircleGeometry(0.0055, 24), cyanGlow);
  lens.position.z = 0.0002;
  camera.add(housing, bezel, lens);
  gripperAssembly.add(camera);

  // TF-Luna single-point LiDAR — mounted on the arm opposite the camera, beam along +Z.
  const tfLuna = new THREE.Group();
  tfLuna.name = 'tf_luna';
  tfLuna.position.set(TF_LUNA_MOUNT.x, TF_LUNA_MOUNT.y, TF_LUNA_MOUNT.z);
  const tfHousing = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.016, 0.016), darkMetal);
  tfHousing.position.z = -0.012;
  const tfBezel = new THREE.Mesh(new THREE.CylinderGeometry(0.0065, 0.0065, 0.004, 24), steel);
  tfBezel.rotation.x = Math.PI / 2;
  tfBezel.position.z = -0.002;
  const tfLens = new THREE.Mesh(new THREE.CircleGeometry(0.005, 24), cyanGlow);
  tfLens.name = 'tf_luna_lens';
  tfLens.position.z = 0.0002;
  const tfRim = new THREE.Mesh(new THREE.TorusGeometry(0.0068, 0.001, 8, 24), cyanGlow);
  tfRim.position.z = 0.001;
  tfLuna.add(tfHousing, tfBezel, tfLens, tfRim);
  gripperAssembly.add(tfLuna);

  group.add(gripperAssembly);

  // ── 10. VISUAL ACCENTS — ground glow ring ────────────────────────────────
  const glowRing = new THREE.Mesh(
    new THREE.RingGeometry(0.295, 0.312, 64),
    new THREE.MeshBasicMaterial({ color: 0x4c9aff, transparent: true, opacity: 0.35, side: THREE.DoubleSide, depthWrite: false })
  );
  glowRing.position.z = 0.0035;
  group.add(glowRing);

  const glowRingInner = new THREE.Mesh(
    new THREE.RingGeometry(0.278, 0.283, 64),
    new THREE.MeshBasicMaterial({ color: 0x7dd3fc, transparent: true, opacity: 0.22, side: THREE.DoubleSide, depthWrite: false })
  );
  glowRingInner.position.z = 0.0035;
  group.add(glowRingInner);

  // Shadows on all solid parts, except the flat glow rings.
  group.traverse((child) => {
    if (child instanceof THREE.Mesh && child !== glowRing && child !== glowRingInner) {
      child.castShadow = true;
      child.receiveShadow = true;
    }
  });

  return {
    group,
    parts: {
      body,
      wheels,
      gripper: { left: leftFinger, right: rightFinger },
      gripperAssembly,
      carriage,
      tiltServo: servoMesh as any,
      laserSensors,
      ultraSensors,
      lineSensors,
      headingArrow,
    },
  };
}

// ─── Actuator update functions ────────────────────────────────────────────────

export function updateGripper(open: boolean, parts: RobotModelParts) {
  const gap = open ? 0.028 : 0.004;
  parts.gripper.left.position.x = -gap;
  parts.gripper.right.position.x = gap;
}

export function updateTiltServo(angle: number, parts: RobotModelParts) {
  // 0° = arm up (+Z vertical), 90° = arm forward (+Y), 180° = arm down (-Z)
  parts.gripperAssembly.rotation.x = -(angle * Math.PI) / 180;
}

export function updateLifter(height: number, parts: RobotModelParts) {
  const z = pivotHeight(height);
  parts.carriage.position.z = z;
  parts.gripperAssembly.position.z = z;
}

export function updateLineSensors(
  readings: { line_left: number; line_center: number; line_right: number },
  parts: RobotModelParts
) {
  const threshold = 512;
  [readings.line_left, readings.line_center, readings.line_right].forEach((v, i) => {
    const m = parts.lineSensors[i].material as THREE.MeshStandardMaterial;
    // Firmware polarity: raw ADC above threshold means the sensor sees the dark line.
    const on = v > threshold;
    m.emissiveIntensity = on ? 1.2 : 0.45;
    m.color.setHex(on ? 0xffffff : 0xffcc00);
  });
}

export function updateWheelRotation(
  speed: number | [number, number, number],
  parts: RobotModelParts,
  dt: number = 1 / 30
) {
  const wheelRadiusMm = 45;
  parts.wheels.forEach((w, i) => {
    const linear = Array.isArray(speed) ? speed[i] ?? 0 : speed;
    const angular = linear / wheelRadiusMm; // rad/s
    w.rotation.y += angular * Math.max(0, Math.min(dt, 0.2));
  });
}
