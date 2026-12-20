// Floor, walls, obstacles — environment visualization

import * as THREE from 'three';
import type { Obstacle } from '../types/twin';
import { ARENA_WALLS } from './collision';

export function createEnvironment(scene: THREE.Scene): THREE.Mesh[] {
  // Scale reference — 1m cubes at origin corners
  const scaleMat = new THREE.MeshStandardMaterial({ color: 0x2b4f80, emissive: 0x102447, emissiveIntensity: 0.35, roughness: 0.45, metalness: 0.4 });

  for (let i = 0; i < 4; i++) {
    const geo = new THREE.BoxGeometry(0.05, 0.05, 0.05);
    const marker = new THREE.Mesh(geo, scaleMat);
    const x = (i % 2 === 0 ? -1 : 1) * 4.5;
    const y = (i < 2 ? -1 : 1) * 4.5;
    marker.position.set(x, y, 0.025);
    marker.castShadow = true;
    scene.add(marker);
  }

  // Arena boundary walls — boxes from the shared collision geometry so they
  // render flush with the 10x10m arena edge and are raycast-visible to sensors.
  const wallMat = new THREE.MeshStandardMaterial({
    color: 0x3b6ea8,
    emissive: 0x102447,
    emissiveIntensity: 0.45,
    transparent: true,
    opacity: 0.28,
    roughness: 0.45,
    metalness: 0.25,
  });
  const edgeMat = new THREE.LineBasicMaterial({ color: 0x6fb6ff, transparent: true, opacity: 0.55 });
  const walls: THREE.Mesh[] = [];
  for (const spec of ARENA_WALLS) {
    const w = spec.width * 0.001, d = spec.depth * 0.001, h = spec.height * 0.001;
    const geo = new THREE.BoxGeometry(w, d, h);
    const wall = new THREE.Mesh(geo, wallMat);
    wall.position.set(spec.x * 0.001, spec.y * 0.001, h / 2);
    wall.receiveShadow = true;
    wall.userData.isArenaWall = true;
    wall.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo), edgeMat));
    scene.add(wall);
    walls.push(wall);
  }
  return walls;
}

export function createObstacleMesh(obstacle: Obstacle): THREE.Mesh {
  let geo: THREE.BufferGeometry;

  if (obstacle.type === 'cylinder') {
    geo = new THREE.CylinderGeometry(
      obstacle.width * 0.0005,
      obstacle.width * 0.0005,
      obstacle.height * 0.001,
      16
    );
  } else {
    geo = new THREE.BoxGeometry(obstacle.width * 0.001, obstacle.depth * 0.001, obstacle.height * 0.001);
  }

  const mat = new THREE.MeshStandardMaterial({
    color: obstacle.color ?? 0x8b4513,
    roughness: 0.7,
    transparent: true,
    opacity: 0.8,
  });

  const mesh = new THREE.Mesh(geo, mat);
  mesh.position.set(obstacle.x * 0.001, obstacle.y * 0.001, obstacle.height * 0.0005);
  if (obstacle.type === "cylinder") mesh.rotation.x = Math.PI / 2;
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

export function updateObstacles(
  scene: THREE.Scene,
  oldMeshes: THREE.Mesh[],
  newObstacles: Obstacle[]
): THREE.Mesh[] {
  // Remove old
  const geometries = new Set<THREE.BufferGeometry>();
  const materials = new Set<THREE.Material>();
  oldMeshes.forEach((m) => {
    m.removeFromParent();
    geometries.add(m.geometry);
    for (const material of Array.isArray(m.material) ? m.material : [m.material]) materials.add(material);
  });

  geometries.forEach(g => g.dispose());
  materials.forEach(m => m.dispose());

  // Add new
  const newMeshes = newObstacles.map((obs) => {
    const mesh = createObstacleMesh(obs);
    scene.add(mesh);
    return mesh;
  });

  return newMeshes;
}
