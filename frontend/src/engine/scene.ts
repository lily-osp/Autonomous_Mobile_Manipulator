// Three.js scene setup — renderer, camera, lighting, ground, controls

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

export interface TwinScene {
  renderer: THREE.WebGLRenderer;
  scene: THREE.Scene;
  camera: THREE.PerspectiveCamera;
  controls: OrbitControls;
  ground: THREE.Mesh;
  gridHelper: THREE.GridHelper;
  animate: (callback: (time: number) => void) => () => void;
  resize: () => void;
  dispose: () => void;
}

export function createScene(container: HTMLElement): TwinScene {
  const width = Math.max(1, container.clientWidth);
  const height = Math.max(1, container.clientHeight);

  // Renderer
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: 'high-performance' });
  renderer.setSize(width, height);
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.15;
  container.appendChild(renderer.domElement);

  // Scene — deep navy industrial backdrop with subtle depth fog.
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x070d1a);
  scene.fog = new THREE.Fog(0x070d1a, 14, 38);

  // Camera — Z-up world (ROS2 convention): XY is the floor, +Z is up.
  const camera = new THREE.PerspectiveCamera(46, width / height, 0.05, 80);
  camera.up.set(0, 0, 1);
  camera.position.set(2.8, 5.8, 3.1);
  camera.lookAt(0, 0, 0.22);

  // Controls
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.075;
  controls.rotateSpeed = 0.8;
  controls.zoomSpeed = 0.8;
  controls.minDistance = 1.3;
  controls.maxDistance = 18;
  controls.maxPolarAngle = Math.PI / 1.95;
  controls.target.set(0, 0, 0.22);
  controls.update();

  // Lighting — cool ambient + strong key for crisp shadows + blue rim/fill.
  const hemi = new THREE.HemisphereLight(0x9bb8ff, 0x0a1020, 1.15);
  scene.add(hemi);

  const ambient = new THREE.AmbientLight(0x9db8ff, 0.55);
  scene.add(ambient);

  const key = new THREE.DirectionalLight(0xffffff, 2.5);
  key.position.set(4.5, 5.5, 7.5);
  key.castShadow = true;
  key.shadow.mapSize.set(2048, 2048);
  key.shadow.camera.near = 0.5;
  key.shadow.camera.far = 30;
  key.shadow.camera.left = -7;
  key.shadow.camera.right = 7;
  key.shadow.camera.top = 7;
  key.shadow.camera.bottom = -7;
  key.shadow.bias = -0.0004;
  key.shadow.normalBias = 0.02;
  scene.add(key);

  const fill = new THREE.DirectionalLight(0x6ea8ff, 1.15);
  fill.position.set(-5, -4, 4);
  scene.add(fill);

  const rim = new THREE.PointLight(0x3b82f6, 18, 14, 1.8);
  rim.position.set(-2.5, 2.5, 3.2);
  scene.add(rim);

  // Ground plane — 10x10m arena in XY.
  const groundGeo = new THREE.PlaneGeometry(10, 10);
  const groundMat = new THREE.MeshStandardMaterial({
    color: 0x0c1628,
    roughness: 0.82,
    metalness: 0.22,
  });
  const ground = new THREE.Mesh(groundGeo, groundMat);
  ground.position.z = -0.002;
  ground.receiveShadow = true;
  scene.add(ground);

  // Subtle outer arena ring.
  const arenaRing = new THREE.Mesh(
    new THREE.RingGeometry(4.82, 4.88, 96),
    new THREE.MeshBasicMaterial({ color: 0x4c9aff, transparent: true, opacity: 0.28, side: THREE.DoubleSide, depthWrite: false })
  );
  arenaRing.position.z = 0.001;
  scene.add(arenaRing);

  // Grid — 0.5m cells with brighter 1m major divisions.
  const gridHelper = new THREE.GridHelper(10, 20, 0x35609a, 0x1b3152);
  gridHelper.rotation.x = Math.PI / 2;
  gridHelper.position.z = 0.0005;
  const gridMat = gridHelper.material as THREE.LineBasicMaterial;
  gridMat.transparent = true;
  gridMat.opacity = 0.55;
  gridMat.depthWrite = false;
  scene.add(gridHelper);

  // Animation loop
  let running = true;
  const callbacks: Array<(time: number) => void> = [];
  let rafId = 0;

  function loop(time: number) {
    if (!running) return;
    controls.update();
    for (const fn of [...callbacks]) {
      if (!running) return;
      fn(time);
    }
    if (!running) return;
    renderer.render(scene, camera);
    if (running) rafId = requestAnimationFrame(loop);
  }
  rafId = requestAnimationFrame(loop);

  function animate(callback: (time: number) => void): () => void {
    if (!running) return () => {};
    callbacks.push(callback);
    return () => {
      const idx = callbacks.indexOf(callback);
      if (idx >= 0) callbacks.splice(idx, 1);
    };
  }

  function resize() {
    if (!running) return;
    const w = Math.max(1, container.clientWidth);
    const h = Math.max(1, container.clientHeight);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
  }

  window.addEventListener('resize', resize);
  function dispose() {
    if (!running) return;
    running = false;
    cancelAnimationFrame(rafId);
    callbacks.length = 0;
    window.removeEventListener('resize', resize);
    controls.dispose();
    const geometries = new Set<THREE.BufferGeometry>();
    const materials = new Set<THREE.Material>();
    const textures = new Set<THREE.Texture>();
    scene.traverse(object => {
      const renderable = object as THREE.Mesh;
      if (renderable.geometry) geometries.add(renderable.geometry);
      if (renderable.material) {
        for (const mat of Array.isArray(renderable.material) ? renderable.material : [renderable.material]) {
          materials.add(mat);
          for (const value of Object.values(mat)) if (value instanceof THREE.Texture) textures.add(value);
        }
      }
      if (object instanceof THREE.InstancedMesh) object.dispose();
      if (object instanceof THREE.Light && 'shadow' in object)
        (object as THREE.DirectionalLight).shadow?.dispose();
    });
    if (scene.background instanceof THREE.Texture) textures.add(scene.background);
    if (scene.environment) textures.add(scene.environment);
    geometries.forEach(g => g.dispose()); materials.forEach(m => m.dispose()); textures.forEach(t => t.dispose());
    scene.clear(); renderer.dispose(); renderer.domElement.remove();
  }

  return { renderer, scene, camera, controls, ground, gridHelper, animate, resize, dispose };
}
