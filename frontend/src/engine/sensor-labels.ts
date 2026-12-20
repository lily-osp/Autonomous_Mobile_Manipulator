// Camera frustum wireframe + sensor distance labels

import * as THREE from 'three';

import { CAMERA_MOUNT } from './sensor-layout';

export function createCameraFrustum(): THREE.Group {
  const group = new THREE.Group();
  const { x, y, z, fovDeg, verticalFovDeg, maxRangeMm } = CAMERA_MOUNT;
  group.position.set(x, y, z);
  const length = maxRangeMm / 1000;
  const w = length * Math.tan(fovDeg * Math.PI / 360);
  const h = length * Math.tan(verticalFovDeg * Math.PI / 360);
  const corners = [[-w, -h], [w, -h], [w, h], [-w, h]].map(([u, v]) => new THREE.Vector3(u, v, length));
  const points = corners.flatMap((corner, i) => [new THREE.Vector3(), corner, corner, corners[(i + 1) % 4]]);
  group.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(points),
    new THREE.LineBasicMaterial({ color: 0xffb761, transparent: true, opacity: 0.45, depthWrite: false })));
  return group;
}

interface LabelState { canvas: HTMLCanvasElement; texture: THREE.CanvasTexture; text: string; color: number; }
const labels=new WeakMap<THREE.Sprite,LabelState>();
function redraw(state: LabelState,text: string,color: number) {
  const ctx=state.canvas.getContext('2d');
  if (!ctx) throw new Error('Canvas 2D context unavailable');
  ctx.clearRect(0,0,128,32); ctx.beginPath();
  ctx.fillStyle='rgba(22, 22, 22, 0.8)'; ctx.roundRect(0,0,128,32,4); ctx.fill();
  ctx.fillStyle=`#${color.toString(16).padStart(6,'0')}`; ctx.font='600 18px IBM Plex Mono, monospace';
  ctx.textAlign='center'; ctx.textBaseline='middle'; ctx.fillText(text,64,16);
  state.text=text; state.color=color; state.texture.needsUpdate=true;
}
export function createSensorLabel(text: string,position: THREE.Vector3,color=0xf4f4f4): THREE.Sprite {
  const canvas=document.createElement('canvas'); canvas.width=128; canvas.height=32;
  const texture=new THREE.CanvasTexture(canvas); texture.minFilter=THREE.LinearFilter;
  const sprite=new THREE.Sprite(new THREE.SpriteMaterial({map:texture,transparent:true,depthTest:false}));
  const state={canvas,texture,text,color}; labels.set(sprite,state); redraw(state,text,color);
  sprite.scale.set(0.12,0.03,1); sprite.position.copy(position); return sprite;
}
export function updateSensorLabel(sprite: THREE.Sprite,distanceMm: number,maxMm: number) {
  const state=labels.get(sprite); if (!state) return;
  const distance=Number.isFinite(distanceMm)?Math.max(0,distanceMm):maxMm;
  const ratio=distance/maxMm,color=ratio<0.15?0xff2222:ratio<0.3?0xff8800:0x00cc66;
  const text=distance>=1000?`${(distance/1000).toFixed(1)}m`:`${Math.round(distance)}mm`;
  if (text!==state.text || color!==state.color) redraw(state,text,color);
}
export function disposeSensorLabel(sprite: THREE.Sprite) {
  const state=labels.get(sprite); if (!state) return;
  sprite.removeFromParent(); state.texture.dispose(); sprite.material.dispose(); labels.delete(sprite);
}
