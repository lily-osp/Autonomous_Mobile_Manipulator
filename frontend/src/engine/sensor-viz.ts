import * as THREE from 'three';
import { SENSOR_MOUNTS, TF_LUNA_MOUNT, localDirFromBearing, type SensorMount } from './sensor-layout';
export interface SensorArcMesh {
  group: THREE.Group;
  arc: THREE.Line;
  hitPoint: THREE.Mesh;
  distance: number;
}
export interface TfLunaRay { group: THREE.Group; line: THREE.Line; hitPoint: THREE.Mesh; }
function beam(mount: Readonly<SensorMount>,color: number): SensorArcMesh {
  const group=new THREE.Group(); group.position.set(mount.x,mount.y,mount.z);
  group.userData.bearingDeg=mount.bearingDeg;
  const arc=new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(),new THREE.Vector3()]),
    new THREE.LineBasicMaterial({color,transparent:true,opacity:0.5}));
  const hitPoint=new THREE.Mesh(new THREE.SphereGeometry(0.015,8,8),
    new THREE.MeshStandardMaterial({color,emissive:color,emissiveIntensity:0.5}));
  group.add(arc,hitPoint);
  const result={group,arc,hitPoint,distance:mount.maxRange};
  setDistance(result,mount.maxRange,mount.bearingDeg,color);
  return result;
}
function setDistance(beam: SensorArcMesh,distMm: number,bearing: number,color: number) {
  const dir=localDirFromBearing(bearing),x=dir.x*distMm*0.001,y=dir.y*distMm*0.001;
  const positions=beam.arc.geometry.getAttribute('position') as THREE.BufferAttribute;
  positions.setXYZ(0,0,0,0); positions.setXYZ(1,x,y,0); positions.needsUpdate=true;
  beam.arc.geometry.computeBoundingSphere(); beam.hitPoint.position.set(x,y,0); beam.distance=distMm;
  (beam.arc.material as THREE.LineBasicMaterial).color.setHex(color);
  const mat=beam.hitPoint.material as THREE.MeshStandardMaterial;
  mat.color.setHex(color); mat.emissive.setHex(color);
}
function createBeams(prefix: string,color: number) {
  return new Map(Object.entries(SENSOR_MOUNTS).filter(([key])=>key.startsWith(prefix))
    .map(([key,mount])=>[key,beam(mount,color)]));
}
export function createLaserArcs(): Map<string,SensorArcMesh> { return createBeams('laser_',0x00cc66); }
export function createUltrasonicCones(): Map<string,SensorArcMesh> { return createBeams('ultra_',0x4488ff); }
export function updateSensorArcs(sensors: Record<string,number>,arcs: Map<string,SensorArcMesh>,
  maxRange: number,_hitPoints?: Map<string,THREE.Mesh>) {
  for (const [key,value] of Object.entries(sensors)) {
    const arc=arcs.get(key),mount=SENSOR_MOUNTS[key as keyof typeof SENSOR_MOUNTS];
    if (!arc || !mount) continue;
    const max=Math.min(maxRange,mount.maxRange),distance=Number.isFinite(value)?Math.max(0,Math.min(max,value)):max;
    const ratio=distance/max,color=ratio<0.15?0xff2222:ratio<0.3?0xff8800:0x00cc66;
    setDistance(arc,distance,mount.bearingDeg,color);
  }
}
export function createTfLunaRay(): TfLunaRay {
  // Parented to the tilting gripper assembly; beam runs along local +Z.
  const group = new THREE.Group();
  group.position.set(TF_LUNA_MOUNT.x, TF_LUNA_MOUNT.y, TF_LUNA_MOUNT.z);
  const length = TF_LUNA_MOUNT.maxRangeMm * 0.001;
  const line = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 0, length)]),
    new THREE.LineBasicMaterial({ color: 0xff00ff, transparent: true, opacity: 0.55 })
  );
  const hitPoint = new THREE.Mesh(
    new THREE.SphereGeometry(0.012, 8, 8),
    new THREE.MeshStandardMaterial({ color: 0xff00ff, emissive: 0xff00ff, emissiveIntensity: 0.6 })
  );
  hitPoint.position.set(0, 0, length);
  group.add(line, hitPoint);
  return { group, line, hitPoint };
}
export function updateTfLunaRay(tf: TfLunaRay, distMm: number) {
  const max = TF_LUNA_MOUNT.maxRangeMm;
  const distance = Number.isFinite(distMm) ? Math.max(0, Math.min(max, distMm)) : max;
  const length = distance * 0.001;
  const positions = tf.line.geometry.getAttribute('position') as THREE.BufferAttribute;
  positions.setXYZ(0, 0, 0, 0);
  positions.setXYZ(1, 0, 0, length);
  positions.needsUpdate = true;
  tf.line.geometry.computeBoundingSphere();
  tf.hitPoint.position.set(0, 0, length);
  const ratio = distance / max;
  const color = ratio < 0.15 ? 0xff2222 : ratio < 0.3 ? 0xff8800 : 0xff00ff;
  (tf.line.material as THREE.LineBasicMaterial).color.setHex(color);
  const mat = tf.hitPoint.material as THREE.MeshStandardMaterial;
  mat.color.setHex(color);
  mat.emissive.setHex(color);
}
export function addLaserArcsToScene(arcs: Map<string,SensorArcMesh>,parent: THREE.Object3D) {
  arcs.forEach(arc=>parent.add(arc.group));
}
export function addUltrasonicConesToScene(cones: Map<string,SensorArcMesh>,parent: THREE.Object3D) {
  addLaserArcsToScene(cones,parent);
}
export function disposeSensorArcs(arcs: Map<string,SensorArcMesh>) {
  arcs.forEach(beam=>{
    beam.group.removeFromParent(); beam.arc.geometry.dispose(); beam.hitPoint.geometry.dispose();
    (beam.arc.material as THREE.Material).dispose(); (beam.hitPoint.material as THREE.Material).dispose();
  }); arcs.clear();
}
