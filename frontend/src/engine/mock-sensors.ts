import * as THREE from 'three';
import type { KinematicState } from './physics';
import { SENSOR_MOUNTS, TF_LUNA_MOUNT, armMountPose, localToWorld, worldDirFromBearing, type SensorMount } from './sensor-layout';

export interface MockSensorData {
  laser_left_front: number;
  laser_left_back: number;
  laser_right_front: number;
  laser_right_back: number;
  laser_back_left: number;
  laser_back_right: number;
  ultra_front_left: number;
  ultra_front_right: number;
  line_left: number;
  line_center: number;
  line_right: number;
  tf_luna_distance: number;
  imu_heading: number;
  imu_pitch: number;
  imu_roll: number;
}

export interface SensorAttitude { tiltAngle?: number; lifterHeight?: number; }

export interface NoiseConfig {
  laserSigma: number;
  ultraSigma: number;
  lineFlipProb: number;
  dropoutProb: number;
  headingDriftDegPerSec: number;
  ultraCrosstalkThreshold: number;
  ultraCrosstalkInfluence: number;
}

const DEFAULT_NOISE: NoiseConfig = {
  laserSigma: 15,
  ultraSigma: 30,
  lineFlipProb: 0.02,
  dropoutProb: 0.02,
  headingDriftDegPerSec: 0.5,
  ultraCrosstalkThreshold: 200,
  ultraCrosstalkInfluence: 0.15,
};

let noiseConfig: NoiseConfig = { ...DEFAULT_NOISE };
let resetGeneration = 0;
export function setNoiseConfig(cfg: Partial<NoiseConfig>) {
  for (const [key,value] of Object.entries(cfg)) {
    if (!Number.isFinite(value) || value! < 0) throw new RangeError('Invalid sensor noise');
    if ((key === 'dropoutProb' || key === 'lineFlipProb') && value! > 1) throw new RangeError('Invalid probability');
  }
  noiseConfig = { ...noiseConfig,...cfg };
}
export function resetNoiseConfig() { noiseConfig={...DEFAULT_NOISE}; resetGeneration++; }
function gaussian(sigma: number): number {
  return sigma*Math.sqrt(-2*Math.log(Math.max(Number.EPSILON,Math.random())))*Math.cos(2*Math.PI*Math.random());
}
function noisy(value: number,sigma: number,max: number): number {
  if (Math.random()<noiseConfig.dropoutProb) return max;
  return Math.round(Math.max(0,Math.min(max,value+gaussian(sigma))));
}
export class MockSensorGenerator {
  private obstacleMeshes: THREE.Mesh[] = [];
  private lineMeshes: THREE.Mesh[] = [];
  private drift = 0;
  private gyroBias = 0;
  private biasWalk = 0;
  private previousVelocity: {x:number;y:number} | null = null;
  private lastTime: number | null = null;
  private generation = resetGeneration;

  setObstacleMeshes(meshes: THREE.Mesh[]) { this.obstacleMeshes=meshes; }
  setLineMeshes(meshes: THREE.Mesh[]) { this.lineMeshes=meshes; }
  reset() {
    this.drift=0; this.gyroBias=gaussian(0.3); this.biasWalk=0;
    this.previousVelocity=null; this.lastTime=null; this.generation=resetGeneration;
  }
  constructor() { this.reset(); }
  private origin(mount: Readonly<SensorMount>,state: KinematicState): THREE.Vector3 {
    const offset=localToWorld(mount.x,mount.y,state.heading);
    return new THREE.Vector3(state.x*0.001+offset.x,state.y*0.001+offset.y,mount.z);
  }
  private range(mount: Readonly<SensorMount>,state: KinematicState,spread: number): number {
    let closest=mount.maxRange;
    const rays=spread===0?1:5;
    const origin=this.origin(mount,state);
    for (let i=0;i<rays;i++) {
      const offset=rays===1?0:(i/(rays-1)-0.5)*spread;
      const dir=worldDirFromBearing(mount.bearingDeg+offset,state.heading);
      const ray=new THREE.Raycaster(origin,new THREE.Vector3(dir.x,dir.y,0),0,mount.maxRange*0.001);
      const hit=ray.intersectObjects(this.obstacleMeshes,false)[0];
      if (hit) closest=Math.min(closest,hit.distance*1000);
    }
    return closest;
  }
  generate(state: KinematicState,_scene?: THREE.Scene,dt?: number,attitude?: SensorAttitude): MockSensorData {
    if (this.generation!==resetGeneration) this.reset();
    if (dt !== undefined && (!Number.isFinite(dt) || dt < 0)) throw new RangeError('Invalid sensor timestep');
    const now=performance.now();
    const step=dt ?? (this.lastTime===null?0:Math.max(0,(now-this.lastTime)/1000));
    this.lastTime=now;
    for (const mesh of [...this.obstacleMeshes,...this.lineMeshes]) mesh.updateWorldMatrix(true,true);
    const result: Record<string,number> = {};
    for (const [key,mount] of Object.entries(SENSOR_MOUNTS)) {
      if (key.startsWith('line_')) {
        const ray=new THREE.Raycaster(this.origin(mount,state),new THREE.Vector3(0,0,-1),0,0.1);
        const hit=ray.intersectObjects([...this.lineMeshes,...this.obstacleMeshes],false)[0];
        let onLine=false;
        if (hit && hit.object instanceof THREE.Mesh) {
          const mats=Array.isArray(hit.object.material)?hit.object.material:[hit.object.material];
          const mat=mats[hit.face?.materialIndex ?? 0] as THREE.MeshStandardMaterial;
          onLine=!!mat?.color && mat.color.getHSL({h:0,s:0,l:0}).l<0.3;
        }
        if (Math.random()<noiseConfig.lineFlipProb) onLine=!onLine;
        result[key]=onLine?Math.round(900+Math.random()*123):Math.round(180+Math.random()*40);
      } else {
        const us=key.startsWith('ultra_');
        result[key]=noisy(this.range(mount,state,us?12:3),
          us?noiseConfig.ultraSigma:noiseConfig.laserSigma,mount.maxRange);
      }
    }
    // TF-Luna is mounted on the tilting gripper assembly alongside the camera.
    const arm = armMountPose(state, TF_LUNA_MOUNT,
      attitude?.tiltAngle ?? 90, attitude?.lifterHeight ?? 50);
    const tfOrigin = new THREE.Vector3(arm.x * 0.001, arm.y * 0.001, arm.z * 0.001);
    const tfDir = new THREE.Vector3(arm.forward.x, arm.forward.y, arm.forward.z).normalize();
    const tfRay = new THREE.Raycaster(tfOrigin, tfDir, 0, TF_LUNA_MOUNT.maxRangeMm * 0.001);
    const tfHit = tfRay.intersectObjects(this.obstacleMeshes, false)[0];
    const tfRange = tfHit ? Math.min(TF_LUNA_MOUNT.maxRangeMm, tfHit.distance * 1000) : TF_LUNA_MOUNT.maxRangeMm;
    result.tf_luna_distance = noisy(tfRange, noiseConfig.laserSigma, TF_LUNA_MOUNT.maxRangeMm);
    if (result.ultra_front_left<noiseConfig.ultraCrosstalkThreshold && result.ultra_front_right<noiseConfig.ultraCrosstalkThreshold) {
      const delta=Math.abs(result.ultra_front_left-result.ultra_front_right)*noiseConfig.ultraCrosstalkInfluence;
      for (const key of ['ultra_front_left','ultra_front_right'])
        result[key]=Math.round(Math.max(0,Math.min(4000,result[key]+(Math.random()<0.5?-delta:delta))));
    }
    this.biasWalk+=gaussian(0.01)*Math.sqrt(step);
    this.drift+=(this.gyroBias+this.biasWalk+noiseConfig.headingDriftDegPerSec)*step+gaussian(0.05)*Math.sqrt(step);
    const ax=step>0 && this.previousVelocity?(state.vx-this.previousVelocity.x)/step:0;
    const ay=step>0 && this.previousVelocity?(state.vy-this.previousVelocity.y)/step:0;
    this.previousVelocity={x:state.vx,y:state.vy};
    // Mount frame: +Y forward acceleration tilts pitch; +X right acceleration tilts roll.
    return {...result,imu_heading:((state.heading+this.drift)%360+360)%360,
      imu_pitch:Math.atan2(ay,9810)*180/Math.PI,imu_roll:Math.atan2(ax,9810)*180/Math.PI} as unknown as MockSensorData;
  }
}
