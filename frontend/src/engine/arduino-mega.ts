import { SENSOR_MOUNTS, localDirFromBearing, worldDirFromBearing } from './sensor-layout';

export interface VffResult {
  vx: number;
  vy: number;
  omega: number;
  braking: boolean;
  forceMagnitude: number;
  sensorReadings: number[];   // surface distances (mm)
}

const SENSOR_KEYS = ['laser_left_front','laser_left_back','laser_right_front','laser_right_back',
  'laser_back_left','laser_back_right','ultra_front_left','ultra_front_right'] as const;
export function processArduinoMega(vx: number, vy: number, omega: number,
  robotX: number, robotY: number, heading: number,
  wouldCollide: (x: number,y: number)=>boolean): VffResult {
  const speed = Math.hypot(vx,vy);
  const readings = SENSOR_KEYS.map(key=>{
    const mount = SENSOR_MOUNTS[key], dir = worldDirFromBearing(mount.bearingDeg,heading);
    if (wouldCollide(robotX,robotY)) return 0;
    let last=0;
    for (let d=10;d<=mount.maxRange;d+=10) {
      if (wouldCollide(robotX+dir.x*d,robotY+dir.y*d)) {
        let lo=last,hi=d;
        for (let i=0;i<10;i++) { const mid=(lo+hi)/2;
          if (wouldCollide(robotX+dir.x*mid,robotY+dir.y*mid)) hi=mid; else lo=mid;
        }
        return hi;
      }
      last=d;
    }
    return mount.maxRange;
  });
  if (speed === 0 && omega === 0) return {vx,vy,omega,braking:false,forceMagnitude:0,sensorReadings:readings};
  let fx=0,fy=0,maxForce=0,braking=false;
  // Firmware perimeter groups: sides always; back on reverse, front on forward/strafe.
  const backward = vy < 0 && Math.abs(vy) >= Math.abs(vx);
  const rotating = speed === 0;
  SENSOR_KEYS.forEach((key,i)=>{
    const relevant = i<4 || rotating || (backward ? i<6 : i>=6);
    if (!relevant) return;
    const us = i>=6, rho0=us?500:400, critical=us?150:80, rho=Math.max(1,readings[i]);
    if (readings[i] <= critical) braking=true;
    if (rho >= rho0) return;
    const ratio=(rho0-rho)/rho0;
    const magnitude=Math.min(1,(us?3:2)*Math.pow(ratio,1.5)*(10000/(rho*rho))*(ratio>0.75?3:1));
    const dir=localDirFromBearing(SENSOR_MOUNTS[key].bearingDeg);
    fx-=dir.x*magnitude; fy-=dir.y*magnitude; maxForce=Math.max(maxForce,magnitude);
  });
  if (braking) return {vx:0,vy:0,omega:0,braking:true,forceMagnitude:maxForce,sensorReadings:readings};
  const forceLength=Math.hypot(fx,fy), factor=forceLength>1?1/forceLength:1;
  return {vx:vx+fx*factor*speed,vy:vy+fy*factor*speed,omega,braking:false,forceMagnitude:maxForce,sensorReadings:readings};
}
