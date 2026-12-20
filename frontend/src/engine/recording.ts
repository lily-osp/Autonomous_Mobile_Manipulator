import type { TwinState } from '../types/twin';
import type { SensorReadings } from '../types';

export interface RecordingFrame {
  t: number;          // timestamp ms
  x: number;          // mm
  y: number;          // mm
  heading: number;    // deg
  sensors: SensorReadings;
  gripperOpen: boolean;
  tiltAngle: number;
  lifterHeight: number;
  aiMode: string;
}

export interface Recording {
  version?: 1;
  name: string;
  startedAt: string;
  frames: RecordingFrame[];
  duration: number;   // ms
  sampleRate: number; // Hz
}

const SENSOR_KEYS: (keyof SensorReadings)[] = ['laser_left_front','laser_left_back','laser_right_front','laser_right_back',
  'laser_back_left','laser_back_right','ultra_front_left','ultra_front_right','line_left','line_center','line_right','tf_luna_distance'];
function object(value: unknown): value is Record<string,unknown> { return typeof value==='object' && value!==null && !Array.isArray(value); }
function finite(value: unknown): value is number { return typeof value==='number' && Number.isFinite(value); }
export function validateRecording(value: unknown): Recording | null {
  if (!object(value) || (value.version!==undefined && value.version!==1) || typeof value.name!=='string' ||
    !value.name.trim() || typeof value.startedAt!=='string' || !Number.isFinite(Date.parse(value.startedAt)) ||
    !finite(value.duration) || value.duration<0 || !finite(value.sampleRate) || value.sampleRate<=0 ||
    !Array.isArray(value.frames)) return null;
  const frames: RecordingFrame[]=[];
  let previous=-Infinity;
  for (const f of value.frames) {
    if (!object(f) || !finite(f.t) || f.t<0 || f.t<previous || f.t>value.duration ||
      ![f.x,f.y,f.heading,f.tiltAngle,f.lifterHeight].every(finite) || typeof f.gripperOpen!=='boolean' ||
      typeof f.aiMode!=='string' || !object(f.sensors) || !SENSOR_KEYS.every(key=>finite(f.sensors && (f.sensors as Record<string,unknown>)[key])) ||
      !Object.values(f.sensors).every(finite)) return null;
    previous=f.t;
    frames.push({...f,sensors:{...f.sensors}} as unknown as RecordingFrame);
  }
  return {version:1,name:value.name,startedAt:value.startedAt,frames,duration:value.duration,sampleRate:value.sampleRate};
}
export class SessionRecorder {
  private frames: RecordingFrame[]=[];
  private startTime=0;
  private startedAt='';
  private name='';
  private recording=false;
  constructor(private sampleRate=10) {
    if (!Number.isFinite(sampleRate) || sampleRate<=0) throw new RangeError('Invalid sample rate');
  }
  start(name=`rec_${Date.now()}`): string {
    if (this.recording) return this.name;
    if (!name.trim()) throw new RangeError('Empty recording name');
    this.name=name; this.frames=[]; this.startTime=performance.now(); this.startedAt=new Date().toISOString();
    this.recording=true; return this.name;
  }
  stop(): Recording | null {
    if (!this.recording) return null;
    this.recording=false;
    return {version:1,name:this.name,startedAt:this.startedAt,frames:this.frames.map(f=>({...f,sensors:{...f.sensors}})),
      duration:Math.max(performance.now()-this.startTime,this.frames[this.frames.length-1]?.t ?? 0),sampleRate:this.sampleRate};
  }
  addFrame(state: TwinState,sensors: SensorReadings) {
    if (!this.recording) return;
    const frame: RecordingFrame={t:Math.max(0,performance.now()-this.startTime),x:state.position.x,y:state.position.y,
      heading:state.heading,sensors:{...sensors},gripperOpen:state.gripperOpen,tiltAngle:state.tiltAngle,
      lifterHeight:state.lifterHeight,aiMode:state.mode};
    if (![frame.t,frame.x,frame.y,frame.heading,frame.tiltAngle,frame.lifterHeight,...Object.values(sensors)].every(Number.isFinite))
      throw new RangeError('Non-finite recording frame');
    this.frames.push(frame);
  }
  isRecording() { return this.recording; }
  getFrameCount() { return this.frames.length; }
}
const STORAGE_KEY='amm-twin-recordings';
function persist(recordings: Recording[]): boolean {
  try { localStorage.setItem(STORAGE_KEY,JSON.stringify({version:1,recordings})); return true; }
  catch { return false; }
}
export function saveRecording(recording: Recording): boolean {
  const valid=validateRecording(recording); if (!valid) return false;
  const all=loadAllRecordings(); all.push(valid); return persist(all.slice(-20));
}
export function loadAllRecordings(): Recording[] {
  try {
    const raw=localStorage.getItem(STORAGE_KEY); if (!raw) return [];
    const data: unknown=JSON.parse(raw);
    const entries=Array.isArray(data)?data:object(data) && data.version===1 && Array.isArray(data.recordings)?data.recordings:[];
    return entries.map(validateRecording).filter((r): r is Recording=>r!==null).slice(-20);
  } catch { return []; }
}
export function deleteRecording(name: string): boolean { return persist(loadAllRecordings().filter(r=>r.name!==name)); }
export function exportRecording(recording: Recording): string {
  const valid=validateRecording(recording); if (!valid) throw new TypeError('Invalid recording');
  return JSON.stringify(valid,null,2);
}
export function importRecording(json: string): Recording | null {
  try { return validateRecording(JSON.parse(json)); } catch { return null; }
}
