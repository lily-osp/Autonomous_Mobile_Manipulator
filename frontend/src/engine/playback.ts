import { validateRecording, type Recording, type RecordingFrame } from './recording';

export type PlaybackState = 'idle' | 'playing' | 'paused';

export interface PlaybackProgress {
  state: PlaybackState;
  currentTime: number;    // ms
  totalTime: number;      // ms
  frameIndex: number;
  totalFrames: number;
  speed: number;          // multiplier
  progress: number;       // 0-1
}

export class PlaybackEngine {
  private recording: Recording | null=null;
  private playbackState: PlaybackState='idle';
  private frameIndex=0;
  private elapsed=0;
  private speed=1;
  private lastTick=0;
  private animFrame: number | null=null;
  private onFrame: ((frame: RecordingFrame,progress: PlaybackProgress)=>void) | null=null;
  private onComplete: (()=>void) | null=null;
  load(recording: Recording) {
    const valid=validateRecording(recording);
    if (!valid) throw new TypeError('Invalid recording');
    this.stop(); this.recording=valid;
  }
  play(onFrame: (frame: RecordingFrame,progress: PlaybackProgress)=>void,onComplete?: ()=>void) {
    if (!this.recording) return;
    this.onFrame=onFrame; this.onComplete=onComplete ?? null;
    if (this.playbackState==='playing') return;
    if (this.elapsed>=this.recording.duration) {this.elapsed=0;this.frameIndex=0;}
    this.start();
  }
  private start() {
    if (!this.recording || this.playbackState==='playing') return;
    this.playbackState='playing'; this.lastTick=performance.now(); this.tick();
  }
  pause() {
    if (this.playbackState!=='playing') return;
    this.playbackState='paused'; this.cancel();
  }
  resume() { if(this.playbackState==='paused') this.start(); }
  private cancel() { if(this.animFrame!==null) cancelAnimationFrame(this.animFrame); this.animFrame=null; }
  stop() {
    this.cancel(); this.playbackState='idle'; this.frameIndex=0; this.elapsed=0; this.onFrame=null; this.onComplete=null;
  }
  seek(timeMs: number) {
    if (!Number.isFinite(timeMs)) throw new RangeError('Invalid seek time');
    if (!this.recording) return;
    this.elapsed=Math.max(0,Math.min(this.recording.duration,timeMs)); this.frameIndex=0;
    this.advance(); this.lastTick=performance.now(); this.emit();
  }
  seekPercent(pct: number) {
    if (!Number.isFinite(pct)) throw new RangeError('Invalid seek percentage');
    if (this.recording) this.seek(Math.max(0,Math.min(1,pct))*this.recording.duration);
  }
  setSpeed(speed: number) { if(Number.isFinite(speed)) this.speed=Math.max(0.25,Math.min(4,speed)); }
  getSpeed() { return this.speed; }
  getState() { return this.playbackState; }
  getProgress(): PlaybackProgress {
    const duration=this.recording?.duration ?? 0;
    return {state:this.playbackState,currentTime:this.elapsed,totalTime:duration,frameIndex:this.frameIndex,
      totalFrames:this.recording?.frames.length ?? 0,speed:this.speed,progress:duration>0?this.elapsed/duration:0};
  }
  private advance() {
    const frames=this.recording!.frames;
    while(this.frameIndex+1<frames.length && frames[this.frameIndex+1].t<=this.elapsed) this.frameIndex++;
  }
  private emit() {
    const frame=this.recording?.frames[this.frameIndex];
    if(frame) this.onFrame?.({...frame,sensors:{...frame.sensors}},this.getProgress());
  }
  private tick=()=>{
    this.animFrame=null;
    if(this.playbackState!=='playing' || !this.recording) return;
    const now=performance.now(); this.elapsed=Math.min(this.recording.duration,this.elapsed+Math.max(0,now-this.lastTick)*this.speed);
    this.lastTick=now; this.advance();
    const complete=this.elapsed>=this.recording.duration || this.recording.frames.length===0;
    if(complete) this.playbackState='idle';
    this.emit();
    if(complete) { this.onComplete?.(); return; }
    if(this.playbackState==='playing' && this.animFrame===null) this.animFrame=requestAnimationFrame(this.tick);
  };
}

export interface PlaybackAnalysis {
  totalDistance: number;      // mm
  totalTime: number;         // ms
  avgSpeed: number;          // mm/s
  maxSpeed: number;          // mm/s
  turns: number;
  sensorMinima: Record<string, number>;
}

export function analyzeRecording(recording: Recording): PlaybackAnalysis {
  const valid=validateRecording(recording);
  if (!valid) throw new TypeError('Invalid recording');
  const frames=valid.frames,sensorMinima: Record<string,number>={};
  let totalDist=0,maxSpeed=0,turnAngle=0;
  for (let i=0;i<frames.length;i++) {
    for (const [key,value] of Object.entries(frames[i].sensors)) {
      if (Number.isFinite(value)) sensorMinima[key]=Math.min(sensorMinima[key] ?? Infinity,value);
    }
    if(i===0) continue;
    const prev=frames[i-1],curr=frames[i],distance=Math.hypot(curr.x-prev.x,curr.y-prev.y);
    totalDist+=distance;
    const dt=(curr.t-prev.t)/1000; if(dt>0) maxSpeed=Math.max(maxSpeed,distance/dt);
    turnAngle+=Math.abs(((curr.heading-prev.heading)%360+540)%360-180);
  }
  // One turn is 90 degrees of accumulated absolute wrapped heading change.
  const duration=frames.length>0?frames[frames.length-1].t-frames[0].t:0;
  return {totalDistance:Math.round(totalDist),totalTime:duration,avgSpeed:duration>0?Math.round(totalDist*1000/duration):0,
    maxSpeed:Math.round(maxSpeed),turns:Math.floor(turnAngle/90),sensorMinima};
}
