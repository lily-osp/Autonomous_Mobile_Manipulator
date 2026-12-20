// Local digital-twin line follower controller (firmware polarity: raw > 512 = on line).

export interface LineSensorReadings {
  line_left: number;
  line_center: number;
  line_right: number;
}

export interface LineFollowerCommand {
  vx: number;      // mm/s robot-local (+ right)
  vy: number;      // mm/s robot-local (+ forward)
  omega: number;   // deg/s clockwise
  error: number;
  onLine: boolean;
  state: 'tracking' | 'search' | 'lost';
}

export class LineFollowerController {
  kp: number;
  ki: number;
  kd: number;
  baseSpeed: number;
  integral = 0;
  prevError = 0;
  lastErrorSign = 1;
  lostFrames = 0;

  constructor(opts?: { kp?: number; ki?: number; kd?: number; baseSpeed?: number }) {
    this.kp = opts?.kp ?? 150;
    this.ki = opts?.ki ?? 12;
    this.kd = opts?.kd ?? 8;
    this.baseSpeed = opts?.baseSpeed ?? 220;
  }

  reset() {
    this.integral = 0;
    this.prevError = 0;
    this.lastErrorSign = 1;
    this.lostFrames = 0;
  }

  static errorFor(left: boolean, center: boolean, right: boolean): number {
    if (center) {
      if (left && !right) return -0.55;
      if (right && !left) return 0.55;
      return 0;
    }
    if (left) return -1.6;
    if (right) return 1.6;
    return 0;
  }

  update(sensors: LineSensorReadings, dt: number,
    camera?: { lineVisible: boolean; lineBearingDeg: number; lineError: number }): LineFollowerCommand {
    const step = Math.max(0.001, Math.min(dt, 0.2));
    const left = sensors.line_left > 512;
    const center = sensors.line_center > 512;
    const right = sensors.line_right > 512;
    const onLine = left || center || right;
    if (!onLine) {
      if (camera?.lineVisible) {
        this.lostFrames = 0;
        const error = camera.lineError;
        if (error) this.lastErrorSign = Math.sign(error);
        return { vx: 160 * error, vy: 100, omega: Math.max(-45, Math.min(45, 1.4 * camera.lineBearingDeg)),
          error, onLine: false, state: 'search' };
      }
      this.lostFrames++;
      // Search toward the last side the line was seen on.
      const turn = this.lastErrorSign < 0 ? -55 : 55;
      const vy = this.lostFrames > 20 ? 0 : 70;
      return { vx: 0, vy, omega: this.lostFrames > 20 ? 0 : turn, error: 0, onLine: false, state: 'search' };
    }
    this.lostFrames = 0;
    const error = LineFollowerController.errorFor(left, center, right);
    if (Math.abs(error) > 0.01) this.lastErrorSign = Math.sign(error);
    this.integral = Math.max(-2, Math.min(2, this.integral + error * step));
    const derivative = (error - this.prevError) / step;
    this.prevError = error;
    const pid = this.kp * error + this.ki * this.integral + this.kd * derivative;
    // Error < 0 means line is on the left -> strafe left (negative vx).
    const vx = Math.max(-260, Math.min(260, pid));
    const vy = Math.max(70, this.baseSpeed - Math.abs(error) * 55);
    return { vx, vy, omega: 0, error, onLine: true, state: 'tracking' };
  }
}
