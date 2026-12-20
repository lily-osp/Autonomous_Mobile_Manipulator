// Local digital-twin wall follower controller using side IR + front ultrasonic/ToF.

export interface WallFollowerCommand {
  vx: number;
  vy: number;
  omega: number;
  state: 'tracking' | 'corner' | 'search';
  sideDistance: number;
  frontDistance: number;
}

export class TwinWallFollower {
  side: 'left' | 'right';
  targetDistance: number;
  frontStop: number;
  lostDistance: number;
  integral = 0;
  prevError = 0;
  state: 'tracking' | 'corner' | 'search' = 'tracking';

  constructor(opts?: {
    side?: 'left' | 'right';
    targetDistance?: number;
    frontStop?: number;
    lostDistance?: number;
  }) {
    this.side = opts?.side ?? 'left';
    this.targetDistance = opts?.targetDistance ?? 360;
    this.frontStop = opts?.frontStop ?? 300;
    this.lostDistance = opts?.lostDistance ?? 1250;
  }

  reset() {
    this.integral = 0;
    this.prevError = 0;
    this.state = 'tracking';
  }

  update(sensors: {
    laser_left_front: number; laser_left_back: number;
    laser_right_front: number; laser_right_back: number;
    ultra_front_left: number; ultra_front_right: number;
    tf_luna_distance?: number;
  }, dt: number): WallFollowerCommand {
    const step = Math.max(0.001, Math.min(dt, 0.2));
    const valid = (v: number | undefined, fallback: number) =>
      typeof v === 'number' && Number.isFinite(v) && v > 0 ? v : fallback;
    const sideDistance = this.side === 'left'
      ? Math.min(valid(sensors.laser_left_front, 1500), valid(sensors.laser_left_back, 1500))
      : Math.min(valid(sensors.laser_right_front, 1500), valid(sensors.laser_right_back, 1500));
    const frontDistance = Math.min(
      valid(sensors.ultra_front_left, 4000),
      valid(sensors.ultra_front_right, 4000),
      valid(sensors.tf_luna_distance, 4000)
    );

    if (frontDistance < this.frontStop) {
      this.state = 'corner';
      this.integral = 0;
      this.prevError = 0;
      // Turn away from the wall we follow.
      const omega = this.side === 'left' ? 80 : -80;
      return { vx: 0, vy: 0, omega, state: 'corner', sideDistance, frontDistance };
    }

    if (sideDistance >= this.lostDistance) {
      this.state = 'search';
      this.integral = 0;
      this.prevError = 0;
      // Turn toward the wall side.
      const omega = this.side === 'left' ? -55 : 55;
      return { vx: 0, vy: 70, omega, state: 'search', sideDistance, frontDistance };
    }

    this.state = 'tracking';
    const error = sideDistance - this.targetDistance; // + = too far
    this.integral = Math.max(-3, Math.min(3, this.integral + error * step / 100));
    const derivative = (error - this.prevError) / step;
    this.prevError = error;
    const pid = 0.9 * error + 0.04 * this.integral + 0.04 * derivative;
    const lateral = Math.max(-220, Math.min(220, pid));
    // Left wall: too far (+error) => strafe left (negative vx).
    const vx = this.side === 'left' ? -lateral : lateral;
    return { vx, vy: 195, omega: 0, state: 'tracking', sideDistance, frontDistance };
  }
}
