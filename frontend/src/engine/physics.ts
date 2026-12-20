// Kinematic simulation for a 3-wheel holonomic omni robot.
//
// Robot frame: +Y = forward, +X = right, +Z = up (Z-up, ROS2 convention).
// Wheels:  FR at 30° (Motor2), FL at 150° (Motor3), Back at 270° (Motor4).
//
// For a 3-wheel omni robot the velocity of each wheel is:
//   v_wheel_i = -sin(θ_i) * vx_robot + cos(θ_i) * vy_robot + R * omega
// where θ_i is the wheel angle, R is the robot radius, vx/vy are robot-local,
// and omega is the rotation rate (rad/s).
//
// Movement commands (vx, vy, omega) are given in the ROBOT frame.
// The physics engine transforms them to world frame using the heading.

import type { Obstacle } from '../types/twin';
import { collidesAt, segmentCollides, DEFAULT_ROBOT_RADIUS } from './collision';
import { localToWorld } from './sensor-layout';

const DEG2RAD = Math.PI / 180;

export interface KinematicState {
  x: number;       // mm  (world)
  y: number;       // mm  (world)
  heading: number; // degrees (world, 0=facing +Y)
  vx: number;      // mm/s (robot local, +X = right)
  vy: number;      // mm/s (robot local, +Y = forward)
  omega: number;   // deg/s (positive = clockwise / right turn)
}

export interface SimulationConfig {
  maxSpeed: number;        // mm/s
  maxAngularSpeed: number; // deg/s
  acceleration: number;    // mm/s² (how fast velocity ramps up)
  deceleration: number;    // mm/s² (how fast it brakes)
}

const DEFAULT_CONFIG: SimulationConfig = {
  maxSpeed:        500,
  maxAngularSpeed: 150,
  acceleration:    600,
  deceleration:    900,
};

// 3 wheel angles in the robot frame (degrees from +X axis, CCW)
const WHEEL_ANGLES_DEG = [30, 150, 270]; // FR, FL, Back

export class PhysicsEngine {
  private state: KinematicState = { x: 0, y: 0, heading: 0, vx: 0, vy: 0, omega: 0 };
  private config: SimulationConfig;
  private obstacles: Obstacle[] = [];
  private targetVx  = 0;  // robot local
  private targetVy  = 0;
  private targetOmega = 0;
  private robotRadius = DEFAULT_ROBOT_RADIUS; // mm

  constructor(config?: Partial<SimulationConfig>) {
    this.config = { ...DEFAULT_CONFIG, ...config };
    if (!Object.values(this.config).every(v => Number.isFinite(v) && v > 0)) throw new RangeError("Invalid physics configuration");
  }

  getState(): Readonly<KinematicState> { return this.state; }
  setState(s: KinematicState) {
    if (![s.x,s.y,s.heading,s.vx,s.vy,s.omega].every(Number.isFinite)) throw new RangeError("Non-finite robot state");
    this.state = { ...s, heading: ((s.heading % 360) + 360) % 360 };
  }
  setObstacles(obs: Obstacle[]) {
    this.obstacles = obs;
  }
  /** True if the robot would collide at the given position */
  wouldCollide(x: number, y: number): boolean {
    return this.checkCollision(x, y);
  }

  /** Command in robot-local frame: +vx=strafe-right, +vy=forward, +omega=clockwise */
  command(vx: number, vy: number, omega: number) {
    if (![vx, vy, omega].every(Number.isFinite)) throw new RangeError("Non-finite command");
    this.targetVx    = vx;
    this.targetVy    = vy;
    this.targetOmega = omega;
  }

  stop() {
    this.targetVx = this.targetVy = this.targetOmega = 0;
  }

  step(dt: number): KinematicState {
    if (!Number.isFinite(dt) || dt <= 0) return { ...this.state };
    const { acceleration: accel, deceleration: decel, maxSpeed, maxAngularSpeed } = this.config;

    // Ramp robot-local velocities toward target
    this.state.vx    = ramp(this.state.vx,    this.targetVx,    accel * dt, decel * dt);
    this.state.vy    = ramp(this.state.vy,    this.targetVy,    accel * dt, decel * dt);
    this.state.omega = ramp(this.state.omega, this.targetOmega, maxAngularSpeed * dt * 3, maxAngularSpeed * dt * 3);

    const speed = Math.hypot(this.state.vx, this.state.vy);
    if (speed > maxSpeed) { this.state.vx *= maxSpeed / speed; this.state.vy *= maxSpeed / speed; }
    this.state.omega = clamp(this.state.omega, -maxAngularSpeed, maxAngularSpeed);
    const world = localToWorld(this.state.vx, this.state.vy, this.state.heading);
    const worldVx = world.x, worldVy = world.y;

    const newX       = this.state.x       + worldVx * dt;
    const newY       = this.state.y       + worldVy * dt;
    const newHeading = ((this.state.heading + this.state.omega * dt) % 360 + 360) % 360;

    // Sweep the footprint to prevent tunneling.
    const blocked = segmentCollides(this.state.x, this.state.y, newX, newY, this.obstacles, this.robotRadius);
    if (!blocked) {
      this.state.x = newX;
      this.state.y = newY;
    } else {
      this.state.vx = this.state.vy = 0;
    }
    this.state.heading = newHeading;

    return { ...this.state };
  }

  /** Per-wheel rolling speed (mm/s) along each wheel's clockwise tangent.
   *  Wheel axle is radial at angle `a`; positive spin rolls toward local +X,
   *  which is (sin a, -cos a) in robot XY, i.e. clockwise toward the right.
   */
  getWheelSpeeds(): [number, number, number] {
    return WHEEL_ANGLES_DEG.map((deg) => {
      const a = deg * DEG2RAD;
      return Math.sin(a) * this.state.vx
           - Math.cos(a) * this.state.vy
           + this.robotRadius * (this.state.omega * DEG2RAD);
    }) as [number, number, number];
  }

  private checkCollision(x: number, y: number): boolean {
    return collidesAt(x, y, this.obstacles, this.robotRadius);
  }
}

function ramp(current: number, target: number, accel: number, decel: number): number {
  if (current * target < 0) {
    if (Math.abs(current) >= decel) return current - Math.sign(current) * decel;
    const remaining = decel > 0 ? 1 - Math.abs(current) / decel : 0;
    return Math.sign(target) * Math.min(Math.abs(target), accel * remaining);
  }
  const diff = target - current;
  const limit = Math.abs(target) < Math.abs(current) ? decel : accel;
  return current + Math.sign(diff) * Math.min(Math.abs(diff), limit);
}

function clamp(v: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, v));
}
