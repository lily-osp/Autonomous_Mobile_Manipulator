// Scenario runner — save/load/preview scenarios, competition presets and patterns

import * as THREE from 'three';
import type { Obstacle } from '../types/twin';
import type { KinematicState } from './physics';

export interface ScenarioObject {
  id: string;
  type: 'obstacle' | 'target' | 'waypoint';
  x: number;
  y: number;
  width: number;
  height: number;
  depth: number;
  obstacleType?: 'box' | 'cylinder';
  color?: number;
}

export interface Scenario {
  name: string;
  description: string;
  floorSize: number;          // mm
  robotStart: KinematicState;
  objects: ScenarioObject[];
  /** Optional dark tape track (mm) for the line-follower mode. */
  lineTrack?: Array<{ x: number; y: number }>;
  lineWidth?: number;         // mm
  /** Optional local twin autopilot that Start activates. */
  autopilot?: 'line' | 'wall';
  createdAt: string;
}

export interface ScenarioPreset {
  name: string;
  description: string;
  scenario: Scenario;
}

type WaypointAction = 'pick' | 'place';
type Waypoint2D = { x: number; y: number; heading: number; action?: WaypointAction };

function scenario(
  name: string,
  description: string,
  start: { x: number; y: number; heading?: number },
  objects: ScenarioObject[]
): ScenarioPreset {
  return {
    name,
    description,
    scenario: {
      name,
      description,
      floorSize: 10000,
      robotStart: { x: start.x, y: start.y, heading: start.heading ?? 0, vx: 0, vy: 0, omega: 0 },
      objects,
      createdAt: new Date().toISOString(),
    },
  };
}

const box = (
  id: string,
  x: number,
  y: number,
  width: number,
  depth: number,
  color: number,
  height = 300,
  obstacleType: 'box' | 'cylinder' = 'box'
): ScenarioObject => ({ id, type: 'obstacle', x, y, width, height, depth, obstacleType, color });

const target = (
  id: string,
  x: number,
  y: number,
  width: number,
  depth: number,
  color: number,
  height = 150
): ScenarioObject => ({ id, type: 'target', x, y, width, height, depth, obstacleType: 'cylinder', color });

export const PRESETS: ScenarioPreset[] = [
  scenario('Empty Room', 'Open 10x10m arena for free driving and patterns', { x: 0, y: 0 }, []),
  scenario(
    'Waypoint Circuit',
    'Barrier circuit — navigate around three long walls',
    { x: -3500, y: -3500 },
    [
      box('barrier_1', 0, 0, 300, 3000, 0xcc4444, 200),
      box('barrier_2', -2500, 2000, 3000, 300, 0x44cc44, 200),
      box('barrier_3', 2500, -2000, 3000, 300, 0x4444cc, 200),
    ]
  ),
  scenario(
    'Warehouse',
    'Two shelf rows with a central aisle and side passages',
    { x: -4000, y: 0 },
    [
      ...Array.from({ length: 3 }, (_, i) => box(`shelf_${i}_left`, -2000, -2000 + i * 2000, 1500, 300, 0x8b4513, 500)),
      ...Array.from({ length: 3 }, (_, i) => box(`shelf_${i}_right`, 2000, -2000 + i * 2000, 1500, 300, 0x8b4513, 500)),
    ]
  ),
  scenario(
    'Pick and Place',
    'Table with cups — approach, sweep and return to staging',
    { x: 0, y: -2000 },
    [
      box('table', 0, 1500, 2000, 50, 0x654321, 500),
      target('cup_1', -400, 1500, 80, 100, 0xff4444, 120),
      target('cup_2', 200, 1300, 80, 100, 0x4444ff, 120),
    ]
  ),
  scenario(
    'Maze',
    'Four-wall labyrinth — thread the corridors from start to exit',
    { x: -4000, y: -4000 },
    [
      box('wall_1', -2000, -2000, 4000, 250, 0x555555, 400),
      box('wall_2', 2000, -500, 4000, 250, 0x555555, 400),
      box('wall_3', -500, 2000, 250, 2000, 0x555555, 400),
      box('wall_4', 2500, 2000, 3000, 250, 0x555555, 400),
      box('wall_5', 2000, -2500, 250, 2500, 0x555555, 400),
    ]
  ),
  scenario(
    'Obstacle Course',
    'Scattered obstacles — practice slalom and dynamic avoidance',
    { x: -4000, y: -4000 },
    [
      box('obs_1', -2000, -2000, 400, 400, 0xcc6633, 250),
      box('obs_2', 1500, -1000, 500, 500, 0x33cc66, 250),
      box('obs_3', -1000, 2000, 300, 300, 0x6633cc, 250),
      box('obs_4', 3000, 1500, 600, 600, 0xcc3366, 250),
      box('obs_5', 0, -3000, 2000, 200, 0x66cc33, 200),
      box('pillar_1', 1200, 1200, 350, 350, 0xffaa00, 600, 'cylinder'),
      box('pillar_2', -2600, 0, 300, 300, 0x00aaff, 600, 'cylinder'),
    ]
  ),
  scenario(
    'Freight Depot',
    'Pickup pad, shelf corridor, drop pad — combined freight mission',
    { x: -3800, y: -3200 },
    [
      box('shelf_a', 0, -1500, 1800, 300, 0x8b4513, 500),
      box('shelf_b', 0, 1500, 1800, 300, 0x8b4513, 500),
      target('pickup_pad', -3000, -2050, 320, 320, 0xffaa00, 160),
      target('drop_pad', 3000, 2050, 320, 320, 0x00aaff, 160),
    ]
  ),
  scenario(
    'Line Course',
    'Serpentine tape track — drive with the 3-sensor PID line follower',
    { x: 0, y: -3750 },
    []
  ),
  scenario(
    'Wall Follow Arena',
    'Stepped wall on the left — IR/ultrasonic wall-follow mode',
    { x: -450, y: -4200 },
    [
      box('lane_wall_1', -1120, -2600, 240, 4200, 0x3b6ea8, 420),
      box('lane_wall_2', -920, 500, 240, 2020, 0x4c9aff, 420),
      box('lane_wall_3', -1120, 3100, 240, 3200, 0x3b6ea8, 420),
    ]
  ),
  scenario(
    'Room Patrol',
    'Furniture islands — perimeter patrol loop',
    { x: -4000, y: -4000 },
    [
      box('desk', -1500, 1000, 1200, 600, 0x8b5a2b, 450),
      box('shelf', 2000, -1500, 400, 2000, 0x8b4513, 500),
      box('crate', -2500, -2000, 600, 600, 0xb8860b, 300),
      box('pillar', 1000, 2200, 350, 350, 0x777777, 800, 'cylinder'),
    ]
  ),
  scenario(
    'Docking Bay',
    'U-shaped bay with central island — dock and return',
    { x: -4000, y: 0 },
    [
      box('bay_top', 1500, 1800, 4000, 250, 0x4488cc, 400),
      box('bay_bottom', 1500, -1800, 4000, 250, 0x4488cc, 400),
      box('bay_back', 3500, 0, 250, 3850, 0x4488cc, 400),
      box('bay_island', 1500, 0, 600, 600, 0xffaa00, 350),
    ]
  ),
];

// Configure the line course tape (mm) and autopilot flags after preset creation.
{
  const linePreset = PRESETS.find((p) => p.name === 'Line Course');
  if (linePreset) {
    const A = 1250; // mm lateral amplitude
    const yStart = -3.6;
    const freq = 0.82; // rad per metre
    const xAt = (yM: number) => A * 1.0 * Math.sin((yM - yStart) * freq);
    const track: Array<{ x: number; y: number }> = [];
    for (let yM = -3.75; yM <= 3.7; yM += 0.15) {
      track.push({ x: Number(xAt(yM).toFixed(1)), y: Number((yM * 1000).toFixed(1)) });
    }
    linePreset.scenario.lineTrack = track;
    linePreset.scenario.lineWidth = 60;
    linePreset.scenario.autopilot = 'line';
  }
  const wallPreset = PRESETS.find((p) => p.name === 'Wall Follow Arena');
  if (wallPreset) wallPreset.scenario.autopilot = 'wall';
}

// LocalStorage key
const STORAGE_KEY = 'amm-twin-scenarios';

export function saveScenario(scenario: Scenario): void {
  const scenarios = loadAllScenarios();
  const existing = scenarios.findIndex((s) => s.name === scenario.name);
  if (existing >= 0) {
    scenarios[existing] = scenario;
  } else {
    scenarios.push(scenario);
  }
  localStorage.setItem(STORAGE_KEY, JSON.stringify(scenarios));
}

export function loadAllScenarios(): Scenario[] {
  try {
    const data = localStorage.getItem(STORAGE_KEY);
    return data ? JSON.parse(data) : [];
  } catch {
    return [];
  }
}

export function loadScenario(name: string): Scenario | null {
  const scenarios = loadAllScenarios();
  return scenarios.find((s) => s.name === name) || null;
}

export function deleteScenario(name: string): void {
  const scenarios = loadAllScenarios().filter((s) => s.name !== name);
  localStorage.setItem(STORAGE_KEY, JSON.stringify(scenarios));
}

export function scenarioToObstacles(scenario: Scenario): Obstacle[] {
  return scenario.objects
    .filter((obj) => obj.type === 'obstacle')
    .map((obj) => ({
      id: obj.id,
      x: obj.x,
      y: obj.y,
      width: obj.width,
      height: obj.height,
      depth: obj.depth,
      type: obj.obstacleType || 'box',
      color: obj.color,
    }));
}

export function scenarioToObstacleMeshes(
  scenario: Scenario,
  createMesh: (obs: Obstacle) => THREE.Mesh
): THREE.Mesh[] {
  return scenarioToObstacles(scenario).map(createMesh);
}

// --- Example waypoint paths and patterns (coordinates in meters) ---

export interface ExamplePath {
  scenarioName: string;
  name: string;
  description: string;
  waypoints: Waypoint2D[];
}

const wp = (x: number, y: number, heading = 0, action?: WaypointAction): Waypoint2D =>
  action ? { x, y, heading, action } : { x, y, heading };

function lemniscate(a = 2.6, b = 1.6, segments = 28): Waypoint2D[] {
  const points: Waypoint2D[] = [];
  for (let i = 0; i <= segments; i++) {
    const t = (i / segments) * Math.PI * 2;
    const x = a * Math.sin(t);
    const y = b * Math.sin(2 * t);
    const prev = points[points.length - 1];
    if (!prev || Math.hypot(prev.x - x, prev.y - y) > 0.15) points.push(wp(Number(x.toFixed(3)), Number(y.toFixed(3))));
  }
  return points;
}

function circlePath(radius = 2.2, segments = 28): Waypoint2D[] {
  const points: Waypoint2D[] = [wp(0, 0)];
  // Leave the centre, loop the circle, then return to centre.
  for (let i = 0; i <= segments; i++) {
    const t = (i / segments) * Math.PI * 2;
    const x = Math.cos(t) * radius;
    const y = Math.sin(t) * radius;
    const prev = points[points.length - 1];
    if (!prev || Math.hypot(prev.x - x, prev.y - y) > 0.15) points.push(wp(Number(x.toFixed(3)), Number(y.toFixed(3))));
  }
  points.push(wp(0, 0));
  return points;
}

function spiralPath(): Waypoint2D[] {
  const points: Waypoint2D[] = [wp(0, 0)];
  const steps = 36;
  for (let i = 1; i <= steps; i++) {
    const t = (i / steps) * Math.PI * 4;
    const r = 0.5 + (i / steps) * 3.8;
    points.push(wp(Number((Math.cos(t) * r).toFixed(3)), Number((Math.sin(t) * r).toFixed(3))));
  }
  return points;
}

export const EXAMPLE_PATHS: ExamplePath[] = [
  {
    scenarioName: 'Empty Room',
    name: 'Figure Eight',
    description: 'Lemniscate pattern crossing at the arena centre',
    waypoints: lemniscate(),
  },
  {
    scenarioName: 'Empty Room',
    name: 'Circle Loop',
    description: '2.2m radius loop with centre departure/return',
    waypoints: circlePath(),
  },
  {
    scenarioName: 'Empty Room',
    name: 'Square Patrol',
    description: '4x4m square around the origin',
    waypoints: [
      wp(0, 0), wp(2, 0), wp(2, 2), wp(-2, 2), wp(-2, -2), wp(2, -2), wp(2, 0), wp(0, 0),
    ],
  },
  {
    scenarioName: 'Empty Room',
    name: 'Spiral',
    description: 'Outward spiral pattern',
    waypoints: spiralPath(),
  },
  {
    scenarioName: 'Empty Room',
    name: 'Zigzag Sweep',
    description: 'Lawnmower sweep across the arena',
    waypoints: [
      wp(0, 0), wp(-3, -2.5), wp(3, -2.5), wp(3, -1.0), wp(-3, -1.0), wp(-3, 0.5),
      wp(3, 0.5), wp(3, 2.0), wp(-3, 2.0), wp(-3, 3.2), wp(3, 3.2), wp(0, 0),
    ],
  },
  {
    scenarioName: 'Waypoint Circuit',
    name: 'Circuit Lap',
    description: 'Full lap around the barrier course',
    waypoints: [
      wp(-3.5, -3.5), wp(-2.0, -2.5), wp(0.0, -2.5), wp(2.0, -2.5), wp(4.4, -2.5),
      wp(4.4, 0.0), wp(4.4, 2.5), wp(2.0, 2.5), wp(0.0, 2.5), wp(-2.0, 2.5),
      wp(-4.4, 2.5), wp(-4.4, 0.0), wp(-4.4, -2.5), wp(-3.5, -3.5),
    ],
  },
  {
    scenarioName: 'Warehouse',
    name: 'Aisle Run',
    description: 'Thread side passages and the central aisle',
    waypoints: [
      wp(-4.0, 0.0), wp(-4.0, -1.0), wp(0.0, -1.0), wp(0.0, 1.0), wp(4.0, 1.0),
      wp(4.0, 0.0), wp(4.0, -1.0), wp(0.0, -1.0), wp(0.0, 1.0), wp(-4.0, 1.0), wp(-4.0, 0.0),
    ],
  },
  {
    scenarioName: 'Pick and Place',
    name: 'Table Sweep',
    description: 'Approach the table, pick, sweep the cups, place and return',
    waypoints: [
      wp(0, -2), wp(0, -0.8), wp(-0.7, 0.8, 0, 'pick'), wp(0.7, 0.8), wp(0.7, 0.2),
      wp(-0.7, 0.2), wp(-0.7, 0.8), wp(0, -0.5), wp(0, -2),
    ],
  },
  {
    scenarioName: 'Freight Depot',
    name: 'Freight Mission',
    description: 'Pick cargo, haul through the shelf corridor, place at drop pad, return',
    waypoints: [
      wp(-3.8, -3.2), wp(-3.0, -2.4, 0, 'pick'), wp(-2.0, -0.5), wp(2.0, -0.5),
      wp(3.0, 0.2), wp(3.0, 2.4, 0, 'place'), wp(3.8, 3.2), wp(0.0, 3.6),
      wp(-3.0, 3.0), wp(-3.8, 0.0), wp(-3.8, -3.2),
    ],
  },
  {
    scenarioName: 'Maze',
    name: 'Maze Run',
    description: 'Navigate start to exit through the labyrinth',
    waypoints: [
      wp(-4.0, -4.0), wp(1.0, -3.0), wp(1.0, -1.0), wp(-1.2, -1.0),
      wp(-1.2, 2.5), wp(-1.2, 3.6), wp(1.5, 3.6), wp(3.0, 3.5),
    ],
  },
  {
    scenarioName: 'Obstacle Course',
    name: 'Slalom',
    description: 'Weave between scattered obstacles and pillars',
    waypoints: [
      wp(-4.0, -4.0), wp(-2.9, -3.4), wp(-2.9, -0.8), wp(-3.4, 0.2), wp(-2.9, 1.2),
      wp(-2.2, 2.0), wp(-1.6, 3.5), wp(0.0, 3.5), wp(0.4, 2.4), wp(2.2, 2.6),
      wp(4.2, 2.6), wp(4.2, 0.2), wp(4.2, -2.0), wp(3.0, -3.5), wp(1.6, -3.5),
      wp(1.6, -2.3), wp(0.2, -2.0), wp(-0.5, -0.8), wp(-1.4, -1.2), wp(-1.4, -0.2), wp(-2.0, -0.2),
      wp(-3.8, -1.0), wp(-3.8, -3.5), wp(-4.0, -4.0),
    ],
  },
  {
    scenarioName: 'Room Patrol',
    name: 'Patrol Loop',
    description: 'Perimeter patrol around furniture islands',
    waypoints: [
      wp(-4.0, -4.0), wp(-4.0, 0.0), wp(-4.0, 4.0), wp(0.0, 4.0), wp(3.8, 4.0),
      wp(3.8, 0.0), wp(3.8, -4.0), wp(0.0, -4.0), wp(-4.0, -4.0),
    ],
  },
  {
    scenarioName: 'Docking Bay',
    name: 'Dock and Return',
    description: 'Enter the bay, circle the island and return',
    waypoints: [
      wp(-4.0, 0.0), wp(-1.0, 0.0), wp(0.5, 0.0), wp(0.5, 1.0), wp(2.5, 1.0),
      wp(2.5, -1.0), wp(0.5, -1.0), wp(0.5, 0.0), wp(-1.0, 0.0), wp(-4.0, 0.0),
    ],
  },
];

export function getExamplePathsForScenario(scenarioName: string): ExamplePath[] {
  return EXAMPLE_PATHS.filter((p) => p.scenarioName === scenarioName);
}
