import type { RobotPosition, SensorReadings } from '../types';

export interface SensorRay {
  origin: { x: number; y: number };
  endpoint: { x: number; y: number };
  distance: number;
  label: string;
}

export interface OccupancyCell {
  x: number;
  y: number;
  occupied: boolean;
}

export interface WorldStateData {
  robotPosition: { x: number; y: number; heading: number };
  robotPosition3D: RobotPosition;
  occupancyGrid: Float32Array;
  gridWidth: number;
  gridHeight: number;
  gridOriginX: number;
  gridOriginY: number;
  gridResolutionX: number;
  gridResolutionY: number;
  gridVersion: number;
  obstacles: Array<{ x: number; y: number; width: number; height: number; depth: number }>;
  waypoints: Array<{ x: number; y: number }>;
  sensorRays: SensorRay[];
  sensors: Partial<SensorReadings>;
  timestamp: number;
  source?: string;
}

type WorldListener = (data: WorldStateData) => void;
type WorldSource = 'sim' | 'real' | 'map-draw' | 'twin-interact' | 'map-view';

// Map grid: 10 m x 10 m centered on the origin, 60 x 50 cells.
export const MAP_GRID_WIDTH = 60;
export const MAP_GRID_HEIGHT = 50;
export const MAP_GRID_ORIGIN_X = -5;
export const MAP_GRID_ORIGIN_Y = -5;
export const MAP_GRID_RES_X = 10 / MAP_GRID_WIDTH;
export const MAP_GRID_RES_Y = 10 / MAP_GRID_HEIGHT;

class WorldStateManager {
  private data: WorldStateData = {
    robotPosition: { x: 0, y: 0, heading: 0 },
    robotPosition3D: { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 },
    occupancyGrid: new Float32Array(MAP_GRID_WIDTH * MAP_GRID_HEIGHT),
    gridWidth: MAP_GRID_WIDTH,
    gridHeight: MAP_GRID_HEIGHT,
    gridOriginX: MAP_GRID_ORIGIN_X,
    gridOriginY: MAP_GRID_ORIGIN_Y,
    gridResolutionX: MAP_GRID_RES_X,
    gridResolutionY: MAP_GRID_RES_Y,
    gridVersion: 0,
    obstacles: [],
    waypoints: [],
    sensorRays: [],
    sensors: {},
    timestamp: 0,
    source: '',
  };

  private listeners = new Map<string, WorldListener>();

  get(): WorldStateData {
    return this.data;
  }

  update(source: WorldSource, partial: Partial<WorldStateData>) {
    Object.assign(this.data, partial);
    if (
      'occupancyGrid' in partial ||
      'gridWidth' in partial ||
      'gridHeight' in partial ||
      'gridOriginX' in partial ||
      'gridOriginY' in partial
    ) {
      this.data.gridVersion += 1;
    }
    this.data.timestamp = Date.now();
    this.data.source = source;
    this.notifyAll();
  }

  setOccupancyCell(gx: number, gy: number, occupied: boolean) {
    if (!Number.isInteger(gx) || !Number.isInteger(gy)) return;
    if (gx < 0 || gx >= this.data.gridWidth || gy < 0 || gy >= this.data.gridHeight) return;
    const idx = gy * this.data.gridWidth + gx;
    if (idx >= 0 && idx < this.data.occupancyGrid.length) {
      this.data.occupancyGrid[idx] = occupied ? 1 : 0;
    }
  }

  isOccupied(gx: number, gy: number): boolean {
    if (!Number.isInteger(gx) || !Number.isInteger(gy)) return false;
    if (gx < 0 || gx >= this.data.gridWidth || gy < 0 || gy >= this.data.gridHeight) return false;
    const idx = gy * this.data.gridWidth + gx;
    return idx >= 0 && idx < this.data.occupancyGrid.length && this.data.occupancyGrid[idx] > 0.5;
  }

  addObstacle(obs: { x: number; y: number; width: number; height: number; depth: number }) {
    this.data.obstacles.push(obs);
    this.notifyAll();
  }

  removeAllObstacles() {
    this.data.obstacles = [];
    this.notifyAll();
  }

  subscribe(id: string, listener: WorldListener) {
    this.listeners.set(id, listener);
    listener({ ...this.data });
  }

  unsubscribe(id: string) {
    this.listeners.delete(id);
  }

  private notifyAll() {
    const snapshot = { ...this.data };
    this.listeners.forEach((cb) => cb(snapshot));
  }
}

export const WorldState = new WorldStateManager();
