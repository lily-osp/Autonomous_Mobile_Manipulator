// REST API client for the Python backend

import type { Automation, SensorData, SystemStatus, AiStatus, AiDecision, SavedPath, WaypointStatus, RobotPosition } from './types';

const BASE = '/api';

// Latched motion commands require a renewable deadman lease from the backend.
const MOTION_LEASE_MS = 1500;
const MOTION_HEARTBEAT_MS = 300;
export const MOTION_COMMANDS: ReadonlySet<string> = new Set(['f', 'b', 'q', 'e', 'z', 'x', 't', 'y']);
let motionHeartbeatTimer: ReturnType<typeof setInterval> | null = null;
let motionHeartbeatCommand: string | null = null;
let motionHeartbeatInFlight = false;

function notifyMotionLeaseLost(command: string, reason: string) {
  if (typeof window !== 'undefined' && typeof window.dispatchEvent === 'function') {
    window.dispatchEvent(new CustomEvent('motion-lease-lost', { detail: { command, reason } }));
  }
}

function stopMotionHeartbeat() {
  if (motionHeartbeatTimer !== null) {
    clearInterval(motionHeartbeatTimer);
    motionHeartbeatTimer = null;
  }
  motionHeartbeatCommand = null;
  motionHeartbeatInFlight = false;
}

function startMotionHeartbeat(command: string) {
  if (motionHeartbeatTimer !== null) clearInterval(motionHeartbeatTimer);
  motionHeartbeatCommand = command;
  motionHeartbeatTimer = setInterval(() => {
    if (motionHeartbeatCommand !== command || motionHeartbeatInFlight) return;
    motionHeartbeatInFlight = true;
    request('/robot/command/heartbeat', {
      method: 'POST',
      body: JSON.stringify({ command, lease_ms: MOTION_LEASE_MS }),
    }).catch(() => {
      if (motionHeartbeatCommand === command) {
        stopMotionHeartbeat();
        notifyMotionLeaseLost(command, 'heartbeat-failed');
      }
    }).finally(() => {
      motionHeartbeatInFlight = false;
    });
  }, MOTION_HEARTBEAT_MS);
}

async function request<T>(path: string, opts?: RequestInit): Promise<T> {
  const res = await fetch(`${BASE}${path}`, {
    headers: { 'Content-Type': 'application/json' },
    ...opts,
  });
  if (!res.ok) {
    const body = await res.json().catch(() => ({}));
    throw new Error(body.error || `HTTP ${res.status}`);
  }
  return res.json();
}

// --- Sensors ---

export function fetchSensors(): Promise<SensorData> {
  return request<SensorData>('/sensors');
}

// --- System ---

export function fetchSystemStatus(): Promise<SystemStatus> {
  return request<SystemStatus>('/status');
}

// --- Robot control ---

export function sendMovementCommand(command: string): Promise<unknown> {
  const motion = MOTION_COMMANDS.has(command);
  if (motion || command === 's' || command === 'v') stopMotionHeartbeat();
  const body = motion ? { command, lease_ms: MOTION_LEASE_MS } : { command };
  const pending = request('/command', {
    method: 'POST',
    body: JSON.stringify(body),
  });
  if (!motion) return pending;
  return pending.then((res) => {
    startMotionHeartbeat(command);
    return res;
  }, (err) => {
    notifyMotionLeaseLost(command, 'command-failed');
    throw err;
  });
}

// --- Automations ---

export function fetchAutomations(): Promise<{ automations: Automation[] }> {
  return request('/automations');
}

export function fetchAutomation(id: string): Promise<{ automation: Automation }> {
  return request(`/automations/${id}`);
}

export function createAutomation(data: {
  name: string;
  description?: string;
  triggerType: string;
  conditions: Omit<Automation['conditions'][0], 'id' | 'automationId'>[];
  actions: Omit<Automation['actions'][0], 'id' | 'automationId'>[];
}): Promise<{ id: string }> {
  return request('/automations', {
    method: 'POST',
    body: JSON.stringify(data),
  });
}

export function updateAutomation(
  id: string,
  data: Partial<Automation>
): Promise<unknown> {
  return request(`/automations/${id}`, {
    method: 'PUT',
    body: JSON.stringify(data),
  });
}

export function deleteAutomation(id: string): Promise<unknown> {
  return request(`/automations/${id}`, { method: 'DELETE' });
}

export function toggleAutomation(id: string): Promise<unknown> {
  return request(`/automations/${id}/toggle`, { method: 'POST' });
}

export function runAutomation(id: string): Promise<unknown> {
  return request(`/automations/${id}/run`, { method: 'POST' });
}

export function fetchAutomationLogs(id: string): Promise<{ logs: unknown[] }> {
  return request(`/automations/${id}/logs`);
}

// --- Feeds ---

export function fetchFeeds(): Promise<{ feeds: Record<string, unknown> }> {
  return request('/feeds');
}

export function fetchFeedValue(key: string): Promise<{ key: string; value: unknown }> {
  return request(`/feeds/${key}`);
}

// --- AI Decision Engine ---

export function fetchAiStatus(): Promise<AiStatus> {
  return request('/ai/status');
}

export function startAiLoop(goal: string, interval?: number): Promise<{ success: boolean }> {
  return request('/ai/start', {
    method: 'POST',
    body: JSON.stringify({ goal, interval }),
  });
}

export function stopAiLoop(): Promise<{ success: boolean }> {
  return request('/ai/stop', { method: 'POST' });
}

export function analyzeOnce(goal?: string): Promise<unknown> {
  return request('/ai/analyze', {
    method: 'POST',
    body: JSON.stringify({ goal }),
  });
}

export function fetchAiDecisions(limit = 20): Promise<{ decisions: AiDecision[] }> {
  return request(`/ai/decisions?limit=${limit}`);
}

export function sendHumanGuidance(guidance: string): Promise<{ success: boolean }> {
  return request('/ai/guidance', {
    method: 'POST',
    body: JSON.stringify({ guidance }),
  });
}

export function updateAiConfig(config: {
  interval?: number;
  backend?: string;
  model?: string;
  goal?: string;
}): Promise<{ success: boolean }> {
  return request('/ai/config', {
    method: 'POST',
    body: JSON.stringify(config),
  });
}

export function getCameraSnapshotUrl(): string {
  return `${BASE}/ai/camera/snapshot`;
}

// --- Waypoints ---

export function fetchPaths(): Promise<{ paths: SavedPath[] }> {
  return request('/waypoints/paths');
}

export function fetchPath(id: number): Promise<SavedPath & { waypoints: Array<{ id: number; order: number; x: number; y: number; heading: number; actions: unknown; sensorSnapshot: unknown }> }> {
  return request(`/waypoints/paths/${id}`);
}

export function createPath(name: string, description?: string): Promise<{ success: boolean; path_id: number }> {
  return request('/waypoints/paths', {
    method: 'POST',
    body: JSON.stringify({ name, description }),
  });
}

export function deletePath(id: number): Promise<{ success: boolean }> {
  return request(`/waypoints/paths/${id}`, { method: 'DELETE' });
}

export function recordWaypoint(actions?: Record<string, unknown>): Promise<{ success: boolean }> {
  return request('/waypoints/record', {
    method: 'POST',
    body: JSON.stringify({ actions }),
  });
}

export function stopRecording(): Promise<{ success: boolean; path_id: number; waypoint_count: number }> {
  return request('/waypoints/stop', { method: 'POST' });
}

export function startReplay(pathId: number): Promise<{ success: boolean }> {
  return request(`/waypoints/replay/${pathId}`, { method: 'POST' });
}

export function stopReplay(): Promise<{ success: boolean }> {
  return request('/waypoints/replay/stop', { method: 'POST' });
}

export function addWaypointsToPath(pathId: number, waypoints: Array<{ x: number; y: number; heading: number; actions?: Record<string, unknown> }>): Promise<{ success: boolean; count: number }> {
  return request(`/waypoints/paths/${pathId}/waypoints`, {
    method: 'POST',
    body: JSON.stringify({ waypoints }),
  });
}

export function fetchWaypointStatus(): Promise<WaypointStatus> {
  return request('/waypoints/status');
}

// --- Robot Position & Movement ---

export function fetchRobotPosition(): Promise<{ success: boolean; position: RobotPosition; orientation: { roll: number; pitch: number; yaw: number }; timestamp: number }> {
  return request('/robot/position');
}

export function emergencyStop(): Promise<{ success: boolean }> {
  stopMotionHeartbeat();
  return request('/robot/emergency-stop', { method: 'POST' });
}

export function moveRobot(direction: string, speed?: number, duration?: number): Promise<unknown> {
  return request('/robot/move', {
    method: 'POST',
    body: JSON.stringify({ direction, speed, duration }),
  });
}

export function sendNavigationGoal(x: number, y: number): Promise<{ success: boolean; message: string }> {
  return request('/ml/navigate/goal', {
    method: 'POST',
    body: JSON.stringify({ x, y }),
  });
}

export function turnRobot(direction: string, speed?: number): Promise<unknown> {
  return request('/robot/turn', {
    method: 'POST',
    body: JSON.stringify({ direction, speed }),
  });
}

export function stopRobot(): Promise<unknown> {
  stopMotionHeartbeat();
  return request('/robot/stop', { method: 'POST' });
}

export function setSpeed(speed: number): Promise<unknown> {
  return request('/robot/speed', {
    method: 'POST',
    body: JSON.stringify({ speed }),
  });
}

export function toggleTurbo(): Promise<unknown> {
  return request('/robot/turbo', { method: 'POST' });
}

// --- Simulation & IMU ---

export function sendContinuousCommand(command: string): Promise<{ ok: boolean }> {
  const motion = MOTION_COMMANDS.has(command);
  if (motion || command === '' || command === 's' || command === 'v') stopMotionHeartbeat();
  const body = motion ? { command, lease_ms: MOTION_LEASE_MS } : { command };
  const pending = request<{ ok: boolean }>('/robot/command/continuous', {
    method: 'POST',
    body: JSON.stringify(body),
  });
  if (!motion) return pending;
  return pending.then((res) => {
    startMotionHeartbeat(command);
    return res;
  }, (err) => {
    notifyMotionLeaseLost(command, 'command-failed');
    throw err;
  });
}

export function syncSimObstacles(obstacles: Array<{ x: number; y: number; w: number; h: number }>): Promise<{ success: boolean }> {
  return request('/sim/obstacles', {
    method: 'POST',
    body: JSON.stringify({ obstacles }),
  });
}

export function fetchSimObstacles(): Promise<{ obstacles: Array<{ x: number; y: number; w: number; h: number }> }> {
  return request('/sim/obstacles', { method: 'GET' });
}

export function setWallFollow(
  enabled: boolean,
  options?: { side?: 'left' | 'right'; target_distance_mm?: number; front_stop_mm?: number; lost_distance_mm?: number }
): Promise<unknown> {
  return request('/robot/wall-follow', {
    method: 'POST',
    body: JSON.stringify({ enabled, ...(options || {}) }),
  });
}

export function fetchWallFollowStatus(): Promise<unknown> {
  return request('/robot/wall-follow');
}

export function executePickPlace(payload: {
  pickup?: { x: number; y: number };
  place?: { x: number; y: number };
  options?: Record<string, number>;
}): Promise<unknown> {
  return request('/robot/pick-place/execute', {
    method: 'POST',
    body: JSON.stringify(payload),
  });
}

export function fetchPickPlaceStatus(): Promise<unknown> {
  return request('/robot/pick-place/status');
}

export function stopPickPlace(): Promise<unknown> {
  return request('/robot/pick-place/stop', { method: 'POST' });
}

export function setLineFollow(
  enabled: boolean,
  gains?: { kp?: number; ki?: number; kd?: number }
): Promise<unknown> {
  return request('/robot/line-follow', {
    method: 'POST',
    body: JSON.stringify({ enabled, ...(gains || {}) }),
  });
}

export function fetchLineFollowStatus(): Promise<unknown> {
  return request('/robot/line-follow');
}

export function setLineFollowTuning(gains: { kp?: number; ki?: number; kd?: number }): Promise<unknown> {
  return request('/robot/line-follow/tuning', {
    method: 'POST',
    body: JSON.stringify(gains),
  });
}

export function fetchRobotMode(): Promise<unknown> {
  return request('/robot/mode');
}

export function setRobotMode(mode: 'idle' | 'manual' | 'line_follow' | 'wall_follow'): Promise<unknown> {
  return request('/robot/mode', {
    method: 'POST',
    body: JSON.stringify({ mode }),
  });
}

export function calibrateImu(): Promise<{ success: boolean }> {
  return request('/robot/imu/calibrate', { method: 'POST' });
}

// --- Feeds ---

export function fetchAllFeeds(): Promise<Record<string, unknown>> {
  return request('/feeds/all');
}

// --- Sequences ---

export function fetchSequences(): Promise<{ sequences: string[] }> {
  return request('/robot/sequences/list');
}

export function executeSequence(name: string): Promise<unknown> {
  return request('/robot/sequences/execute', {
    method: 'POST',
    body: JSON.stringify({ name }),
  });
}

export function saveSequence(name: string, steps: unknown[]): Promise<unknown> {
  return request('/robot/sequences/save', {
    method: 'POST',
    body: JSON.stringify({ name, steps }),
  });
}

if (typeof window !== 'undefined' && typeof window.addEventListener === 'function') {
  window.addEventListener('pagehide', () => {
    if (motionHeartbeatCommand === null) return;
    stopMotionHeartbeat();
    if (typeof navigator !== 'undefined' && typeof navigator.sendBeacon === 'function') {
      navigator.sendBeacon(`${BASE}/robot/stop`);
    }
  });
}
