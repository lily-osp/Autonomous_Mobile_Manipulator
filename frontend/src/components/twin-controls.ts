// Control panel — joint sliders, gripper toggle, mode selector, emergency stop

import { getTwinState, updateTwinState, onTwinStateChange } from '../state/twin-state';
import { emergencyStop, sendMovementCommand, fetchPaths, createPath, recordWaypoint as apiRecordWaypoint, stopRecording as apiStopRecording } from '../api';
import { EXAMPLE_PATHS, type ExamplePath } from '../engine/scenario';
import { loadWaypointPath, loadLocalWaypointPath, clearWaypointPath, startSimulation, stopSimulation, getSimulationMode, getSimulationPresets, commandSimulation, stopSimulationRobot, startRecording, stopRecording, isRecording, getRecordingFrameCount, loadPlayback, startPlayback, pausePlayback, resumePlayback, stopPlayback, setPlaybackSpeed, getPlaybackProgress, getPlaybackState, seekPlaybackPercent, startPathFollowing, startLocalPathFollowing, stopPathFollowing, getFollowStatus, getRRTResult, startLineFollow, startWallFollow, stopAutoMode, getAutoModeStatus } from './digital-twin';
import { renderMap, destroyMap } from './map-view';
import { loadAllRecordings, type Recording } from '../engine/recording';

let containerEl: HTMLElement | null = null;
let activeMovementCmd: string | null = null;
let recFrameInterval: ReturnType<typeof setInterval> | null = null;
let followUiInterval: ReturnType<typeof setInterval> | null = null;
let rrtUiInterval: ReturnType<typeof setInterval> | null = null;
let wpRecording = false;
let wpRecInterval: ReturnType<typeof setInterval> | null = null;
let activeScenario: string | null = 'Empty Room';
let selectedExample: ExamplePath | null = null;

function isSim(): boolean {
  return getSimulationMode() === 'simulation';
}

function localValue(example: ExamplePath): string {
  return `local:${EXAMPLE_PATHS.indexOf(example)}`;
}

function exampleFromValue(value: string): ExamplePath | null {
  if (!value.startsWith('local:')) return null;
  const idx = parseInt(value.slice(6), 10);
  return Number.isInteger(idx) && idx >= 0 && idx < EXAMPLE_PATHS.length ? EXAMPLE_PATHS[idx] : null;
}

let unsubscribeTilt: (() => void) | undefined;
let motionLeaseLostHandler: (() => void) | null = null;

export function initTwinControls(parent: HTMLElement) {

  containerEl = document.createElement('div');
  containerEl.className = 'twin-controls';
  containerEl.innerHTML = `
    <div class="twin-control-section">
      <h4><span class="sec-ico">◈</span> Gripper</h4>
      <button class="twin-btn" id="gripper-toggle">Open / Close</button>
    </div>
    <div class="twin-control-section">
      <h4><span class="sec-ico">◎</span> Camera Tilt</h4>
      <input type="range" id="tilt-slider" min="0" max="145" value="45" class="twin-slider" />
      <span class="twin-slider-value" id="tilt-value">45°</span>
    </div>
    <div class="twin-control-section">
      <h4><span class="sec-ico">⇅</span> Lifter</h4>
      <div class="lifter-labels"><span>DOWN</span><span>UP</span></div>
      <input type="range" id="lifter-slider" min="0" max="100" value="50" class="twin-slider" />
      <span class="twin-slider-value" id="lifter-value">50%</span>
      <div style="display:flex;gap:4px;margin-top:6px">
        <button class="twin-btn" id="lifter-down-btn" style="flex:1">Lift Down</button>
        <button class="twin-btn" id="lifter-up-btn" style="flex:1">Lift Up</button>
      </div>
      <div class="lifter-limits">
        <span class="limit-indicator" id="lifter-bottom-limit">▼ BOT</span>
        <span class="limit-indicator" id="lifter-top-limit">▲ TOP</span>
      </div>
    </div>
    <div class="twin-control-section">
      <h4><span class="sec-ico">⌁</span> Path &amp; Patterns</h4>
      <select id="path-selector" class="input input--sm" style="width:100%;margin-bottom:6px">
        <option value="">No path loaded</option>
      </select>
      <div style="display:flex;gap:4px;margin-bottom:6px">
        <button class="twin-btn" id="wp-record-btn" style="flex:1">Record Path</button>
        <button class="twin-btn" id="wp-stop-btn" style="flex:1" disabled>Stop</button>
      </div>
      <div id="wp-status" style="font-size:11px;color:var(--cds-text-placeholder);text-align:center;margin-bottom:6px">
        WP: <span id="wp-count">0</span>
      </div>
      <div style="display:flex;gap:4px;margin-bottom:4px">
        <button class="twin-btn twin-btn--go" id="follow-path-btn" style="flex:1" disabled>Follow Path</button>
        <button class="twin-btn" id="stop-follow-btn" style="flex:1" disabled>Stop</button>
      </div>
      <button class="twin-btn" id="load-example-paths" style="width:100%;margin-bottom:4px">Refresh Example Paths</button>
      <button class="twin-btn" id="clear-path" style="width:100%">Clear Path</button>
    </div>
    <div class="twin-control-section">
      <h4><span class="sec-ico">▲</span> Map / Simulation</h4>
      <select id="sim-preset" class="input input--sm" style="width:100%;margin-bottom:8px">
        <option value="">Select scenario...</option>
      </select>
      <div style="display:flex;gap:4px;margin-bottom:6px">
        <button class="twin-btn twin-btn--go" id="sim-start" style="flex:1">Start</button>
        <button class="twin-btn" id="sim-stop" style="flex:1">Stop</button>
      </div>
      <div style="display:flex;gap:4px;margin-bottom:8px">
        <button class="twin-btn" id="mode-line-btn" style="flex:1">Line Follow</button>
        <button class="twin-btn" id="mode-wall-btn" style="flex:1">Wall Follow</button>
      </div>
      <div id="sim-status" style="font-size:11px;color:var(--cds-text-placeholder);text-align:center">
        Mode: <span id="sim-mode-label">REAL</span>
      </div>
      <div id="rrt-status" style="font-size:11px;color:var(--cds-text-placeholder);text-align:center;margin-top:6px;display:none">
        RRT: <span id="rrt-info">—</span>
      </div>
      <button class="twin-btn" id="toggle-map-btn" style="width:100%;margin-top:8px">Show 2D Map</button>
    </div>
    <div class="twin-control-section">
      <h4><span class="sec-ico">●</span> Recording</h4>
      <div style="display:flex;gap:4px;margin-bottom:8px">
        <button class="twin-btn" id="rec-start" style="flex:1">Record</button>
        <button class="twin-btn" id="rec-stop" style="flex:1" disabled>Stop</button>
      </div>
      <div id="rec-status" style="font-size:11px;color:var(--cds-text-placeholder);text-align:center">
        Frames: <span id="rec-frames">0</span>
      </div>
    </div>
    <div class="twin-control-section">
      <h4><span class="sec-ico">▶</span> Playback</h4>
      <select id="playback-selector" class="input input--sm" style="width:100%;margin-bottom:8px">
        <option value="">No recording loaded</option>
      </select>
      <div style="display:flex;gap:4px;margin-bottom:6px">
        <button class="twin-btn" id="play-play" style="flex:1">Play</button>
        <button class="twin-btn" id="play-pause" style="flex:1" disabled>Pause</button>
        <button class="twin-btn" id="play-stop" style="flex:1" disabled>Stop</button>
      </div>
      <input type="range" id="playback-scrub" min="0" max="1000" value="0" class="twin-slider" style="width:100%;margin-bottom:4px" />
      <div style="display:flex;gap:4px;align-items:center">
        <span style="font-size:10px;color:var(--cds-text-placeholder)">Speed:</span>
        <button class="twin-btn play-speed" data-speed="0.25" style="padding:2px 6px;font-size:10px">0.25x</button>
        <button class="twin-btn play-speed" data-speed="0.5" style="padding:2px 6px;font-size:10px">0.5x</button>
        <button class="twin-btn play-speed" data-speed="1" style="padding:2px 6px;font-size:10px">1x</button>
        <button class="twin-btn play-speed" data-speed="2" style="padding:2px 6px;font-size:10px">2x</button>
        <button class="twin-btn play-speed" data-speed="4" style="padding:2px 6px;font-size:10px">4x</button>
      </div>
    </div>
    <div class="twin-control-section">
      <h4><span class="sec-ico">✥</span> Movement</h4>
      <div class="twin-movement-grid">
        <button class="twin-btn move-btn" data-cmd="q" title="Forward-left">↖</button>
        <button class="twin-btn move-btn" data-cmd="f" title="Forward">↑<span>Forward</span></button>
        <button class="twin-btn move-btn" data-cmd="e" title="Forward-right">↗</button>
        <button class="twin-btn move-btn" data-cmd="t" title="Turn left">⟲<span>Turn L</span></button>
        <button class="twin-btn move-btn stop-btn" data-cmd="s" title="Stop">■<span>Stop</span></button>
        <button class="twin-btn move-btn" data-cmd="y" title="Turn right"><span>Turn R</span>⟳</button>
        <button class="twin-btn move-btn" data-cmd="z" title="Back-left">↙</button>
        <button class="twin-btn move-btn" data-cmd="b" title="Back">↓<span>Back</span></button>
        <button class="twin-btn move-btn" data-cmd="x" title="Back-right">↘</button>
      </div>
    </div>
    <div class="twin-control-section">
      <button class="twin-btn estop-btn" id="twin-estop">EMERGENCY STOP</button>
    </div>
  `;
  parent.appendChild(containerEl);

  // Gripper toggle — firmware commands are no/nc
  const gripperBtn = containerEl.querySelector('#gripper-toggle') as HTMLButtonElement;
  gripperBtn.addEventListener('click', () => {
    const open = !getTwinState().gripperOpen;
    updateTwinState({ gripperOpen: open });
    gripperBtn.textContent = open ? 'Gripper: Open' : 'Gripper: Closed';
    if (!isSim()) sendMovementCommand(open ? 'no' : 'nc').catch(() => {});
  });

  // Tilt slider — update model live, send angle once on release
  const tiltSlider = containerEl.querySelector('#tilt-slider') as HTMLInputElement;
  const tiltValue = containerEl.querySelector('#tilt-value') as HTMLElement;
  unsubscribeTilt?.();
  unsubscribeTilt = onTwinStateChange(({ tiltAngle }) => {
    if (tiltSlider.valueAsNumber === tiltAngle) return;
    tiltSlider.value = String(tiltAngle);
    tiltValue.textContent = tiltAngle + '°';
  });
  tiltSlider.addEventListener('input', () => {
    const val = parseInt(tiltSlider.value, 10);
    tiltValue.textContent = val + '°';
    updateTwinState({ tiltAngle: val });
  });
  tiltSlider.addEventListener('change', () => {
    const val = parseInt(tiltSlider.value, 10);
    if (!isSim() && Number.isFinite(val)) sendMovementCommand(`ta${val}`).catch(() => {});
  });

  // Lifter slider with limit switch indicators
  const lifterSlider = containerEl.querySelector('#lifter-slider') as HTMLInputElement;
  const lifterValue = containerEl.querySelector('#lifter-value') as HTMLElement;
  const lifterBotLimit = containerEl.querySelector('#lifter-bottom-limit') as HTMLElement;
  const lifterTopLimit = containerEl.querySelector('#lifter-top-limit') as HTMLElement;

  function updateLifterLimits(val: number) {
    lifterBotLimit.classList.toggle('active', val <= 1);
    lifterTopLimit.classList.toggle('active', val >= 99);
  }

  lifterSlider.addEventListener('input', () => {
    const val = parseInt(lifterSlider.value, 10);
    lifterValue.textContent = val + '%';
    updateLifterLimits(val);
    updateTwinState({ lifterHeight: val });
  });
  updateLifterLimits(parseInt(lifterSlider.value, 10));

  const lifterUpBtn = containerEl.querySelector('#lifter-up-btn') as HTMLButtonElement;
  const lifterDownBtn = containerEl.querySelector('#lifter-down-btn') as HTMLButtonElement;
  const moveLifter = (delta: number, command: string) => {
    const next = Math.max(0, Math.min(100, parseInt(lifterSlider.value, 10) + delta));
    lifterSlider.value = String(next);
    lifterValue.textContent = next + '%';
    updateLifterLimits(next);
    updateTwinState({ lifterHeight: next });
    if (!isSim()) sendMovementCommand(command).catch(() => {});
  };
  lifterUpBtn.addEventListener('click', () => moveLifter(10, 'u'));
  lifterDownBtn.addEventListener('click', () => moveLifter(-10, 'd'));

  // --- Waypoint recording ---
  const pathSelector = containerEl.querySelector('#path-selector') as HTMLSelectElement;
  const clearPathBtn = containerEl.querySelector('#clear-path') as HTMLButtonElement;
  const loadExamplesBtn = containerEl.querySelector('#load-example-paths') as HTMLButtonElement;
  const wpRecordBtn = containerEl.querySelector('#wp-record-btn') as HTMLButtonElement;
  const wpStopBtn = containerEl.querySelector('#wp-stop-btn') as HTMLButtonElement;
  const wpCountEl = containerEl.querySelector('#wp-count') as HTMLElement;

  let wpRecCount = 0;

  function refreshPathList() {
    const currentVal = pathSelector.value;
    pathSelector.innerHTML = '';
    const placeholder = document.createElement('option');
    placeholder.value = '';
    placeholder.textContent = 'Select path to display';
    pathSelector.appendChild(placeholder);

    // Built-in examples grouped by scenario (no backend/DB required).
    const scenarios: string[] = [];
    EXAMPLE_PATHS.forEach((p) => { if (!scenarios.includes(p.scenarioName)) scenarios.push(p.scenarioName); });
    scenarios.forEach((scenarioName) => {
      const group = document.createElement('optgroup');
      group.label = `Example: ${scenarioName}`;
      EXAMPLE_PATHS.filter((p) => p.scenarioName === scenarioName).forEach((example) => {
        const option = document.createElement('option');
        option.value = localValue(example);
        option.textContent = `${example.name} (${example.waypoints.length} wp) — ${example.description}`;
        group.appendChild(option);
      });
      pathSelector.appendChild(group);
    });

    // Saved paths from the backend, when available.
    fetchPaths().then((data) => {
      if (!data.paths || data.paths.length === 0) return;
      const group = document.createElement('optgroup');
      group.label = 'Saved Paths (database)';
      data.paths.forEach((path) => {
        const option = document.createElement('option');
        option.value = String(path.id);
        option.textContent = `${path.name} (${path.waypoint_count} pts)`;
        group.appendChild(option);
      });
      pathSelector.appendChild(group);
    }).catch(() => {});

    if (currentVal) pathSelector.value = currentVal;
  }

  function refreshExamplesInfo() {
    const scenarioCount = new Set(EXAMPLE_PATHS.map((p) => p.scenarioName)).size;
    refreshPathList();
    alert(`${EXAMPLE_PATHS.length} built-in paths across ${scenarioCount} maps/patterns are ready in the dropdown.`);
  }

  loadExamplesBtn.addEventListener('click', refreshExamplesInfo);

  refreshPathList();

  wpRecordBtn.addEventListener('click', async () => {
    if (wpRecording) return;
    const name = prompt('Path name:', `Path ${Date.now() % 100000}`);
    if (!name) return;
    try {
      const res = await createPath(name, 'Recorded from twin controls');
      if (!res.success) throw new Error('Failed to create path');
      wpRecording = true;
      wpRecCount = 0;
      wpRecordBtn.disabled = true;
      wpStopBtn.disabled = false;
      wpCountEl.textContent = '0';
      // Auto-record waypoints every 500ms
      wpRecInterval = setInterval(async () => {
        if (!wpRecording) return;
        try {
          const r = await apiRecordWaypoint();
          if (r.success) {
            wpRecCount++;
            wpCountEl.textContent = String(wpRecCount);
          }
        } catch {}
      }, 500);
    } catch (e) {
      alert('Failed: ' + (e instanceof Error ? e.message : String(e)));
    }
  });

  wpStopBtn.addEventListener('click', async () => {
    if (!wpRecording) return;
    wpRecording = false;
    if (wpRecInterval) { clearInterval(wpRecInterval); wpRecInterval = null; }
    try {
      const res = await apiStopRecording();
      wpRecordBtn.disabled = false;
      wpStopBtn.disabled = true;
      wpCountEl.textContent = '0';
      refreshPathList();
      if (res.success) alert(`Path saved — ${res.waypoint_count} waypoints`);
    } catch {}
  });

  pathSelector.addEventListener('change', () => {
    stopAutoMode();
    clearAutoButtons();
    const example = exampleFromValue(pathSelector.value);
    if (example) {
      selectedExample = example;
      ensureScenario(example.scenarioName);
      loadLocalWaypointPath(example.waypoints);
      stopFollowBtn.disabled = true;
      followBtn.disabled = !isSim();
      return;
    }
    selectedExample = null;
    const pathId = parseInt(pathSelector.value, 10);
    if (!isNaN(pathId)) {
      loadWaypointPath(pathId);
      stopFollowBtn.disabled = true;
      followBtn.disabled = !isSim();
    }
  });

  clearPathBtn.addEventListener('click', () => {
    selectedExample = null;
    pathSelector.value = '';
    stopAutoMode();
    stopPathFollowing();
    clearWaypointPath();
    followBtn.disabled = true;
    stopFollowBtn.disabled = true;
  });

  // Follow path
  const followBtn = containerEl.querySelector('#follow-path-btn') as HTMLButtonElement;
  const stopFollowBtn = containerEl.querySelector('#stop-follow-btn') as HTMLButtonElement;

  followBtn.addEventListener('click', async () => {
    stopAutoMode();
    clearAutoButtons();
    if (!isSim()) {
      alert('Start simulation first');
      return;
    }
    const example = exampleFromValue(pathSelector.value);
    if (example) {
      selectedExample = example;
      ensureScenario(example.scenarioName);
      followBtn.disabled = true;
      stopFollowBtn.disabled = false;
      const ok = startLocalPathFollowing(example.waypoints);
      if (!ok) {
        followBtn.disabled = false;
        stopFollowBtn.disabled = true;
      }
      return;
    }
    const pathId = parseInt(pathSelector.value, 10);
    if (isNaN(pathId)) return;
    followBtn.disabled = true;
    stopFollowBtn.disabled = false;
    const ok = await startPathFollowing(pathId);
    if (!ok) {
      followBtn.disabled = false;
      stopFollowBtn.disabled = true;
    }
  });

  stopFollowBtn.addEventListener('click', () => {
    stopPathFollowing();
    followBtn.disabled = false;
    stopFollowBtn.disabled = true;
  });

  // Enable follow button when a path is selected during simulation
  followUiInterval = setInterval(() => {
    const mode = isSim();
    const hasPath = pathSelector.value !== '';
    const following = getFollowStatus().active;
    if (!following) {
      followBtn.disabled = !(mode && hasPath);
      stopFollowBtn.disabled = true;
    }
  }, 500);

  // Simulation controls
  const simPreset = containerEl.querySelector('#sim-preset') as HTMLSelectElement;
  const simStartBtn = containerEl.querySelector('#sim-start') as HTMLButtonElement;
  const simStopBtn = containerEl.querySelector('#sim-stop') as HTMLButtonElement;
  const simModeLabel = containerEl.querySelector('#sim-mode-label') as HTMLElement;

  function updateModeUi(sim: boolean) {
    simModeLabel.textContent = sim ? 'SIMULATION' : 'REAL';
    simModeLabel.style.color = sim ? 'var(--cds-support-warning)' : 'var(--cds-text-placeholder)';
  }

  function ensureScenario(scenarioName: string) {
    if (!isSim() || activeScenario !== scenarioName) {
      startSimulation(scenarioName);
      activeScenario = scenarioName;
      updateModeUi(true);
    }
    if (simPreset.value !== scenarioName) simPreset.value = scenarioName;
  }

  // Load simulation presets
  const presets = getSimulationPresets();
  presets.forEach((p) => {
    const option = document.createElement('option');
    option.value = p.name;
    option.textContent = `${p.name} — ${p.description}`;
    simPreset.appendChild(option);
  });
  if (presets.some((p) => p.name === 'Empty Room')) {
    simPreset.value = 'Empty Room';
  }
  const lineModeBtn = containerEl.querySelector('#mode-line-btn') as HTMLButtonElement;
  const wallModeBtn = containerEl.querySelector('#mode-wall-btn') as HTMLButtonElement;

  function clearAutoButtons() {
    lineModeBtn.classList.remove('mode-active');
    wallModeBtn.classList.remove('mode-active');
  }

  function startAutopilot(kind: 'line' | 'wall') {
    const scenarioName = kind === 'line' ? 'Line Course' : 'Wall Follow Arena';
    startSimulation(scenarioName);
    activeScenario = scenarioName;
    if (simPreset.value !== scenarioName) simPreset.value = scenarioName;
    selectedExample = null;
    pathSelector.value = '';
    clearWaypointPath();
    stopAutoMode();
    clearAutoButtons();
    const ok = kind === 'line' ? startLineFollow() : startWallFollow('left');
    if (ok) (kind === 'line' ? lineModeBtn : wallModeBtn).classList.add('mode-active');
    followBtn.disabled = true;
    stopFollowBtn.disabled = !ok;
    updateModeUi(true);
    return ok;
  }

  lineModeBtn.addEventListener('click', () => startAutopilot('line'));
  wallModeBtn.addEventListener('click', () => startAutopilot('wall'));

  simStartBtn.addEventListener('click', () => {
    const presetName = simPreset.value || 'Empty Room';
    activeScenario = presetName;
    startSimulation(presetName);
    updateModeUi(true);
    stopAutoMode();
    clearAutoButtons();
    const preset = presets.find((p) => p.name === presetName);
    if (preset?.autopilot === 'line' || preset?.autopilot === 'wall') {
      selectedExample = null;
      pathSelector.value = '';
      clearWaypointPath();
      const kind = preset.autopilot;
      const ok = kind === 'line' ? startLineFollow() : startWallFollow('left');
      if (ok) (kind === 'line' ? lineModeBtn : wallModeBtn).classList.add('mode-active');
      followBtn.disabled = true;
      stopFollowBtn.disabled = !ok;
      return;
    }

    const example = EXAMPLE_PATHS.find((p) => p.scenarioName === presetName);
    if (example) {
      selectedExample = example;
      pathSelector.value = localValue(example);
      loadLocalWaypointPath(example.waypoints);
      const ok = startLocalPathFollowing(example.waypoints);
      followBtn.disabled = ok;
      stopFollowBtn.disabled = !ok;
    } else {
      selectedExample = null;
      pathSelector.value = '';
      clearWaypointPath();
      followBtn.disabled = true;
      stopFollowBtn.disabled = true;
    }
  });

  simStopBtn.addEventListener('click', () => {
    stopSimulation();
    stopAutoMode();
    clearAutoButtons();
    activeScenario = null;
    updateModeUi(false);
    rrtStatusEl.style.display = 'none';
    followBtn.disabled = true;
    stopFollowBtn.disabled = true;
  });

  // RRT / follow status display
  const rrtStatusEl = containerEl.querySelector('#rrt-status') as HTMLElement;
  const rrtInfoEl = containerEl.querySelector('#rrt-info') as HTMLElement;

  rrtUiInterval = setInterval(() => {
    if (!isSim()) {
      rrtStatusEl.style.display = 'none';
      return;
    }
    rrtStatusEl.style.display = '';
    const auto = getAutoModeStatus();
    lineModeBtn.classList.toggle('mode-active', auto.mode === 'line' && auto.state !== 'done');
    wallModeBtn.classList.toggle('mode-active', auto.mode === 'wall' && auto.state !== 'done');
    const follow = getFollowStatus();
    const result = getRRTResult();
    if (auto.mode !== 'none') {
      const label = auto.mode === 'line' ? 'Line Follow' : 'Wall Follow';
      rrtInfoEl.textContent = `${label}: ${auto.state}${auto.detail ? ' · ' + auto.detail : ''}`;
    } else if (result) {
      rrtInfoEl.textContent = `${result.path.length} wp | tree ${result.tree.length} | ${result.reached ? 'reached' : 'partial'} | following ${follow.index}/${follow.total}`;
    } else if (follow.total > 0) {
      rrtInfoEl.textContent = follow.active
        ? `${selectedExample?.name ?? 'Path'}: following ${follow.index}/${follow.total}`
        : `${selectedExample?.name ?? 'Path'}: ${follow.total} waypoints ready`;
    } else {
      rrtInfoEl.textContent = 'Click 3D scene to set goal';
    }
  }, 500);

  // ── Map toggle ──
  let mapVisible = false;
  const toggleMapBtn = containerEl.querySelector('#toggle-map-btn') as HTMLButtonElement;
  toggleMapBtn.addEventListener('click', () => {
    mapVisible = !mapVisible;
    const mapPanel = document.getElementById('twin-map-panel');
    if (!mapPanel) return;
    if (mapVisible) {
      mapPanel.style.display = '';
      renderMap(mapPanel);
      toggleMapBtn.textContent = 'Hide 2D Map';
    } else {
      mapPanel.style.display = 'none';
      destroyMap();
      toggleMapBtn.textContent = 'Show 2D Map';
    }
  });

  // Recording controls
  const recStartBtn = containerEl.querySelector('#rec-start') as HTMLButtonElement;
  const recStopBtn = containerEl.querySelector('#rec-stop') as HTMLButtonElement;
  const recFrames = containerEl.querySelector('#rec-frames') as HTMLElement;

  recStartBtn.addEventListener('click', () => {
    startRecording();
    recStartBtn.disabled = true;
    recStopBtn.disabled = false;
    recFrames.textContent = '0';
  });

  recStopBtn.addEventListener('click', () => {
    const recording = stopRecording();
    recStartBtn.disabled = false;
    recStopBtn.disabled = true;
    if (recording) {
      refreshPlaybackSelector();
    }
  });

  // Update recording frame count periodically
  recFrameInterval = setInterval(() => {
    if (isRecording()) {
      recFrames.textContent = String(getRecordingFrameCount());
    }
  }, 500);

  // Playback controls
  const playbackSelector = containerEl.querySelector('#playback-selector') as HTMLSelectElement;
  const playPlayBtn = containerEl.querySelector('#play-play') as HTMLButtonElement;
  const playPauseBtn = containerEl.querySelector('#play-pause') as HTMLButtonElement;
  const playStopBtn = containerEl.querySelector('#play-stop') as HTMLButtonElement;
  const playbackScrub = containerEl.querySelector('#playback-scrub') as HTMLInputElement;

  function refreshPlaybackSelector() {
    const recordings = loadAllRecordings();
    playbackSelector.innerHTML = '<option value="">No recording loaded</option>';
    recordings.forEach((rec) => {
      const option = document.createElement('option');
      option.value = rec.name;
      const dur = (rec.duration / 1000).toFixed(1);
      option.textContent = `${rec.name} (${rec.frames.length} frames, ${dur}s)`;
      playbackSelector.appendChild(option);
    });
  }

  refreshPlaybackSelector();

  playbackSelector.addEventListener('change', () => {
    const name = playbackSelector.value;
    if (!name) return;
    const recordings = loadAllRecordings();
    const rec = recordings.find((r) => r.name === name);
    if (rec) {
      loadPlayback(rec);
      playPlayBtn.disabled = false;
    }
  });

  playPlayBtn.addEventListener('click', () => {
    startPlayback(
      (frame, progress) => {
        const f = frame as {
          x: number; y: number; heading: number;
          sensors?: Recording['frames'][number]['sensors'];
          gripperOpen?: boolean; tiltAngle?: number; lifterHeight?: number; aiMode?: string;
        };
        updateTwinState({
          position: { x: f.x, y: f.y, z: 0, roll: 0, pitch: 0, yaw: f.heading },
          heading: f.heading,
          ...(f.sensors ? { sensors: f.sensors } : {}),
          ...(typeof f.gripperOpen === 'boolean' ? { gripperOpen: f.gripperOpen } : {}),
          ...(typeof f.tiltAngle === 'number' ? { tiltAngle: f.tiltAngle } : {}),
          ...(typeof f.lifterHeight === 'number' ? { lifterHeight: f.lifterHeight } : {}),
        });
        playbackScrub.value = String(Math.round(progress.progress * 1000));
      },
      () => {
        playPlayBtn.disabled = false;
        playPauseBtn.disabled = true;
        playStopBtn.disabled = true;
      }
    );
    playPlayBtn.disabled = true;
    playPauseBtn.disabled = false;
    playStopBtn.disabled = false;
  });

  playPauseBtn.addEventListener('click', () => {
    const state = getPlaybackState();
    if (state === 'playing') {
      pausePlayback();
      playPauseBtn.textContent = 'Resume';
    } else {
      resumePlayback();
      playPauseBtn.textContent = 'Pause';
    }
  });

  playStopBtn.addEventListener('click', () => {
    stopPlayback();
    playPlayBtn.disabled = false;
    playPauseBtn.disabled = true;
    playStopBtn.disabled = true;
    playPauseBtn.textContent = 'Pause';
    playbackScrub.value = '0';
  });

  playbackScrub.addEventListener('input', () => {
    const pct = parseInt(playbackScrub.value) / 1000;
    const progress = getPlaybackProgress();
    if (progress) {
      seekPlaybackPercent(pct);
    }
  });

  // Speed buttons
  containerEl.querySelectorAll('.play-speed').forEach((btn) => {
    btn.addEventListener('click', () => {
      const speed = parseFloat((btn as HTMLElement).dataset.speed || '1');
      setPlaybackSpeed(speed);
    });
  });

  // Movement buttons — click-to-toggle (click once to start, click again or click Stop to stop)
  const SIM_CMD_MAP: Record<string, { vx: number; vy: number; omega: number }> = {
    f: { vx: 0, vy: 300, omega: 0 },
    b: { vx: 0, vy: -300, omega: 0 },
    q: { vx: -212, vy: 212, omega: 0 },
    e: { vx: 212, vy: 212, omega: 0 },
    z: { vx: -212, vy: -212, omega: 0 },
    x: { vx: 212, vy: -212, omega: 0 },
    t: { vx: 0, vy: 0, omega: -90 },
    y: { vx: 0, vy: 0, omega: 90 },
    s: { vx: 0, vy: 0, omega: 0 },
  };

  function stopActiveMovement() {
    if (!activeMovementCmd) return;
    activeMovementCmd = null;
    if (isSim()) {
      stopSimulationRobot();
    } else {
      sendMovementCommand('s').catch(() => {});
    }
    containerEl?.querySelectorAll('.move-btn').forEach((b) => b.classList.remove('active'));
  }

  function handleMovementClick(cmd: string) {
    if (cmd === 's') {
      stopPathFollowing();
      stopActiveMovement();
      return;
    }

    if (activeMovementCmd === cmd) {
      stopActiveMovement();
      return;
    }

    // Stop path following so manual commands are not overridden.
    if (getFollowStatus().active) {
      stopPathFollowing();
      followBtn.disabled = false;
      stopFollowBtn.disabled = true;
    }

    stopActiveMovement();
    stopAutoMode();
    clearAutoButtons();
    activeMovementCmd = cmd;

    containerEl?.querySelectorAll('.move-btn').forEach((b) => b.classList.remove('active'));
    containerEl?.querySelector(`.move-btn[data-cmd="${cmd}"]`)?.classList.add('active');

    if (isSim()) {
      const vel = SIM_CMD_MAP[cmd];
      if (vel) commandSimulation(vel.vx, vel.vy, vel.omega);
    } else {
      sendMovementCommand(cmd).catch(() => {});
    }
  }

  let lastTouchTime = 0;

  containerEl.querySelectorAll('.move-btn').forEach((btn) => {
    const cmd = (btn as HTMLElement).dataset.cmd;
    if (!cmd) return;

    // Touch events — fire immediately, suppress subsequent click
    btn.addEventListener('touchstart', (e) => {
      e.preventDefault();
      lastTouchTime = Date.now();
      handleMovementClick(cmd);
    }, { passive: false });

    // Mouse click — skip if a touch just fired (<100ms ago)
    btn.addEventListener('click', (e) => {
      e.preventDefault();
      if (Date.now() - lastTouchTime < 100) return;
      handleMovementClick(cmd);
    });
  });

  // Emergency stop
  const estopBtn = containerEl.querySelector('#twin-estop') as HTMLButtonElement;
  estopBtn.addEventListener('click', async () => {
    activeMovementCmd = null;
    stopPathFollowing();
    stopSimulationRobot();
    stopAutoMode();
    clearAutoButtons();
    containerEl?.querySelectorAll('.move-btn').forEach((b) => b.classList.remove('active'));
    followBtn.disabled = false;
    stopFollowBtn.disabled = true;
    try {
      await emergencyStop();
    } catch {
      // Best effort; local simulation is already stopped.
    }
  });

  if (motionLeaseLostHandler) window.removeEventListener('motion-lease-lost', motionLeaseLostHandler);
  motionLeaseLostHandler = () => {
    activeMovementCmd = null;
    containerEl?.querySelectorAll('.move-btn').forEach((b) => b.classList.remove('active'));
  };
  window.addEventListener('motion-lease-lost', motionLeaseLostHandler);

  // Sync mode label and preselect the default arena + example path.
  if (isSim()) {
    activeScenario = 'Empty Room';
    updateModeUi(true);
    const firstExample = EXAMPLE_PATHS.find((p) => p.scenarioName === 'Empty Room');
    if (firstExample) {
      selectedExample = firstExample;
      pathSelector.value = localValue(firstExample);
      loadLocalWaypointPath(firstExample.waypoints);
      followBtn.disabled = false;
      stopFollowBtn.disabled = true;
    }
  }
}

export function destroyTwinControls() {
  unsubscribeTilt?.();
  unsubscribeTilt = undefined;
  if (motionLeaseLostHandler) {
    window.removeEventListener('motion-lease-lost', motionLeaseLostHandler);
    motionLeaseLostHandler = null;
  }
  if (recFrameInterval) {
    clearInterval(recFrameInterval);
    recFrameInterval = null;
  }
  if (followUiInterval) {
    clearInterval(followUiInterval);
    followUiInterval = null;
  }
  if (rrtUiInterval) {
    clearInterval(rrtUiInterval);
    rrtUiInterval = null;
  }
  if (wpRecInterval) {
    clearInterval(wpRecInterval);
    wpRecInterval = null;
  }
  if (wpRecording) {
    wpRecording = false;
    apiStopRecording().catch(() => {});
  }
  if (isRecording()) {
    stopRecording();
  }
  activeMovementCmd = null;
  if (containerEl) {
    containerEl.remove();
    containerEl = null;
  }
}

export function syncSlidersToState() {
  const state = getTwinState();
  const lifterSlider = containerEl?.querySelector('#lifter-slider') as HTMLInputElement | null;
  if (lifterSlider) lifterSlider.value = String(state.lifterHeight);
  const tiltSlider = containerEl?.querySelector('#tilt-slider') as HTMLInputElement | null;
  if (tiltSlider) tiltSlider.value = String(state.tiltAngle);
}
