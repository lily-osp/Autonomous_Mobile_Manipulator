// Main entry point — wires tabs, SSE sensor stream, and components

import { SensorSocket } from './websocket';
import { initDashboard, destroyDashboard } from './components/dashboard';
import { initMovement, destroyMovement } from './components/movement';
import { initManipulator, destroyManipulator } from './components/manipulator';
import { initAutomations, destroyAutomations } from './components/automations';
import { renderAiControl, destroyAiControl } from './components/ai-control';
import { destroyMap } from './components/map-view';
import { initDigitalTwin, destroyDigitalTwin, getSimulationMode, stopPathFollowing, stopSimulationRobot, setTwinCameraView, setTwinCameraFollow, setSensorLabelsVisible } from './components/digital-twin';
import { initTwinHud, destroyTwinHud } from './components/twin-hud';
import { initTwinControls, destroyTwinControls } from './components/twin-controls';
import { initSystem, destroySystem } from './components/system';
import { emergencyStop } from './api';
import { updateFromSensorData } from './state/twin-state';

const socket = new SensorSocket();

const TABS = ['dashboard', 'movement', 'manipulator', 'twin', 'automations', 'ai', 'system'] as const;
type Tab = (typeof TABS)[number];

const initFns: Record<Tab, (el: HTMLElement) => void> = {
  dashboard: initDashboard,
  movement: initMovement,
  manipulator: initManipulator,
  twin: initTwinTab,
  automations: initAutomations,
  ai: renderAiControl,
  system: initSystem,
};

const destroyFns: Record<Tab, () => void> = {
  dashboard: destroyDashboard,
  movement: destroyMovement,
  manipulator: destroyManipulator,
  twin: destroyTwinTab,
  automations: destroyAutomations,
  ai: destroyAiControl,
  system: destroySystem,
};

let activeTab: Tab = 'dashboard';

function initTwinTab(el: HTMLElement) {
  el.innerHTML = `
    <div class="twin-layout">
      <div class="twin-viewport" id="twin-viewport">
        <div class="twin-viewport-actions">
          <button class="twin-view-btn" id="twin-view-labels" title="Sensor labels">Aa</button>
          <button class="twin-view-btn active" id="twin-view-follow" title="Follow robot">◎</button>
          <button class="twin-view-btn" id="twin-view-top" title="Top-down view">▦</button>
          <button class="twin-view-btn" id="twin-view-reset" title="Reset camera">↺</button>
        </div>
        <div class="twin-viewport-hint">
          ✦ Drag orbit &nbsp;·&nbsp; scroll zoom &nbsp;·&nbsp; click floor to plan RRT*
        </div>
      </div>
      <div class="twin-sidebar" id="twin-sidebar"></div>
    </div>
    <div class="twin-map-panel" id="twin-map-panel" style="display:none"></div>
  `;
  const viewport = document.getElementById('twin-viewport');
  const sidebar = document.getElementById('twin-sidebar');
  if (viewport) {
    initDigitalTwin(viewport);
    initTwinHud(viewport);
  }
  if (sidebar) {
    initTwinControls(sidebar);
  }
  let labels = false;
  const labelsBtn = document.getElementById('twin-view-labels');
  labelsBtn?.addEventListener('click', () => {
    labels = !labels;
    labelsBtn.classList.toggle('active', labels);
    setSensorLabelsVisible(labels);
  });
  document.getElementById('twin-view-top')?.addEventListener('click', () => setTwinCameraView('top'));
  document.getElementById('twin-view-reset')?.addEventListener('click', () => setTwinCameraView('perspective'));
  let follow = true;
  const followBtn = document.getElementById('twin-view-follow');
  followBtn?.addEventListener('click', () => {
    follow = !follow;
    followBtn.classList.toggle('active', follow);
    setTwinCameraFollow(follow);
  });
}

function destroyTwinTab() {
  destroyDigitalTwin();
  destroyTwinHud();
  destroyTwinControls();
  destroyMap();
}

function switchTab(tab: Tab) {
  if (tab === activeTab) return;

  destroyFns[activeTab]();

  TABS.forEach((t) => {
    const panel = document.getElementById(`tab-${t}`);
    if (panel) panel.classList.remove('active');
  });

  document.querySelectorAll('.nav-item').forEach((btn) => btn.classList.remove('active'));

  const panel = document.getElementById(`tab-${tab}`);
  if (panel) panel.classList.add('active');

  const navBtn = document.querySelector(`.nav-item[data-tab="${tab}"]`);
  if (navBtn) navBtn.classList.add('active');

  activeTab = tab;

  if (panel) {
    initFns[tab](panel);
  }
}

document.querySelectorAll('.nav-item').forEach((btn) => {
  btn.addEventListener('click', () => {
    const tab = (btn as HTMLElement).dataset.tab as Tab;
    if (tab && TABS.includes(tab)) switchTab(tab);
  });
});

const defaultPanel = document.getElementById(`tab-${activeTab}`);
if (defaultPanel) {
  initFns[activeTab](defaultPanel);
}

// Deep link: /#twin opens the Digital Twin directly.
const hashTab = location.hash.replace(/^#/, '') as Tab;
if (TABS.includes(hashTab) && hashTab !== activeTab) {
  switchTab(hashTab);
}

// Sensor stream feeds the twin HUD/sensor state in real mode. Local client
// simulation owns its own sensor state.
socket.onSensorData((data) => {
  if (getSimulationMode() === 'simulation') return;
  updateFromSensorData(data);
});

socket.connect();

// Header emergency stop: stop both the dashboard command stream and twin motion.
const estopBtn = document.getElementById('emergency-stop');
if (estopBtn) {
  estopBtn.addEventListener('click', async () => {
    estopBtn.classList.add('active');
    stopPathFollowing();
    stopSimulationRobot();
    try {
      await emergencyStop();
    } catch {
      // Best effort
    }
    setTimeout(() => estopBtn.classList.remove('active'), 1000);
  });
}

window.addEventListener('pagehide', () => {
  stopPathFollowing();
  stopSimulationRobot();
  socket.destroy();
});
