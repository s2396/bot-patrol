/* 应用外壳：左侧导航 + 顶栏 + 页面容器 */
const { ref, computed, watch, onMounted, onUnmounted } = Vue;

import {
  state, PAGES, pageMeta, setPage, setTheme, connectEvents,
  robot, patrol, estop, toggleSimulation, refreshRoutes, listMaps,
  refreshImages, refreshSettings,
} from './store.js';
import { modeText } from './format.js';

import Icon from './components/icon.js';
import MapCanvas from './components/map-canvas.js';
import DualMap from './components/dual-map.js';
import CameraView from './components/camera-view.js';
import TeleopPad from './components/teleop-pad.js';
import Viewer3D from './components/viewer3d.js';
import MappingPage from './pages/mapping.js';
import MapsPage from './pages/maps.js';
import NavigationPage from './pages/navigation.js';
import PatrolPage from './pages/patrol.js';
import ImagesPage from './pages/images.js';
import MonitorPage from './pages/monitor.js';
import SettingsPage from './pages/settings.js';

const COMPONENTS = {
  mapping: 'MappingPage',
  maps: 'MapsPage',
  navigation: 'NavigationPage',
  patrol: 'PatrolPage',
  images: 'ImagesPage',
  monitor: 'MonitorPage',
  settings: 'SettingsPage',
};

const GROUPS = [
  {
    label: '工作台',
    items: PAGES.filter((item) => ['mapping', 'maps', 'navigation', 'patrol', 'images'].includes(item.id)),
  },
  {
    label: '系统',
    items: PAGES.filter((item) => ['monitor', 'settings'].includes(item.id)),
  },
];

const Root = {
  name: 'App',
  setup() {
    const toastVisible = ref(false);
    let toastTimer = null;
    let timerRoutes = null;
    let timerImages = null;

    const pageComp = computed(() => COMPONENTS[state.page] || 'MappingPage');
    const mode = computed(() => robot.value.mode || 'idle');
    const running = computed(() => !!patrol.value.running);
    const busy = (key) => !!state.busy[key];

    function go(id) {
      setPage(id);
      window.scrollTo({ top: 0, behavior: 'smooth' });
    }

    watch(() => state.toast.id, () => {
      if (!state.toast.id) return;
      toastVisible.value = true;
      clearTimeout(toastTimer);
      toastTimer = setTimeout(() => { toastVisible.value = false; }, 2800);
    });

    function syncHash() {
      const id = (window.location.hash || '').replace('#', '');
      if (id) setPage(id);
    }

    onMounted(() => {
      setTheme(state.theme);
      syncHash();
      window.addEventListener('hashchange', syncHash);
      connectEvents();
      refreshRoutes();
      listMaps();
      refreshImages(24);
      refreshSettings();
      timerRoutes = setInterval(refreshRoutes, 30000);
      timerImages = setInterval(() => refreshImages(24), 15000);
    });

    onUnmounted(() => {
      clearTimeout(toastTimer);
      if (timerRoutes) clearInterval(timerRoutes);
      if (timerImages) clearInterval(timerImages);
      window.removeEventListener('hashchange', syncHash);
    });

    return {
      state, pageMeta, GROUPS, pageComp, mode, running, busy, toastVisible,
      robot, modeText, go, estop, toggleSimulation,
    };
  },
  template: `
    <div class="app-shell">
      <aside class="sidebar">
        <div class="brand">
          <div class="brand-mark"><Icon name="compass" :size="20" /></div>
          <div class="brand-text">
            <strong>FishBot</strong>
            <span>巡检控制台</span>
          </div>
        </div>

        <nav class="nav">
          <div class="nav-group" v-for="group in GROUPS" :key="group.label">
            <p class="nav-label">{{ group.label }}</p>
            <button v-for="item in group.items" :key="item.id"
                    class="nav-item" :class="{ active: state.page === item.id }"
                    @click="go(item.id)">
              <Icon :name="item.icon" :size="18" />
              <span class="nav-name">{{ item.name }}</span>
              <span class="nav-dot" v-if="item.id === 'patrol' && running"></span>
            </button>
          </div>
        </nav>

        <div class="sidebar-foot">
          <div class="conn">
            <span class="dot" :class="state.connected ? 'on' : 'off'"></span>
            <span>{{ state.connected ? '已连接 ROS' : '连接断开，重连中…' }}</span>
          </div>
          <p class="version">v{{ (state.settings && state.settings.version) || '1.0.0' }}</p>
        </div>
      </aside>

      <div class="workspace">
        <header class="topbar">
          <div class="top-title">
            <h1>{{ pageMeta.name }}</h1>
            <span>{{ pageMeta.desc }}</span>
          </div>
          <div class="top-actions">
            <span class="chip" :class="mode !== 'idle' ? 'on' : ''">{{ modeText(mode) }}</span>
            <span class="chip mono" v-if="robot.pose" title="机器人位姿 x / y / yaw">
              {{ robot.pose[0].toFixed(2) }}, {{ robot.pose[1].toFixed(2) }}, {{ (robot.pose[2] * 180 / Math.PI).toFixed(0) }}°
            </span>
            <button class="btn ghost sm" :disabled="busy('sim')" @click="toggleSimulation">
              <Icon :name="robot.sim_running ? 'stop' : 'play'" :size="14" />
              {{ robot.sim_running ? '停止仿真' : '启动仿真' }}
            </button>
            <button class="btn danger sm" :disabled="busy('estop')" @click="estop">
              <Icon name="zap" :size="14" /> 急停
            </button>
          </div>
        </header>

        <main class="content">
          <component :is="pageComp" :key="state.page" />
        </main>
      </div>

      <transition name="toast">
        <div class="toast" v-if="toastVisible" :class="{ err: state.toast.error }">
          {{ state.toast.text }}
        </div>
      </transition>
    </div>`,
};

const app = Vue.createApp(Root);
app.component('Icon', Icon);
app.component('MapCanvas', MapCanvas);
app.component('DualMap', DualMap);
app.component('CameraView', CameraView);
app.component('TeleopPad', TeleopPad);
app.component('Viewer3D', Viewer3D);
app.component('MappingPage', MappingPage);
app.component('MapsPage', MapsPage);
app.component('NavigationPage', NavigationPage);
app.component('PatrolPage', PatrolPage);
app.component('ImagesPage', ImagesPage);
app.component('MonitorPage', MonitorPage);
app.component('SettingsPage', SettingsPage);
app.mount('#app');
