/* 建图页（布局参考 slam-autonav-console）：
   左侧 3D 实时视口（图层 / 视角 / 位姿 / 高程色标）+ 指标条，
   右侧按步骤操作：① 启动仿真 ② 开始建图 ③ 遥控移动 ④ 保存地图（2D + 3D，含 3D 地图库） */
const { ref, reactive, computed, watch, onMounted, onUnmounted } = Vue;

import {
  state, mapMeta, robot, map3d, saveMap, saveMap3d, listMaps3d, deleteMap3d,
  listWorlds, setSelectedWorld, setMode, toggleSimulation, resetToHome,
  restartMapping, fetchMap3dFrame, fetchMap3dCloud, refreshLiveMap, notify,
  startExplore, stopExplore,
} from '../store.js';
import { fmt, modeText } from '../format.js';

const LAYER_DEFS = [
  { key: 'cloud', label: '点云' },
  { key: 'scan', label: '扫描' },
  { key: 'traj', label: '轨迹' },
  { key: 'grid', label: '网格' },
];
const VIEW_MODES = [
  { key: 'follow', label: '跟随' },
  { key: 'free', label: '自由' },
  { key: 'top', label: '俯视' },
];
const SOURCE_TEXT = { depth: '深度相机', scan: '激光雷达', lidar3d: '3D 激光雷达 LIO' };
const NAME_RE = /^[A-Za-z0-9_-]{1,64}$/;

/** 建图实时帧（P3DF）：24 字节头 + 点云 xyz + 扫描 xyz + 轨迹 xy + 点云 rgb */
function decodeFrame(buffer) {
  const bytes = new Uint8Array(buffer);
  if (String.fromCharCode(...bytes.subarray(0, 4)) !== 'P3DF') {
    throw new Error('实时帧格式不正确');
  }
  const view = new DataView(buffer);
  const flags = view.getUint8(5);
  const cloudCount = view.getUint32(12, true);
  const scanCount = view.getUint32(16, true);
  const trajCount = view.getUint32(20, true);
  let offset = 24;
  const cloudXyz = new Float32Array(buffer, offset, cloudCount * 3);
  offset += cloudCount * 12;
  const scanXyz = new Float32Array(buffer, offset, scanCount * 3);
  offset += scanCount * 12;
  const trajXy = new Float32Array(buffer, offset, trajCount * 2);
  offset += trajCount * 8;
  const cloudRgb = (flags & 1) ? new Uint8Array(buffer, offset, cloudCount * 3) : null;
  return { cloudXyz, cloudRgb, scanXyz, trajXy };
}

/** 已保存 3D 地图（P3DM）：16 字节头 + xyz + rgb */
function decodeCloud(buffer) {
  const bytes = new Uint8Array(buffer);
  if (String.fromCharCode(...bytes.subarray(0, 4)) !== 'P3DM') {
    throw new Error('点云数据格式不正确');
  }
  const view = new DataView(buffer);
  const flags = view.getUint8(5);
  const count = view.getUint32(8, true);
  const xyz = new Float32Array(buffer, 16, count * 3);
  const rgb = (flags & 1) ? new Uint8Array(buffer, 16 + count * 12, count * 3) : null;
  return { xyz, rgb, count };
}

function suggestName() {
  const d = new Date();
  const p = (n) => String(n).padStart(2, '0');
  return `map_${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}`;
}

function fmtDuration(seconds) {
  const total = Math.max(0, Number(seconds) || 0);
  if (total < 60) return `${total.toFixed(0)} s`;
  return `${Math.floor(total / 60)}m${String(Math.floor(total % 60)).padStart(2, '0')}s`;
}

export default {
  name: 'MappingPage',
  setup() {
    const viewer = ref(null);
    const viewMode = ref('free');
    const viewTab = ref('3d');
    const pointSize = ref(1);
    const colorMode = ref('rgb');
    const layers = reactive({ cloud: true, scan: true, traj: true, grid: true });
    const liveMapReady = ref(false);
    const mapName = ref('');
    const namePlaceholder = ref(suggestName());
    const viewing = ref('');
    const library = ref([]);
    const lastSaved = ref(null);

    const busy = (key) => !!state.busy[key];
    const mode = computed(() => robot.value.mode || 'idle');
    const simRunning = computed(() => !!robot.value.sim_running);
    const mapping = computed(() => mode.value === 'mapping');
    const explore = computed(() => (state.status && state.status.explore) || {});
    const exploring = computed(() => !!explore.value.running);
    const live = computed(() => !viewing.value);
    const has3d = computed(() => (map3d.value.voxels || 0) > 0);
    // 2D 栅格是否可用取决于实时 /map 是否在发布（建图中轮询刷新），
    // 不能只看静态地图是否加载：以前没人调 refreshLiveMap，导致 has2d 恒为 false，
    // 保存地图时只写出 3D PLY、2D yaml/pgm 丢失。
    const has2d = computed(() => liveMapReady.value);
    const rasterSrc = computed(() => {
      if (!has2d.value) return '';
      return `/api/v1/map/image?v=${mapMeta.value.version ?? 0}`;
    });
    const hasData = computed(() => !live.value || has3d.value || has2d.value);
    const saving = computed(() => busy('map-save') || busy('map3d-save'));
    const nameInvalid = computed(() => mapName.value !== '' && !NAME_RE.test(mapName.value));
    const canSave = computed(() => live.value && !saving.value && !nameInvalid.value
      && (has2d.value || has3d.value));
    const worlds = computed(() => state.worlds || []);
    const selectedWorld = computed(() => state.selectedWorld);
    const selectedWorldInfo = computed(() => worlds.value.find(
      (item) => item.file === selectedWorld.value) || null);
    // 视口顶部展示当前场景：仿真运行中取实际运行的场景，否则显示已选场景
    const sceneInfo = computed(() => {
      const running = robot.value.sim_world;
      if (simRunning.value && running && running.file) {
        return worlds.value.find((item) => item.file === running.file)
          || running;
      }
      return selectedWorldInfo.value || robot.value.sim_world || null;
    });

    function selectWorld(file) {
      if (simRunning.value) return;
      setSelectedWorld(file);
    }

    function startOrStop() {
      if (simRunning.value) {
        toggleSimulation();
        return;
      }
      if (!selectedWorld.value) {
        notify('请先选择仿真场景', true);
        return;
      }
      toggleSimulation(selectedWorld.value);
    }

    const pose = computed(() => {
      const fromTf = map3d.value.pose;
      if (fromTf) return fromTf;
      const fromStatus = robot.value.pose;
      return Array.isArray(fromStatus) ? fromStatus : null;
    });
    const zRange = computed(() => {
      const e = map3d.value.bounds;
      return e ? [e[2], e[5]] : null;
    });

    // ==================== 实时帧同步 ====================
    let timer = null;
    let mapTimer = null;
    let lastFetch = 0;
    let shownVersion = -1;

    async function syncFrame(force = false) {
      if (!live.value || viewTab.value !== '3d') return;
      const info = map3d.value;
      const now = Date.now();
      if (!force && (now - lastFetch < 800 || info.version === shownVersion)) return;
      if (!info.voxels) {
        shownVersion = info.version ?? 0;
        pointCountReset();
        return;
      }
      lastFetch = now;
      try {
        const buffer = await fetchMap3dFrame('/api/v1/map3d/frame?max=100000');
        if (!live.value) return;
        const frame = decodeFrame(buffer);
        shownVersion = info.version;
        const v = viewer.value;
        if (!v) return;
        v.setCloud(frame.cloudXyz, frame.cloudRgb);
        v.setScan(frame.scanXyz);
        v.setTrajectory(frame.trajXy);
      } catch (err) {
        notify(err.message || String(err), true);
      }
    }

    function pointCountReset() {
      if (viewer.value) viewer.value.clear();
    }

    // ==================== 2D 实时栅格同步 ====================
    async function syncLiveMap() {
      if (!mapping.value) {
        liveMapReady.value = false;
        return;
      }
      liveMapReady.value = await refreshLiveMap();
    }

    // ==================== 地图库回放 ====================
    async function loadWorlds() {
      await listWorlds();
      if (simRunning.value) {
        const file = robot.value.sim_world && robot.value.sim_world.file;
        if (file && worlds.value.some((item) => item.file === file)) {
          setSelectedWorld(file);
        }
      }
    }

    async function loadLibrary() {
      await listMaps3d();
      library.value = state.maps3d;
    }

    async function openMap(name) {
      try {
        const buffer = await fetchMap3dCloud(
          `/api/v1/map3d/library/${encodeURIComponent(name)}/cloud`);
        const cloud = decodeCloud(buffer);
        viewing.value = name;
        lastSaved.value = null;
        const v = viewer.value;
        if (v) {
          v.setCloud(cloud.xyz, cloud.rgb);
          v.setScan(new Float32Array(0));
          v.setTrajectory(new Float32Array(0));
        }
      } catch (err) {
        notify(err.message || String(err), true);
      }
    }

    function backToLive() {
      viewing.value = '';
      shownVersion = -1;
      syncFrame(true);
    }

    function download(name) {
      window.open(`/api/v1/map3d/library/${encodeURIComponent(name)}/file`, '_blank');
    }

    async function removeMap(name) {
      if (!window.confirm(`确定删除 3D 地图「${name}」？文件无法恢复。`)) return;
      const removed = await deleteMap3d(name);
      if (removed === null) return;
      library.value = state.maps3d;
      if (viewing.value === name) backToLive();
    }

    // ==================== 步骤操作 ====================
    function toggleExplore() {
      if (exploring.value) stopExplore();
      else startExplore();
    }

    function startMapping() {
      setMode('mapping').then(() => {
        shownVersion = -1;
      });
    }

    function stopMode() {
      setMode('stop');
    }

    function goHome() {
      resetToHome();
    }

    async function remap() {
      if (mapping.value
        && !window.confirm('当前这张图会被丢弃并重新开始建图，确定吗？')) {
        return;
      }
      await restartMapping();
      shownVersion = -1;
    }

    function resetView() {
      if (viewer.value) viewer.value.fit();
    }

    async function saveBoth() {
      if (!canSave.value) return;
      const name = mapName.value.trim() || namePlaceholder.value;
      const result = {
        name, has2d: false, has3d: false, points: 0,
        meshTriangles: 0, removedOutliers: 0, width: 0, height: 0, res: 0,
        preview: '',
      };
      lastSaved.value = null;
      if (has2d.value) {
        const saved2d = await saveMap(name);
        if (saved2d) {
          result.has2d = true;
          result.width = saved2d.width || mapMeta.value.width || 0;
          result.height = saved2d.height || mapMeta.value.height || 0;
          result.res = saved2d.resolution || mapMeta.value.resolution || 0;
          result.preview = `/api/v1/map/image?v=${Date.now()}`;
        }
      }
      if (has3d.value) {
        const saved3d = await saveMap3d(name);
        if (saved3d) {
          result.has3d = true;
          result.points = saved3d.points || 0;
          result.meshTriangles = saved3d.mesh_triangles || 0;
          result.removedOutliers = saved3d.removed_outliers || 0;
        }
      }
      library.value = state.maps3d;
      if (result.has2d || result.has3d) {
        lastSaved.value = result;
        mapName.value = '';
        namePlaceholder.value = suggestName();
      }
    }

    const metrics = computed(() => {
      const m = map3d.value;
      const e = m.bounds;
      return [
        { key: 'duration', label: '时长', value: fmtDuration(m.duration) },
        { key: 'length', label: '里程', value: `${(m.length || 0).toFixed(1)} m` },
        { key: 'voxels', label: '体素', value: (m.voxels || 0).toLocaleString() },
        { key: 'extent', label: '范围', value: e ? `${(e[3] - e[0]).toFixed(1)}×${(e[4] - e[1]).toFixed(1)} m` : '—' },
        { key: 'scanHz', label: '扫描频率', value: m.scan_hz ? `${m.scan_hz.toFixed(1)} Hz` : '—' },
        { key: 'odomHz', label: '位姿频率', value: m.odom_hz ? `${m.odom_hz.toFixed(1)} Hz` : '—' },
        { key: 'speed', label: '速度', value: `${(m.speed || 0).toFixed(2)} m/s` },
        { key: 'source', label: '点云来源', value: m.source ? SOURCE_TEXT[m.source] : '—' },
      ];
    });

    const currentStep = computed(() => {
      if (!simRunning.value) return 1;
      if (!mapping.value) return 2;
      if ((map3d.value.length || 0) > 1.0) return 4;
      return 3;
    });

    const waitTitle = computed(() => {
      if (!state.connected) return '正在连接控制台…';
      if (!simRunning.value) return '尚未启动仿真';
      if (!mapping.value) return '等待开始建图';
      return '等待点云数据…';
    });

    const waitHint = computed(() => {
      if (!state.connected) return '检查控制台服务是否在运行';
      if (!simRunning.value) return '点击右侧 ① 启动仿真，Gazebo 约需 10~20 秒加载';
      if (!mapping.value) return '点击右侧 ② 开始建图，SLAM 启动后会出现位姿与点云';
      return '深度相机或激光雷达正在对接，几秒内应出现点云';
    });

    const canSaveHint = computed(() => {
      if (nameInvalid.value) return '名称只能包含字母、数字、下划线与短横线（≤64 字符）';
      if (!live.value) return '当前在回放已保存的 3D 地图，返回实时后才能保存新地图';
      if (saving.value) return '正在保存…';
      if (!has2d.value && !has3d.value) return '还没有可保存的地图：先启动仿真并开始建图';
      const parts = [has2d.value ? '2D 栅格 → ~/bot/maps/' : '',
        has3d.value ? '3D 点云 → ~/bot/maps3d/' : ''].filter(Boolean);
      return `将保存 ${parts.join('，')}`;
    });

    const notices = computed(() => {
      const items = [];
      const info = robot.value;
      if (info.tilt && info.tilt.tilted) {
        items.push(`机器人已倾倒（横滚 ${info.tilt.roll}°、俯仰 ${info.tilt.pitch}°）：`
          + '2D 激光平面不再水平，建图必然漂移并在扫描到自身/地面时冒出黑点。'
          + '请「停止仿真」后重新启动，再重建地图');
      }
      if (!info.pose && !info.sim_running) {
        items.push('没有机器人数据：先点右侧 ① 启动仿真，或另开终端运行 gazebo.launch.py');
      }
      if (mode.value === 'idle' && info.pose) {
        items.push('机器人已在线但未开启建图，点击右侧 ② 开始建图启动 slam_toolbox');
      }
      if (mode.value === 'mapping' && !has2d.value) {
        items.push('正在等待 /map 栅格数据，slam_toolbox 启动后会自动出现');
      }
      if (mode.value === 'mapping' && map3d.value.source === 'scan') {
        items.push('当前点云来自 2D 激光兜底（没有收到深度相机点云），只覆盖激光扫描平面');
      }
      return items;
    });

    watch(() => robot.value.pose, (p) => {
      if (viewing.value) return;
      const src = pose.value;
      if (src && viewer.value) viewer.value.setPose(src[0], src[1], src[2] || 0);
    });
    watch(() => robot.value.mode, (m, old) => {
      if (m !== old) shownVersion = -1;
      if (m === 'mapping') {
        syncLiveMap();
      } else {
        liveMapReady.value = false;
      }
    });
    watch(viewTab, (tab) => {
      if (tab === '3d') syncFrame(true);
    });
    watch(() => (robot.value.sim_world && robot.value.sim_world.file) || '',
      (file) => {
        if (file && simRunning.value
          && worlds.value.some((item) => item.file === file)) {
          setSelectedWorld(file);
        }
      });
    watch(simRunning, (running) => {
      if (!running) return;
      const file = robot.value.sim_world && robot.value.sim_world.file;
      if (file && worlds.value.some((item) => item.file === file)) {
        setSelectedWorld(file);
      }
    });

    onMounted(async () => {
      await Promise.all([loadWorlds(), loadLibrary()]);
      const src = pose.value;
      if (src && viewer.value) viewer.value.setPose(src[0], src[1], src[2] || 0);
      syncFrame(true);
      syncLiveMap();
      timer = setInterval(() => syncFrame(), 900);
      mapTimer = setInterval(() => syncLiveMap(), 1000);
    });
    onUnmounted(() => {
      if (timer) clearInterval(timer);
      if (mapTimer) clearInterval(mapTimer);
    });

    return {
      state, robot, map3d, mapMeta, viewer,
      LAYER_DEFS, VIEW_MODES, layers, viewMode, viewTab, pointSize, colorMode,
      mapName, namePlaceholder, nameInvalid, viewing, library, lastSaved,
      mode, simRunning, mapping, live, has2d, has3d, hasData, saving, canSave,
      explore, exploring, toggleExplore,
      rasterSrc, pose, zRange, metrics, currentStep, notices, canSaveHint,
      waitTitle, waitHint,
      busy, fmt, modeText,
      worlds, selectedWorld, selectedWorldInfo, sceneInfo,
      startMapping, stopMode, startOrStop, selectWorld, loadWorlds,
      goHome, remap, resetView,
      saveBoth, loadLibrary, openMap, backToLive, download, removeMap,
    };
  },
  template: `
    <div class="page mapping-page">
      <div class="mapping-grid">
        <div class="stage-col">
          <section class="card viewport">
            <Viewer3D ref="viewer" :layers="layers" :view-mode="viewMode"
                      :point-size="pointSize" :color-mode="colorMode" />

            <img v-if="viewTab === '2d' && has2d" class="vp-raster"
                 :src="rasterSrc" alt="2D 栅格实时预览" />
            <div class="vp-raster-empty" v-else-if="viewTab === '2d'">
              <strong>还没有 2D 栅格数据</strong>
              <span>{{ mapping ? '等待 slam_toolbox 发布 /map…' : '先开始建图，/map 发布后这里会自动出现实时栅格' }}</span>
            </div>
            <div class="vp-raster-meta mono" v-if="viewTab === '2d' && has2d">
              {{ mapMeta.width }}×{{ mapMeta.height }} px · {{ fmt(mapMeta.resolution, 3) }} m/px
            </div>

            <div class="viewport-bar">
              <div class="vp-title">
                <span class="vp-dot" :class="{ on: mapping, warn: simRunning && !mapping }"></span>
                <strong>{{ viewTab === '2d' ? '2D 建图视口' : '3D 建图视口' }}</strong>
                <span class="muted">{{ live ? (mapping ? '实时采集中' : '实时待机') : '地图回放' }}</span>
              </div>
              <div class="vp-right">
                <div class="vp-scene" v-if="sceneInfo">
                  <Icon name="compass" :size="13" />
                  <span>{{ sceneInfo.name }}</span>
                  <span class="mono muted">{{ sceneInfo.file }}</span>
                </div>
                <div class="seg vp-tabs">
                  <button :class="{ on: viewTab === '3d' }" @click="viewTab = '3d'">3D 点云</button>
                  <button :class="{ on: viewTab === '2d' }" @click="viewTab = '2d'">2D 栅格</button>
                </div>
              </div>
            </div>

            <div class="hud tl" v-show="viewTab === '3d'">
              <button v-for="l in LAYER_DEFS" :key="l.key" class="layer"
                      :class="[l.key, { on: layers[l.key] }]" :aria-pressed="layers[l.key]"
                      @click="layers[l.key] = !layers[l.key]">
                <i class="swatch"></i>{{ l.label }}
              </button>
            </div>

            <div class="hud tr" v-show="viewTab === '3d'">
              <div class="seg">
                <button v-for="m in VIEW_MODES" :key="m.key" :class="{ on: viewMode === m.key }"
                        @click="viewMode = m.key">{{ m.label }}</button>
              </div>
              <button class="icon-btn" title="复位视角" @click="resetView">⤢</button>
            </div>

            <div class="alert" v-if="notices.length">
              <div v-for="(item, i) in notices" :key="i">{{ item }}</div>
            </div>

            <div class="replay-bar" v-if="!live && viewTab === '3d'">
              <span>回放：{{ viewing }}</span>
              <button class="btn ghost sm" @click="backToLive">返回实时</button>
            </div>

            <div class="hud bl mono" v-if="pose && live" v-show="viewTab === '3d'">
              <span><i>x</i>{{ pose[0].toFixed(2) }}</span>
              <span><i>y</i>{{ pose[1].toFixed(2) }}</span>
              <span><i>θ</i>{{ ((pose[2] || 0) * 180 / Math.PI).toFixed(0) }}°</span>
              <span><i>v</i>{{ (map3d.speed || 0).toFixed(2) }} m/s</span>
            </div>

            <div class="hud br" v-show="viewTab === '3d'">
              <div class="seg">
                <button :class="{ on: colorMode === 'rgb' }" @click="colorMode = 'rgb'">真彩</button>
                <button :class="{ on: colorMode === 'height' }" @click="colorMode = 'height'">高程</button>
              </div>
              <div class="legend-ramp" v-if="colorMode === 'height' && zRange">
                <span class="mono">{{ zRange[0].toFixed(1) }}</span>
                <i class="ramp"></i>
                <span class="mono">{{ zRange[1].toFixed(1) }} m</span>
              </div>
              <label class="size">
                <span>点径</span>
                <input class="range" type="range" min="0.5" max="3" step="0.25"
                       v-model.number="pointSize" />
              </label>
            </div>

            <div class="wait" v-if="!hasData && viewTab === '3d'">
              <div class="radar"><i></i></div>
              <div class="wait-title">{{ waitTitle }}</div>
              <div class="wait-hint">{{ waitHint }}</div>
            </div>
          </section>

          <div class="card metrics">
            <div class="metric" v-for="m in metrics" :key="m.key">
              <span class="k">{{ m.label }}</span>
              <span class="v mono">{{ m.value }}</span>
            </div>
          </div>
        </div>

        <aside class="card ops">
          <header class="ops-head">
            <div class="ops-head-text">
              <h3>建图流程</h3>
              <p>按 ① → ④ 选择场景、启动仿真并完成 2D + 3D 建图</p>
            </div>
            <span class="chip" :class="mapping ? 'on' : (simRunning ? 'warn' : '')">
              {{ mapping ? '建图中' : (simRunning ? '仿真运行' : '待命') }}
            </span>
          </header>

          <section class="step" :class="{ current: currentStep === 1, done: currentStep > 1 }">
            <header class="step-head">
              <span class="no mono">1</span>
              <span class="title">选择场景并启动仿真</span>
              <span class="chip" :class="simRunning ? 'on' : ''">
                {{ simRunning ? '运行中' : '未运行' }}
              </span>
            </header>
            <div class="world-list" role="radiogroup" aria-label="选择仿真场景">
              <button v-for="item in worlds" :key="item.file" type="button"
                      class="world-card" :class="{ on: selectedWorld === item.file, locked: simRunning }"
                      :disabled="simRunning"
                      :aria-checked="selectedWorld === item.file"
                      role="radio"
                      @click="selectWorld(item.file)">
                <span class="world-radio"></span>
                <span class="world-body">
                  <span class="world-top">
                    <span class="world-name">{{ item.name }}</span>
                    <span class="world-size mono" v-if="item.size">{{ item.size }}</span>
                  </span>
                  <span class="world-file mono">{{ item.file }}</span>
                  <span class="world-desc" v-if="item.desc">{{ item.desc }}</span>
                  <span class="world-badges" v-if="item.badges && item.badges.length">
                    <span class="world-badge" v-for="b in item.badges" :key="b">{{ b }}</span>
                  </span>
                </span>
              </button>
              <div class="world-empty" v-if="!worlds.length">
                暂无可用场景：请检查 patrol_bringup/world 目录下是否有 .world 文件
              </div>
            </div>
            <button class="btn wide" :class="simRunning ? 'danger-ghost' : 'primary'"
                    :disabled="busy('sim') || (!simRunning && !selectedWorld)"
                    @click="startOrStop">
              <Icon :name="simRunning ? 'stop' : 'play'" :size="14" />
              {{ simRunning ? '停止仿真' : '启动仿真' }}
            </button>
            <p class="note" v-if="simRunning && sceneInfo">
              正在运行：{{ sceneInfo.name }}（{{ sceneInfo.file }}）；仿真运行中不能切换场景
            </p>
            <p class="note" v-else>
              控制台托管 Gazebo 进程，退出时自动回收；选择场景后再启动仿真
            </p>
          </section>

          <section class="step" :class="{ current: currentStep === 2, done: currentStep > 2 }">
            <header class="step-head">
              <span class="no mono">2</span>
              <span class="title">开始建图</span>
              <span class="chip" :class="mapping ? 'on' : ''">{{ modeText(mode) }}</span>
            </header>
            <button class="btn wide" :class="mapping ? '' : 'primary'"
                    :disabled="busy('mode') || !simRunning || mapping" @click="startMapping">
              {{ mapping ? '建图中…' : '开始建图' }}
            </button>
            <button class="btn wide ghost" :disabled="busy('mode') || mode === 'idle'"
                    @click="stopMode">停止模式</button>
            <div class="btn-row">
              <button class="btn ghost sm" :disabled="busy('home')" @click="goHome">回到原点</button>
              <button class="btn danger-ghost sm" :disabled="busy('home')" @click="remap">重开建图</button>
            </div>
            <p class="note">slam_toolbox 提供位姿，深度相机点云按位姿累积成 3D 地图；「重开建图」用于地图画花后从原点重来</p>
          </section>

          <section class="step" :class="{ current: currentStep === 3, done: currentStep > 3 }">
            <header class="step-head">
              <span class="no mono">3</span>
              <span class="title">遥控移动</span>
              <span class="chip" :class="mapping ? 'on' : ''">{{ mapping ? '可移动' : '待命' }}</span>
            </header>
            <TeleopPad bare />
            <button class="btn wide" :class="exploring ? 'danger-ghost' : 'primary'"
                    :disabled="!mapping || busy('explore')" @click="toggleExplore">
              {{ exploring ? '停止自动探索' : '自动探索建图（推荐）' }}
            </button>
            <p class="note" v-if="exploring || explore.phase === 'done'"
               :class="{ bad: explore.phase === 'error' }">
              {{ explore.message }}
              <template v-if="explore.known_ratio != null">
                · 已知 {{ (explore.known_ratio * 100).toFixed(1) }}%
                · 前沿 {{ explore.frontier_cells || 0 }} 格
                · 已到 {{ explore.targets_reached || 0 }} 处
              </template>
            </p>
            <p class="note" v-else>自动探索会按实时栅格前沿走遍所有可达房间；也可继续用遥控补扫。手动遥控建议速度 ≤0.1 m/s、单次转向 ≤45°、起步前先静止 3 秒；撞墙后倒车再走，出现黑线就点「重开建图」</p>
          </section>

          <section class="step" :class="{ current: currentStep === 4, done: !!lastSaved }">
            <header class="step-head">
              <span class="no mono">4</span>
              <span class="title">保存地图</span>
              <span class="chip warn" v-if="saving">保存中</span>
              <span class="chip on" v-else-if="lastSaved">已保存</span>
            </header>
            <div class="name-input">
              <span class="mono prefix">~/bot/maps/</span>
              <input v-model.trim="mapName" :placeholder="namePlaceholder"
                     :disabled="saving" maxlength="64" @keyup.enter="saveBoth" />
            </div>
            <p class="note" :class="{ bad: nameInvalid }">{{ canSaveHint }}</p>
            <button class="btn wide primary" :disabled="!canSave" @click="saveBoth">保存地图（2D + 3D）</button>
            <div class="saved" v-if="lastSaved">
              <img v-if="lastSaved.preview" :src="lastSaved.preview" alt="2D 地图预览" />
              <div class="saved-text">
                <b class="mono">{{ lastSaved.name }}</b>
                <span v-if="lastSaved.has2d">2D 栅格 {{ lastSaved.width }}×{{ lastSaved.height }} px · {{ fmt(lastSaved.res, 3) }} m/px</span>
                <span v-if="lastSaved.has3d">3D 点云 {{ lastSaved.points.toLocaleString() }} 点（PLY，已剔除 {{ lastSaved.removedOutliers.toLocaleString() }} 离群点）</span>
                <span v-if="lastSaved.meshTriangles">TSDF 网格 {{ lastSaved.meshTriangles.toLocaleString() }} 三角面（PLY/OBJ/TSDF）</span>
                <span class="bad" v-if="!lastSaved.has2d">2D 栅格未保存（/map 不可用）</span>
              </div>
            </div>
            <div class="fold-head">
              <span>3D 地图库</span>
              <span class="muted">{{ library.length }} 张</span>
              <button class="icon-btn" title="刷新" @click="loadLibrary">
                <Icon name="refresh" :size="14" />
              </button>
            </div>
            <div class="empty-inline" v-if="!library.length">还没有保存的 3D 地图</div>
            <div class="cloud-list" v-else>
              <div class="cloud-item" :class="{ active: viewing === item.name }"
                   v-for="item in library" :key="item.name">
                <div class="map-item-icon"><Icon name="box" :size="16" /></div>
                <div class="cloud-item-body">
                  <div class="cloud-item-title">{{ item.name }}</div>
                  <div class="cloud-item-meta">{{ item.points.toLocaleString() }} 点 · {{ item.time }}</div>
                </div>
                <div class="map-item-tools">
                  <button class="icon-btn" title="在 3D 视图中查看" @click="openMap(item.name)">
                    <Icon name="eye" :size="14" />
                  </button>
                  <button class="icon-btn" title="下载 PLY" @click="download(item.name)">
                    <Icon name="save" :size="14" />
                  </button>
                  <button class="icon-btn danger" title="删除" @click="removeMap(item.name)">
                    <Icon name="trash" :size="14" />
                  </button>
                </div>
              </div>
            </div>
          </section>

          <details class="fold camera-fold">
            <summary>摄像头</summary>
            <CameraView />
          </details>
        </aside>
      </div>
    </div>`,
};
