/* 建图页：一键启动仿真/SLAM，实时预览地图并保存 */
const { ref, computed, onMounted, onUnmounted } = Vue;

import {
  state, mapMeta, robot, saveMap, setMode, toggleSimulation,
  refreshMap, refreshLiveMap, notify, resetToHome, restartMapping,
} from '../store.js';
import { fmt, modeText } from '../format.js';

export default {
  name: 'MappingPage',
  setup() {
    const mapName = ref('');
    let timer = null;

    const mode = computed(() => robot.value.mode || 'idle');
    const simRunning = computed(() => !!robot.value.sim_running);
    const mapping = computed(() => mode.value === 'mapping');
    const meta = computed(() => mapMeta.value);
    const busy = (key) => !!state.busy[key];

    async function autoRefresh() {
      if (!mapping.value) return;
      // 优先用 /map 实时栅格；话题还没发布时静默失败
      await refreshLiveMap();
    }

    function startMapping() {
      setMode('mapping');
    }

    function stopMode() {
      setMode('stop');
    }

    function goHome() {
      resetToHome();
    }

    async function remap() {
      // 地图会整个丢掉，建图中才需要确认
      if (mapping.value
        && !window.confirm('当前这张图会被丢弃并重新开始建图，确定吗？')) {
        return;
      }
      await restartMapping();
    }

    async function doSave() {
      const result = await saveMap(mapName.value.trim());
      if (result !== null) mapName.value = '';
    }

    async function refresh() {
      if (mapping.value) {
        const ok = await refreshLiveMap();
        // 建图中刷不到 /map 就不要再回退去读静态地图，
        // 否则会把上一张（可能有黑点的）地图重新画出来
        if (!ok) notify('还没收到 /map 数据，等 slam_toolbox 发布后再刷新', true);
        return;
      }
      await refreshMap();
    }

    const notices = computed(() => {
      const items = [];
      const info = robot.value;
      if (info.tilt && info.tilt.tilted) {
        items.push(`机器人已倾倒（横滚 ${info.tilt.roll}°、俯仰 ${info.tilt.pitch}°）：`
          + '2D 激光平面不再水平，建图必然漂移并在扫描到自身/地面时冒出黑点。'
          + '请「停止仿真」后重新启动，再重建地图');
      }
      if (!info.pose && !info.sim_running) {
        items.push('没有机器人数据：先点「启动仿真」，或另开终端运行 gazebo.launch.py');
      }
      if (info.sim_running && !info.nav_ready && mode.value === 'navigation') {
        items.push('Nav2 尚未就绪，导航相关按钮暂不可用');
      }
      if (mode.value === 'idle' && info.pose) {
        items.push('机器人已在线但未开启建图，点击「开始建图」启动 slam_toolbox');
      }
      if (mode.value === 'mapping' && !meta.value.loaded) {
        items.push('正在等待 /map 栅格数据，slam_toolbox 启动后会自动出现');
      }
      if (mode.value === 'mapping') {
        items.push('建图要点：速度 ≤0.1 m/s、单次转向 ≤45°、起步前先静止 3 秒；撞墙后倒车再走，已经出现黑线就点「重开建图」从原点重来');
      }
      return items;
    });

    onMounted(() => {
      timer = setInterval(autoRefresh, 2500);
    });
    onUnmounted(() => {
      if (timer) clearInterval(timer);
    });

    return {
      state, robot, mapName, mode, simRunning, mapping, meta, notices, busy,
      fmt, modeText,
      startMapping, stopMode, doSave, refresh, toggleSimulation,
      goHome, remap,
    };
  },
  template: `
    <div class="page">
      <div class="page-grid map-first">
        <section class="card map-card">
          <div class="card-head">
            <div class="head-text">
              <h3>实时地图</h3>
              <p>建图过程中每 2.5 秒自动刷新，滚轮缩放、拖拽平移</p>
            </div>
            <div class="head-tools">
              <span class="chip" :class="mapping ? 'on' : ''">{{ modeText(mode) }}</span>
              <button class="btn ghost sm" @click="refresh">刷新</button>
            </div>
          </div>
          <div class="map-body">
            <MapCanvas tool="pan" :show-route="false" />
          </div>
          <div class="legend">
            <span><i class="swatch robot"></i>机器人</span>
            <span class="muted" v-if="meta.loaded">
              {{ meta.width }}×{{ meta.height }} · {{ fmt(meta.resolution, 3) }} m/px
            </span>
            <span class="muted" v-else>地图未加载</span>
          </div>
        </section>

        <div class="side-col">
          <div class="notice" v-if="notices.length">
            <div v-for="(item, i) in notices" :key="i">{{ item }}</div>
          </div>

          <section class="card">
            <div class="card-head">
              <div class="head-text"><h3>仿真与建图</h3><p>控制台会托管这些进程，退出时自动回收</p></div>
            </div>
            <div class="btn-row">
              <button class="btn" :class="simRunning ? 'danger-ghost' : 'primary'"
                      :disabled="busy('sim')" @click="toggleSimulation">
                {{ simRunning ? '停止仿真' : '启动仿真' }}
              </button>
              <button class="btn" :disabled="busy('mode') || mapping" @click="startMapping">
                开始建图
              </button>
              <button class="btn ghost" :disabled="busy('mode') || mode === 'idle'"
                      @click="stopMode">停止模式</button>
            </div>
            <div class="btn-row">
              <button class="btn ghost" :disabled="busy('home')" @click="goHome">
                回到原点
              </button>
              <button class="btn danger-ghost" :disabled="busy('home')" @click="remap">
                重开建图
              </button>
            </div>
            <p class="hint-line">
              「回到原点」把机器人瞬移回原点并重置定位估计；「重开建图」在此基础上重启 slam_toolbox，用于地图已经画花、出现黑线的情况。
            </p>
            <dl class="kv">
              <dt>仿真</dt><dd>{{ simRunning ? '运行中' : '未运行' }}</dd>
              <dt>建图进程</dt><dd>{{ modeText(mode) }}</dd>
              <dt>相机</dt><dd>{{ robot.camera ? '有画面' : '无画面' }}</dd>
              <dt>定位</dt><dd>{{ robot.localized ? '已定位' : '未定位' }}</dd>
            </dl>
          </section>

          <section class="card">
            <div class="card-head"><div class="head-text"><h3>相机</h3></div></div>
            <CameraView />
          </section>

          <TeleopPad />

          <section class="card">
            <div class="card-head"><div class="head-text"><h3>保存地图</h3></div></div>
            <div class="field-row">
              <input v-model="mapName" placeholder="地图名称（留空自动生成）" @keyup.enter="doSave" />
              <button class="btn primary" :disabled="busy('map-save')" @click="doSave">保存</button>
            </div>
            <dl class="kv">
              <dt>文件</dt><dd class="mono">{{ meta.yaml_path || '—' }}</dd>
              <dt>分辨率</dt><dd>{{ fmt(meta.resolution, 3) }} m/px</dd>
              <dt>原点</dt><dd class="mono">{{ fmt(meta.origin_x) }}, {{ fmt(meta.origin_y) }}</dd>
              <dt>更新时间</dt><dd>{{ meta.version ? '已同步' : '—' }}</dd>
            </dl>
          </section>
        </div>
      </div>
    </div>`,
};
