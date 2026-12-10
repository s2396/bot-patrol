/* 导航页：初始位姿、单点导航与 Nav2 状态 */
const { ref, computed, watch, onMounted } = Vue;

import {
  state, robot, mapMeta, setMode, sendGoal, cancelGoal, setInitialPose,
  setPlanner, clearCostmaps, resetToHome, setLayer, PLANNER_FALLBACK,
} from '../store.js';
import { fmt, modeText } from '../format.js';

export default {
  name: 'NavigationPage',
  setup() {
    const tools = [
      { id: 'pan', name: '拖拽', icon: 'grid' },
      { id: 'goal', name: '导航目标', icon: 'navigation' },
      { id: 'pose', name: '初始位姿', icon: 'crosshair' },
    ];

    const nav = computed(() => robot.value.nav || {});
    const mode = computed(() => robot.value.mode || 'idle');
    const pose = computed(() => robot.value.pose);

    const poseDraft = ref(null);
    const poseYawDeg = ref(0);
    const posePreview = computed(() => (poseDraft.value
      ? {
        x: poseDraft.value.x,
        y: poseDraft.value.y,
        yaw: poseYawDeg.value * Math.PI / 180,
      }
      : null));

    const plannerOptions = computed(() => {
      const options = state.settings && state.settings.planner
        && state.settings.planner.options;
      return options && options.length ? options : PLANNER_FALLBACK;
    });

    const activePlanner = computed(() => (state.settings && state.settings.planner
      && state.settings.planner.active) || robot.value.planner || 'navfn');

    const selectedPlanner = ref(activePlanner.value);
    const plannerDirty = computed(() => selectedPlanner.value !== activePlanner.value);

    function applyPlanner() {
      setPlanner(selectedPlanner.value);
    }

    function refreshPlannerState() {
      selectedPlanner.value = activePlanner.value;
    }

    function pick(point) {
      // 落点来自画布拖拽：point.yaw 是拖动方向，point.moved 表示是否真的拖了
      const yaw = Number(point.yaw || 0);
      const moved = !!point.moved;
      const current = pose.value;
      if (state.tool === 'goal') {
        // 没拖方向时退回老行为：朝向自动指向目标
        const fallback = current
          ? Math.atan2(point.y - current[1], point.x - current[0])
          : 0;
        sendGoal(point.x, point.y, moved ? yaw : fallback);
      } else if (state.tool === 'pose') {
        poseYawDeg.value = moved
          ? Math.round((yaw * 180) / Math.PI)
          : (current ? Math.round(Number(current[2]) * 180 / Math.PI) : 0);
        poseDraft.value = {
          x: Number(point.x.toFixed(2)),
          y: Number(point.y.toFixed(2)),
        };
      }
    }

    function useRobotYaw() {
      if (pose.value) {
        poseYawDeg.value = Math.round(Number(pose.value[2]) * 180 / Math.PI);
      }
    }

    function flipYaw() {
      poseYawDeg.value = poseYawDeg.value > 0
        ? poseYawDeg.value - 180 : poseYawDeg.value + 180;
    }

    async function confirmPose() {
      if (!poseDraft.value) return;
      await setInitialPose(
        poseDraft.value.x,
        poseDraft.value.y,
        poseYawDeg.value * Math.PI / 180);
      poseDraft.value = null;
    }

    async function restartNav() {
      await setMode('stop');
      await setMode('navigation');
    }

    const navMapName = computed(() => {
      const path = (state.settings && state.settings.params
        && state.settings.params.nav_map) || mapMeta.value.yaml_path || '';
      return path ? path.split('/').pop() : '默认地图';
    });

    const hint = computed(() => ({
      pan: '拖拽平移，滚轮缩放',
      goal: '在地图上按住并拖出箭头方向，松开即发送导航目标',
      pose: '在地图上按住并拖出机器人朝向，松开后确认发布',
    }[state.tool] || ''));

    onMounted(() => {
      state.tool = 'goal';
    });

    watch(activePlanner, (value) => {
      if (!plannerDirty.value) selectedPlanner.value = value;
    });

    const notices = computed(() => {
      const items = [];
      if (!robot.value.pose) items.push('没有机器人数据：先在「建图」页启动仿真');
      if (robot.value.pose && !robot.value.localized) {
        items.push('未定位：用「初始位姿」在地图上标定机器人位置');
      }
      if (!robot.value.nav_ready) items.push('Nav2 未就绪：确认已启动导航模式');
      return items;
    });

    return {
      state, robot, mapMeta, tools, nav, mode, pose, hint, notices, setLayer,
      plannerOptions, activePlanner, selectedPlanner, plannerDirty,
      poseDraft, poseYawDeg, posePreview, navMapName,
      fmt, modeText, pick,
      applyPlanner, clearCostmaps, restartNav,
      useRobotYaw, flipYaw, confirmPose,
      startNav: () => setMode('navigation'),
      stopNav: () => setMode('stop'),
      cancel: cancelGoal,
      goHome: resetToHome,
    };
  },
  template: `
    <div class="page">
      <div class="page-grid map-first">
        <section class="card map-card">
          <div class="card-head">
            <div class="head-text"><h3>地图与目标</h3><p>{{ hint }}</p></div>
            <div class="segmented">
              <button v-for="tool in tools" :key="tool.id"
                      :class="{ active: state.tool === tool.id }"
                      @click="state.tool = tool.id">
                <Icon :name="tool.icon" :size="15" /> {{ tool.name }}
              </button>
            </div>
          </div>
          <div class="map-body">
            <MapCanvas :tool="state.tool" :draft="posePreview"
                       :show-cost="state.layers.cost" :show-plan="state.layers.plan"
                       @pick="pick" />
          </div>
          <div class="legend">
            <span><i class="swatch goal"></i>导航目标</span>
            <span><i class="swatch robot"></i>机器人</span>
            <button class="legend-toggle" :class="{ on: state.layers.plan }"
                    title="显示/隐藏 Nav2 的全局规划路线（导航中实时更新）"
                    @click="setLayer('plan', !state.layers.plan)">
              <i class="swatch plan"></i>全局路线
            </button>
            <button class="legend-toggle" :class="{ on: state.layers.cost }"
                    title="显示/隐藏全局代价地图（需启动导航后才有数据）"
                    @click="setLayer('cost', !state.layers.cost)">
              <i class="swatch cost"></i>代价地图
            </button>
            <span class="muted">按住拖动 = 选位置 + 方向 · Shift 拖动平移 · 滚轮缩放</span>
          </div>
          <p class="hint-line" v-if="state.layers.cost && !robot.costmap">
            还没有代价地图数据：启动导航（Nav2）后才有 /global_costmap/costmap。
          </p>
        </section>

        <div class="side-col">
          <div class="notice" v-if="notices.length">
            <div v-for="(item, i) in notices" :key="i">{{ item }}</div>
          </div>

          <section class="card">
            <div class="card-head">
              <div class="head-text"><h3>导航状态</h3></div>
              <span class="chip" :class="nav.active ? 'on' : ''">{{ nav.state || 'idle' }}</span>
            </div>
            <dl class="kv">
              <dt>Nav2</dt>
              <dd><span class="dot" :class="robot.nav_ready ? 'on' : 'off'"></span>
                  {{ robot.nav_ready ? '就绪' : '未就绪' }}</dd>
              <dt>模式</dt><dd>{{ modeText(mode) }}</dd>
              <dt>定位</dt><dd>{{ robot.localized ? '已定位' : '未定位' }}</dd>
              <dt>位姿</dt>
              <dd class="mono">
                {{ pose ? (fmt(pose[0]) + ', ' + fmt(pose[1]) + ', ' + fmt(pose[2])) : '—' }}
              </dd>
              <dt>剩余距离</dt><dd>{{ nav.distance == null ? '—' : fmt(nav.distance) + ' m' }}</dd>
              <dt>目标</dt>
              <dd class="mono">{{ nav.goal ? fmt(nav.goal[0]) + ', ' + fmt(nav.goal[1]) : '—' }}</dd>
              <dt>规划器</dt><dd class="mono">{{ activePlanner }}</dd>
            </dl>
            <div class="btn-row">
              <button class="btn danger-ghost" @click="cancel">取消导航目标</button>
              <button class="btn ghost" @click="clearCostmaps">清除代价地图</button>
              <button class="btn ghost" :disabled="state.busy.home"
                      @click="goHome">强制回原点</button>
            </div>
            <p class="hint-line">
              定位已经偏了（导航乱跑、位置对不上）时用「强制回原点」：把仿真里的机器人瞬移回原点并重置定位估计，比让机器人自己开回去更可靠。
            </p>
          </section>

          <section class="card">
            <div class="card-head"><div class="head-text"><h3>导航模式</h3><p>启动 Nav2 + AMCL</p></div></div>
            <div class="btn-row">
              <button class="btn primary"
                      :disabled="mode === 'navigation' || state.busy.mode"
                      @click="startNav">
                启动导航
              </button>
              <button class="btn ghost"
                      :disabled="mode !== 'navigation' || state.busy.mode"
                      @click="stopNav">
                停止导航
              </button>
            </div>
            <p class="hint-line" v-if="state.busy.mode">
              正在清理残留进程并启动，约需 10 秒，请勿重复点击…
            </p>
            <dl class="kv">
              <dt>导航地图</dt><dd class="mono">{{ navMapName }}</dd>
              <dt>地图尺寸</dt><dd>{{ mapMeta.width || '—' }} × {{ mapMeta.height || '—' }}</dd>
              <dt>分辨率</dt><dd>{{ fmt(mapMeta.resolution, 3) }} m/px</dd>
            </dl>
            <div class="btn-row">
              <button class="btn ghost sm" :disabled="state.busy.mode" @click="restartNav">
                重启导航（应用当前地图）
              </button>
            </div>
            <p class="hint-line">
              导航使用「地图库」里选中的地图；换图后必须重启导航模式；地图必须与仿真世界一致，否则定位会漂移。
            </p>
          </section>

          <section class="card">
            <div class="card-head">
              <div class="head-text">
                <h3>路径规划算法</h3>
                <p>切换后自动重启导航模式生效</p>
              </div>
              <span class="chip" :class="plannerDirty ? '' : 'on'">
                {{ plannerDirty ? '未应用' : '已生效' }}
              </span>
            </div>
            <div class="planner-list">
              <label v-for="item in plannerOptions" :key="item.id"
                     class="planner-item" :class="{ active: selectedPlanner === item.id }">
                <input type="radio" name="planner" :value="item.id"
                       v-model="selectedPlanner" />
                <span class="planner-body">
                  <span class="planner-name">{{ item.name }}</span>
                  <span class="planner-desc">{{ item.desc }}</span>
                </span>
              </label>
            </div>
            <div class="btn-row">
              <button class="btn primary"
                      :disabled="!plannerDirty || state.busy.planner"
                      @click="applyPlanner">
                应用规划器
              </button>
              <button class="btn ghost sm" :disabled="!plannerDirty"
                      @click="selectedPlanner = activePlanner">撤销</button>
            </div>
            <p class="hint-line">导航中切换会先停止 Nav2 再按新算法重新启动，约需 10 秒。</p>
          </section>
        </div>
      </div>

      <div class="modal-mask" v-if="poseDraft" @click.self="poseDraft = null">
        <div class="modal">
          <div class="card-head">
            <div class="head-text">
              <h3>设置初始位姿</h3>
              <p>位置与朝向已由鼠标拖拽确定，可直接发布或微调</p>
            </div>
            <button class="icon-btn" @click="poseDraft = null">
              <Icon name="x" :size="16" />
            </button>
          </div>

          <div class="field-row three">
            <label class="inline-field">x
              <input type="number" step="0.01" v-model.number="poseDraft.x" />
            </label>
            <label class="inline-field">y
              <input type="number" step="0.01" v-model.number="poseDraft.y" />
            </label>
            <label class="inline-field">朝向
              <input type="number" step="1" min="-180" max="180" v-model.number="poseYawDeg" />°
            </label>
          </div>

          <input class="range" type="range" min="-180" max="180" step="1"
                 v-model.number="poseYawDeg" />

          <div class="btn-row">
            <button class="btn ghost sm" @click="useRobotYaw">用当前机器人朝向</button>
            <button class="btn ghost sm" @click="flipYaw">掉头 180°</button>
          </div>
          <p class="hint-line">
            朝向错误会让 AMCL 收敛到错误假设，表现为导航乱跑。刚才在地图上的拖拽方向就是这里的朝向，数值仅用于微调。
          </p>

          <div class="modal-actions">
            <button class="btn ghost" @click="poseDraft = null">取消</button>
            <button class="btn primary" @click="confirmPose">发布初始位姿</button>
          </div>
        </div>
      </div>
    </div>`,
};
