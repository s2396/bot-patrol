/* 巡检页：路线编辑 + 任务执行 + 现场图像 */
const { ref, computed, watch, onMounted } = Vue;

import {
  state, robot, patrol, mapMeta, setPage, setLayer,
  refreshRoutes, selectRoute, createRoute, patchRoute, deleteRoute,
  addPoint, deletePoint, updatePoint, startPatrol, stopPatrol, skipPatrol,
  cancelGoal, refreshImages, speak,
} from '../store.js';
import { fmt, clock, modeText } from '../format.js';

export default {
  name: 'PatrolPage',
  setup() {
    const loop = ref(false);
    const waitTime = ref(2.0);
    const onFailure = ref('stop');
    const newName = ref('');
    const showNew = ref(false);
    const speech = ref('');
    const editing = ref(null);
    const draft = ref(null);
    const draftYawDeg = ref(0);
    const tools = [
      { id: 'pan', name: '拖拽', icon: 'grid' },
      { id: 'point', name: '记录点位', icon: 'crosshair' },
    ];

    const route = computed(() => state.route);
    const running = computed(() => !!patrol.value.running);
    const total = computed(() => patrol.value.total || 0);
    const percent = computed(() => {
      if (!total.value) return 0;
      return Math.min(100, Math.round(((patrol.value.index || 0) / total.value) * 100));
    });
    const latestShots = computed(() => (state.images || []).slice(0, 6));
    const speechReady = computed(() => !!(robot.value.speech
      && robot.value.speech.ready));
    // 内置路线来自软件包目录，页面里只能改不能删
    const routeBuiltin = computed(() => {
      const name = route.value ? route.value.name : '';
      const item = (state.routes || []).find((entry) => entry.name === name);
      return !!(item && item.builtin);
    });

    function syncRoute() {
      const data = state.route;
      if (!data) return;
      loop.value = !!data.loop;
      waitTime.value = data.wait_time == null ? 2.0 : data.wait_time;
      onFailure.value = data.on_failure || 'stop';
    }

    watch(() => state.route, syncRoute);
    onMounted(async () => {
      state.tool = 'pan';
      await refreshRoutes();
      syncRoute();
      refreshImages(24);
    });

    function pick(point) {
      if (state.tool !== 'point') return;
      const pose = robot.value.pose;
      // 拖拽方向就是到达该点后的朝向；只点不拖则沿用机器人当前朝向
      draftYawDeg.value = point.moved
        ? Math.round((Number(point.yaw || 0) * 180) / Math.PI)
        : (pose ? Math.round(Number(pose[2]) * 180 / Math.PI) : 0);
      const index = (route.value ? route.value.patrol_points.length : 0) + 1;
      draft.value = {
        x: Number(point.x.toFixed(2)),
        y: Number(point.y.toFixed(2)),
        index,
        name: `P${index}`,
        speech: '',
      };
    }

    const draftPreview = computed(() => (draft.value
      ? {
        x: draft.value.x,
        y: draft.value.y,
        yaw: draftYawDeg.value * Math.PI / 180,
      }
      : null));

    function useRobotYaw() {
      const pose = robot.value.pose;
      if (pose) draftYawDeg.value = Math.round(Number(pose[2]) * 180 / Math.PI);
    }

    function flipYaw() {
      draftYawDeg.value = draftYawDeg.value > 0
        ? draftYawDeg.value - 180 : draftYawDeg.value + 180;
    }

    async function confirmDraft() {
      if (!draft.value) return;
      const name = draft.value.name.trim() || `P${draft.value.index}`;
      const text = draft.value.speech.trim() || `已到达${name}，巡检正常`;
      const result = await addPoint({
        x: draft.value.x,
        y: draft.value.y,
        yaw: draftYawDeg.value * Math.PI / 180,
        point_name: name,
        speech: text,
      });
      if (result !== null) draft.value = null;
    }

    function applySettings() {
      patchRoute({
        loop: loop.value,
        wait_time: Number(waitTime.value) || 0,
        on_failure: onFailure.value,
      });
    }

    async function submitNew() {
      const name = newName.value.trim();
      if (!name) return;
      await createRoute(name, loop.value, Number(waitTime.value) || 2.0,
        onFailure.value);
      showNew.value = false;
      newName.value = '';
    }

    async function removeRoute() {
      if (!route.value) return;
      const name = route.value.name;
      const count = route.value.total == null
        ? (route.value.patrol_points || []).length : route.value.total;
      if (!window.confirm(`删除路线「${name}」？\n${count} 个点位会一并删除，不可恢复。`)) {
        return;
      }
      await deleteRoute(name);
    }

    async function removePoint(index, name) {
      if (!window.confirm(`删除点位 ${name || index}？`)) return;
      await deletePoint(index);
    }

    function openEditor(point, index) {
      editing.value = {
        index,
        name: point.name || `P${index}`,
        x: Number(point.x),
        y: Number(point.y),
        yaw: Number(point.yaw || 0),
        speech: point.speech || '',
      };
    }

    function useCurrentPose() {
      const pose = robot.value.pose;
      if (!pose || !editing.value) return;
      editing.value.x = Number(pose[0]);
      editing.value.y = Number(pose[1]);
      editing.value.yaw = Number(pose[2]);
    }

    async function savePoint() {
      if (!editing.value) return;
      const payload = {
        name: editing.value.name,
        x: Number(editing.value.x),
        y: Number(editing.value.y),
        yaw: Number(editing.value.yaw),
        speech: editing.value.speech,
      };
      const point = await updatePoint(editing.value.index, payload);
      if (point) editing.value = null;
    }

    async function previewSpeech() {
      if (!editing.value) return;
      const text = (editing.value.speech || '').trim()
        || `已到达${editing.value.name}，巡检正常`;
      await speak(text);
    }

    async function doSpeak() {
      const text = speech.value.trim();
      if (!text) return;
      await speak(text);
      speech.value = '';
    }

    return {
      state, robot, patrol, mapMeta, route, running, total, percent, latestShots,
      loop, waitTime, onFailure, newName, showNew, speech, editing, tools,
      draft, draftYawDeg, draftPreview, speechReady, routeBuiltin, setLayer,
      fmt, clock, modeText,
      pick, applySettings, submitNew, removeRoute, removePoint, doSpeak,
      openEditor, useCurrentPose, savePoint, previewSpeech,
      useRobotYaw, flipYaw, confirmDraft,
      addCurrent: () => addPoint({ use_current: true }),
      start: startPatrol,
      stop: stopPatrol,
      skip: skipPatrol,
      cancel: cancelGoal,
      gotoImages: () => setPage('images'),
      selectRoute,
    };
  },
  template: `
    <div class="page">
      <div class="page-grid map-first">
        <section class="card map-card">
          <div class="card-head">
            <div class="head-text">
              <h3>路线地图</h3>
              <p>{{ state.tool === 'point' ? '在地图上按住拖出点位与朝向，松开后填写信息' : '滚轮缩放，拖拽平移' }}</p>
            </div>
            <div class="segmented">
              <button v-for="tool in tools" :key="tool.id"
                      :class="{ active: state.tool === tool.id }"
                      @click="state.tool = tool.id">
                <Icon :name="tool.icon" :size="15" /> {{ tool.name }}
              </button>
            </div>
          </div>
          <div class="map-body">
            <MapCanvas :tool="state.tool" :draft="draftPreview"
                       :show-cost="state.layers.cost" :show-plan="state.layers.plan"
                       @pick="pick" />
          </div>
          <div class="legend">
            <span><i class="swatch point"></i>巡检点</span>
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
            <span class="muted" v-if="route">{{ route.name }} · {{ route.total }} 个点位</span>
            <span class="muted" v-else>按住拖动 = 定点位 + 朝向</span>
          </div>
          <p class="hint-line" v-if="state.layers.cost && !robot.costmap">
            还没有代价地图数据：启动导航（Nav2）后才有 /global_costmap/costmap。
          </p>
        </section>

        <div class="side-col">
          <section class="card">
            <div class="card-head">
              <div class="head-text"><h3>任务状态</h3></div>
              <span class="chip" :class="running ? 'on' : ''">{{ running ? '运行中' : '空闲' }}</span>
            </div>
            <div class="progress"><div :style="{ width: percent + '%' }"></div></div>
            <dl class="kv">
              <dt>当前点</dt><dd>{{ patrol.current || '—' }}</dd>
              <dt>当前点耗时</dt><dd>{{ clock(patrol.point_elapsed) }}</dd>
              <dt>进度</dt><dd>{{ total ? ((patrol.index || 0) + '/' + total) : '—' }}</dd>
              <dt>轮次</dt><dd>{{ patrol.cycle ? ('第 ' + patrol.cycle + ' 轮') : '—' }}</dd>
              <dt>总耗时</dt><dd>{{ clock(patrol.elapsed) }}</dd>
              <dt>消息</dt><dd>{{ patrol.message || '—' }}</dd>
            </dl>
            <div class="btn-row">
              <button class="btn primary" :disabled="running || !route" @click="start">开始巡检</button>
              <button class="btn" :disabled="!running" @click="skip">跳过当前点</button>
              <button class="btn danger-ghost" :disabled="!running" @click="stop">停止任务</button>
            </div>
            <div class="btn-row">
              <button class="btn ghost sm" @click="cancel">取消导航目标</button>
              <button class="btn ghost sm" @click="gotoImages">查看全部图像</button>
            </div>
            <p class="hint-line">
              失败处理：{{ onFailure === 'skip' ? '跳过该点继续' : '停止整个任务' }}
              · 规划器可在「导航」页切换
            </p>
            <p class="hint-line" v-if="patrol.speech_error">
              语音播报失败：{{ patrol.speech_error }}（不影响巡检）
            </p>
          </section>

          <section class="card">
            <div class="card-head">
              <div class="head-text"><h3>路线</h3></div>
              <div class="head-tools">
                <button class="btn ghost sm" @click="showNew = true">新建</button>
                <button class="btn danger-ghost sm" :disabled="!route || routeBuiltin"
                        :title="routeBuiltin ? '内置路线不可删除' : '删除当前路线'"
                        @click="removeRoute">删除</button>
              </div>
            </div>
            <select :value="route ? route.name : ''"
                    @change="selectRoute($event.target.value)">
              <option v-for="item in state.routes" :key="item.name" :value="item.name">
                {{ item.name }}（{{ item.points }} 点{{ item.loop ? '，循环' : '' }}）
              </option>
              <option v-if="!state.routes.length" value="">暂无路线</option>
            </select>
            <div class="field-row">
              <label class="check">
                <input type="checkbox" v-model="loop" @change="applySettings" /> 循环巡检
              </label>
              <label class="inline-field">
                每点等待
                <input type="number" step="0.5" min="0" v-model.number="waitTime"
                       @change="applySettings" /> s
              </label>
            </div>
            <div class="field-row">
              <label class="inline-field grow">
                单点失败后
                <select v-model="onFailure" @change="applySettings">
                  <option value="stop">停止任务（推荐）</option>
                  <option value="skip">跳过该点</option>
                </select>
              </label>
              <button class="btn ghost sm" @click="addCurrent" :disabled="!route">
                记录当前位置
              </button>
            </div>

            <ol class="points" v-if="route && route.patrol_points.length">
              <li v-for="(point, index) in route.patrol_points" :key="index"
                  :class="{ active: running && patrol.index === index + 1 }">
                <span class="idx">{{ index + 1 }}</span>
                <span class="point-main">
                  <span class="point-name">{{ point.name }}</span>
                  <span class="point-speech" :class="{ muted: !point.speech }">
                    {{ point.speech || '未设置语音' }}
                  </span>
                </span>
                <span class="coords mono">{{ fmt(point.x) }}, {{ fmt(point.y) }}</span>
                <button class="icon-btn" title="编辑点位与语音"
                        @click="openEditor(point, index + 1)">
                  <Icon name="edit" :size="14" />
                </button>
                <button class="icon-btn danger" title="删除点位"
                        @click="removePoint(index + 1, point.name)">
                  <Icon name="x" :size="14" />
                </button>
              </li>
            </ol>
            <p class="empty-inline" v-else>暂无点位：选「记录点位」后在地图上按住拖出位置与朝向，或用「记录当前位置」</p>
          </section>

          <section class="card">
            <div class="card-head">
              <div class="head-text">
                <h3>语音播报</h3>
                <p>巡检到达点位时朗读该点的播报词，这里可手动试播</p>
              </div>
              <span class="chip" :class="speechReady ? 'on' : 'warn'">
                {{ speechReady ? '服务就绪' : '服务不可用' }}
              </span>
            </div>
            <div class="field-row">
              <input v-model="speech" placeholder="输入要播报的文字，回车或点播报"
                     @keyup.enter="doSpeak" />
              <button class="btn" :disabled="!speech.trim()" @click="doSpeak">
                <Icon name="zap" :size="14" /> 播报
              </button>
            </div>
            <p class="hint-line">
              「服务就绪」只说明 /speech_text 在线；没声音时先检查系统音量/静音，
              以及是否装了 espeak-ng（没有时会退回 spd-say）。
            </p>
          </section>

          <section class="card">
            <div class="card-head">
              <div class="head-text"><h3>现场图像</h3></div>
              <button class="btn ghost sm" @click="gotoImages">全部</button>
            </div>
            <div class="thumb-grid" v-if="latestShots.length">
              <a v-for="item in latestShots" :key="item.name" :href="item.url"
                 target="_blank" :title="item.name">
                <img :src="item.url" :alt="item.name" loading="lazy" />
              </a>
            </div>
            <p class="empty-inline" v-else>巡检到点位后会自动拍照</p>
          </section>
        </div>
      </div>

      <div class="modal-mask" v-if="showNew" @click.self="showNew = false">
        <div class="modal">
          <div class="card-head">
            <div class="head-text"><h3>新建路线</h3><p>路线名支持字母、数字、下划线与汉字</p></div>
            <button class="icon-btn" @click="showNew = false"><Icon name="x" :size="16" /></button>
          </div>
          <input v-model="newName" placeholder="例如 patrol_a" @keyup.enter="submitNew" />
          <div class="modal-actions">
            <button class="btn ghost" @click="showNew = false">取消</button>
            <button class="btn primary" @click="submitNew">创建</button>
          </div>
        </div>
      </div>

      <div class="modal-mask" v-if="draft" @click.self="draft = null">
        <div class="modal">
          <div class="card-head">
            <div class="head-text">
              <h3>记录巡检点</h3>
              <p>将作为第 {{ draft.index }} 个点位；位置与朝向来自刚才的拖拽，可微调</p>
            </div>
            <button class="icon-btn" @click="draft = null">
              <Icon name="x" :size="16" />
            </button>
          </div>

          <div class="field-row">
            <input v-model="draft.name" placeholder="点位名，如 3号货架" />
            <button class="btn ghost sm" @click="useRobotYaw">机器人朝向</button>
            <button class="btn ghost sm" @click="flipYaw">掉头</button>
          </div>

          <div class="field-row three">
            <label class="inline-field">x
              <input type="number" step="0.01" v-model.number="draft.x" />
            </label>
            <label class="inline-field">y
              <input type="number" step="0.01" v-model.number="draft.y" />
            </label>
            <label class="inline-field">朝向
              <input type="number" step="1" min="-180" max="180" v-model.number="draftYawDeg" />°
            </label>
          </div>

          <input class="range" type="range" min="-180" max="180" step="1"
                 v-model.number="draftYawDeg" />

          <label class="block-label">语音播报</label>
          <input v-model="draft.speech" placeholder="留空自动生成「已到达点位，巡检正常」" />

          <div class="modal-actions">
            <button class="btn ghost" @click="draft = null">取消</button>
            <button class="btn primary" @click="confirmDraft">记录点位</button>
          </div>
        </div>
      </div>

      <div class="modal-mask" v-if="editing" @click.self="editing = null">
        <div class="modal">
          <div class="card-head">
            <div class="head-text">
              <h3>编辑点位 {{ editing.index }}</h3>
              <p>语音会在到达该点后通过 /speech_text 播报</p>
            </div>
            <button class="icon-btn" @click="editing = null">
              <Icon name="x" :size="16" />
            </button>
          </div>

          <div class="field-row">
            <input v-model="editing.name" placeholder="点位名，如 3号货架" />
            <button class="btn ghost sm" @click="useCurrentPose">用当前位置</button>
          </div>

          <div class="field-row three">
            <label class="inline-field">x
              <input type="number" step="0.01" v-model.number="editing.x" />
            </label>
            <label class="inline-field">y
              <input type="number" step="0.01" v-model.number="editing.y" />
            </label>
            <label class="inline-field">yaw
              <input type="number" step="0.01" v-model.number="editing.yaw" />
            </label>
          </div>

          <label class="block-label">语音播报</label>
          <input v-model="editing.speech"
                 placeholder="例如：已到达 3 号货架，温度正常" />
          <p class="hint-line">留空则使用默认播报「已到达点位名，巡检正常」</p>

          <div class="modal-actions">
            <button class="btn ghost" @click="previewSpeech">
              <Icon name="mic" :size="14" /> 试听
            </button>
            <button class="btn ghost" @click="editing = null">取消</button>
            <button class="btn primary" @click="savePoint">保存点位</button>
          </div>
        </div>
      </div>
    </div>`,
};
