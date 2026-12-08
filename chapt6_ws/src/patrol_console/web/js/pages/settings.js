/* 设置页：外观、连接信息、运行参数与数据目录 */
const { computed, onMounted } = Vue;

import { state, setTheme, refreshSettings } from '../store.js';
import { fmt } from '../format.js';

export default {
  name: 'SettingsPage',
  setup() {
    const settings = computed(() => state.settings || {});
    const params = computed(() => settings.value.params || {});
    const dirs = computed(() => settings.value.dirs || {});
    const counts = computed(() => settings.value.counts || {});
    const uptime = computed(() => {
      const seconds = (state.status && state.status.uptime) || 0;
      return `${Math.floor(seconds / 3600)} 小时 ${Math.floor((seconds % 3600) / 60)} 分`;
    });

    const speech = computed(() => (state.status && state.status.robot
      && state.status.robot.speech) || {});
    const speechText = computed(() => {
      if (!speech.value.enabled) return '已关闭';
      return speech.value.ready ? '服务就绪' : `不可用（${speech.value.error || '未启动'}）`;
    });

    const themes = [
      { id: 'dark', name: '深色', icon: 'moon', desc: '默认，接近 SLAM 控制台的暗色玻璃风格' },
      { id: 'light', name: '浅色', icon: 'sun', desc: '明亮环境下更清晰' },
    ];

    const plannerName = computed(() => {
      const info = settings.value.planner || {};
      const option = (info.options || []).find(
        (item) => item.id === (info.active || params.value.planner));
      return option ? `${option.name}（${option.id}）` : (info.active || '—');
    });

    const rows = computed(() => ([
      ['base_frame', '机器人基坐标系'],
      ['image_topic', '相机话题'],
      ['speech_service', '语音服务'],
      ['nav_timeout', '单点导航时限（秒）'],
      ['stall_timeout', '卡住判定（秒）'],
      ['max_retries', '单点重试次数'],
      ['slam_launch', '建图 launch'],
      ['nav2_launch', '导航 launch'],
      ['gazebo_launch', '仿真 launch'],
    ].map(([key, label]) => ({ key, label, value: params.value[key] }))));

    onMounted(refreshSettings);

    return {
      state, settings, params, dirs, counts, uptime, themes, rows,
      plannerName, speech, speechText, fmt, setTheme, refreshSettings,
    };
  },
  template: `
    <div class="page-grid two-col">
      <section class="card">
        <div class="card-head"><div class="head-text"><h3>外观</h3><p>主题会保存在浏览器本地</p></div></div>
        <div class="theme-grid">
          <button v-for="theme in themes" :key="theme.id"
                  class="theme-card" :class="{ active: state.theme === theme.id }"
                  @click="setTheme(theme.id)">
            <span class="theme-preview" :class="theme.id"></span>
            <span class="theme-name"><Icon :name="theme.icon" :size="16" /> {{ theme.name }}</span>
            <span class="theme-desc">{{ theme.desc }}</span>
          </button>
        </div>

        <div class="card-head mt"><div class="head-text"><h3>运行参数</h3><p>来自 console_params.yaml，修改后重启节点生效</p></div></div>
        <dl class="kv wide">
          <dt>全局规划器</dt>
          <dd>{{ plannerName }}</dd>
          <dt>语音服务</dt>
          <dd>{{ params.speech_service }} · {{ speechText }}</dd>
          <dt>导航地图</dt>
          <dd class="mono">{{ params.nav_map || '默认地图' }}</dd>
          <template v-for="row in rows" :key="row.key">
            <dt>{{ row.label }}</dt>
            <dd class="mono">{{ row.value === '' || row.value == null ? '—' : row.value }}</dd>
          </template>
        </dl>
      </section>

      <div class="side-col">
        <section class="card">
          <div class="card-head">
            <div class="head-text"><h3>连接</h3><p>控制台运行在 ROS 2 节点 console_gateway</p></div>
            <span class="chip" :class="state.connected ? 'on' : ''">{{ state.connected ? '已连接' : '断开' }}</span>
          </div>
          <dl class="kv">
            <dt>地址</dt><dd class="mono">{{ params.host }}:{{ params.port }}</dd>
            <dt>已运行</dt><dd>{{ uptime }}</dd>
            <dt>版本</dt><dd>v{{ settings.version || '—' }}</dd>
            <dt>地图</dt><dd class="mono">{{ params.map_yaml || '—' }}</dd>
          </dl>
        </section>

        <section class="card">
          <div class="card-head">
            <div class="head-text"><h3>数据</h3></div>
            <button class="btn ghost sm" @click="refreshSettings">刷新</button>
          </div>
          <dl class="kv">
            <dt>地图</dt><dd class="mono">{{ dirs.maps || '—' }}</dd>
            <dt>路线</dt><dd class="mono">{{ dirs.routes || '—' }}</dd>
            <dt>图像</dt><dd class="mono">{{ dirs.images || '—' }}</dd>
            <dt>静态资源</dt><dd class="mono">{{ dirs.web || '—' }}</dd>
          </dl>
          <div class="stat-strip">
            <div><strong>{{ counts.maps ?? 0 }}</strong><span>张地图</span></div>
            <div><strong>{{ counts.routes ?? 0 }}</strong><span>条路线</span></div>
            <div><strong>{{ counts.images ?? 0 }}</strong><span>张图像</span></div>
          </div>
        </section>

        <section class="card">
          <div class="card-head"><div class="head-text"><h3>关于</h3></div></div>
          <p class="para">
            FishBot 巡检控制台：分层后端（ROS 网关 / 应用层 / HTTP 层）+ Vue 3 单页界面，
            交互与视觉参考开源项目 <span class="mono">slam-autonav-console</span>，
            保留 fishbot 的 slam_toolbox、Nav2、相机与语音能力。
          </p>
          <p class="para muted">
            数据目录默认位于 ~/chapt6，可在 console_params.yaml 中修改。
          </p>
        </section>
      </div>
    </div>`,
};
