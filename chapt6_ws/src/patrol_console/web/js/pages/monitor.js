/* 监控页：进程、系统、话题、节点与日志 */
const { ref, computed, watch, nextTick, onMounted, onUnmounted } = Vue;

import { state, refreshMonitor } from '../store.js';
import { fmt, clock } from '../format.js';

export default {
  name: 'MonitorPage',
  setup() {
    const keyword = ref('');
    const logBox = ref(null);
    let timer = null;

    const monitor = computed(() => state.monitor || {});
    const processes = computed(() => monitor.value.processes || {});
    const system = computed(() => monitor.value.system || {});
    const topics = computed(() => {
      const word = keyword.value.trim().toLowerCase();
      const items = monitor.value.topics || [];
      if (!word) return items;
      return items.filter((item) => item.name.toLowerCase().includes(word)
        || item.types.join(' ').toLowerCase().includes(word));
    });
    const nodes = computed(() => monitor.value.nodes || []);
    const logs = computed(() => monitor.value.logs || { files: [], content: '' });

    const memPercent = computed(() => {
      const total = system.value.mem_total || 0;
      if (!total) return 0;
      return Math.min(100, Math.round((system.value.mem_used / total) * 100));
    });

    function selectLog(event) {
      state.logName = event.target.value;
      refreshMonitor();
    }

    function scrollLog() {
      nextTick(() => {
        if (logBox.value) logBox.value.scrollTop = logBox.value.scrollHeight;
      });
    }

    watch(() => logs.value.content, scrollLog);

    onMounted(async () => {
      await refreshMonitor();
      scrollLog();
      timer = setInterval(refreshMonitor, 2000);
    });
    onUnmounted(() => {
      if (timer) clearInterval(timer);
    });

    return {
      state, keyword, monitor, processes, system, topics, nodes, logs, logBox,
      memPercent, fmt, clock, selectLog, refreshMonitor,
    };
  },
  template: `
    <div class="page">
      <div class="stat-grid">
        <div class="card stat">
          <span class="stat-label">仿真进程</span>
          <span class="stat-value" :class="processes.simulation && processes.simulation.running ? 'ok' : ''">
            {{ processes.simulation && processes.simulation.running ? '运行中' : '未运行' }}
          </span>
          <span class="stat-sub" v-if="processes.simulation && processes.simulation.pid">
            PID {{ processes.simulation.pid }} · {{ clock(processes.simulation.uptime) }}
          </span>
        </div>
        <div class="card stat">
          <span class="stat-label">模式进程</span>
          <span class="stat-value" :class="processes.mode && processes.mode.running ? 'ok' : ''">
            {{ processes.mode && processes.mode.running ? processes.mode_name : '空闲' }}
          </span>
          <span class="stat-sub" v-if="processes.mode && processes.mode.pid">
            PID {{ processes.mode.pid }} · {{ clock(processes.mode.uptime) }}
          </span>
        </div>
        <div class="card stat">
          <span class="stat-label">ROS 话题</span>
          <span class="stat-value">{{ topics.length }}</span>
          <span class="stat-sub">节点 {{ nodes.length }} 个</span>
        </div>
        <div class="card stat">
          <span class="stat-label">系统负载</span>
          <span class="stat-value">{{ fmt((system.load || [0])[0], 2) }}</span>
          <span class="stat-sub">内存 {{ system.mem_used || 0 }} / {{ system.mem_total || 0 }} MB</span>
        </div>
      </div>

      <div class="page-grid two-col">
        <section class="card">
          <div class="card-head">
            <div class="head-text"><h3>话题</h3><p>控制台可见的 ROS 2 话题与类型</p></div>
            <input class="search" v-model="keyword" placeholder="过滤话题" />
          </div>
          <div class="table-wrap">
            <table class="table">
              <thead><tr><th>话题</th><th>类型</th></tr></thead>
              <tbody>
                <tr v-for="topic in topics" :key="topic.name">
                  <td class="mono">{{ topic.name }}</td>
                  <td class="mono muted">{{ topic.types.join(', ') }}</td>
                </tr>
                <tr v-if="!topics.length"><td colspan="2" class="muted">暂无数据</td></tr>
              </tbody>
            </table>
          </div>
          <div class="chip-list" v-if="nodes.length">
            <span class="chip" v-for="node in nodes" :key="node">{{ node }}</span>
          </div>
        </section>

        <section class="card">
          <div class="card-head">
            <div class="head-text"><h3>日志</h3><p>{{ state.logName || '未选择' }}</p></div>
            <div class="head-tools">
              <select :value="logs.name || ''" @change="selectLog">
                <option v-for="file in logs.files" :key="file" :value="file">{{ file }}</option>
              </select>
              <button class="btn ghost sm" @click="refreshMonitor">刷新</button>
            </div>
          </div>
          <pre class="log-box" ref="logBox">{{ logs.content || '暂无日志。启动仿真或建图后才有输出。' }}</pre>
          <div class="mem-row">
            <span class="muted">内存占用 {{ memPercent }}%</span>
            <div class="progress slim"><div :style="{ width: memPercent + '%' }"></div></div>
            <span class="muted">主机运行 {{ clock(system.uptime) }}</span>
          </div>
        </section>
      </div>
    </div>`,
};
