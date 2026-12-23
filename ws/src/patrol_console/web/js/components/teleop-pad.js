/* 遥控面板：按住方向键持续发布 /cmd_vel，松手或失焦立即归零 */
const { ref, computed, onMounted, onUnmounted } = Vue;

import { teleop, robot } from '../store.js';

const REPEAT_MS = 150;

const KEYMAP = {
  w: 'forward', arrowup: 'forward',
  s: 'back', arrowdown: 'back',
  a: 'left', arrowleft: 'left',
  d: 'right', arrowright: 'right',
  ' ': 'stop', escape: 'stop',
};

export default {
  name: 'TeleopPad',
  // bare：嵌入「建图步骤」时去掉外层卡片边框与标题
  props: { bare: { type: Boolean, default: false } },
  setup() {
    const linearSpeed = ref(0.15);
    const angularSpeed = ref(0.6);
    const held = ref('');
    const lastLinear = ref(0);
    const lastAngular = ref(0);
    let timer = null;

    const moving = computed(() => lastLinear.value !== 0 || lastAngular.value !== 0);
    const online = computed(() => !!robot.value.pose);

    function vector(id) {
      const linear = Number(linearSpeed.value) || 0;
      const angular = Number(angularSpeed.value) || 0;
      if (id === 'forward') return { linear, angular: 0 };
      if (id === 'back') return { linear: -linear, angular: 0 };
      if (id === 'left') return { linear: 0, angular };
      if (id === 'right') return { linear: 0, angular: -angular };
      return { linear: 0, angular: 0 };
    }

    function publish() {
      const cmd = vector(held.value);
      lastLinear.value = cmd.linear;
      lastAngular.value = cmd.angular;
      teleop(cmd.linear, cmd.angular);
    }

    function stop() {
      held.value = '';
      if (timer) clearInterval(timer);
      timer = null;
      lastLinear.value = 0;
      lastAngular.value = 0;
      teleop(0, 0);
    }

    function press(id) {
      if (id === 'stop') {
        stop();
        return;
      }
      held.value = id;
      publish();
      if (timer) clearInterval(timer);
      timer = setInterval(publish, REPEAT_MS);
    }

    function release() {
      if (!held.value) return;
      stop();
    }

    function onKeyDown(event) {
      const tag = (event.target && event.target.tagName) || '';
      if (['INPUT', 'TEXTAREA', 'SELECT'].includes(tag)) return;
      const id = KEYMAP[String(event.key || '').toLowerCase()];
      if (!id) return;
      event.preventDefault();
      if (event.repeat) return;
      if (id === 'stop') {
        stop();
      } else if (held.value !== id) {
        press(id);
      }
    }

    function onKeyUp(event) {
      const id = KEYMAP[String(event.key || '').toLowerCase()];
      if (id && id === held.value) stop();
    }

    onMounted(() => {
      window.addEventListener('keydown', onKeyDown);
      window.addEventListener('keyup', onKeyUp);
      window.addEventListener('blur', stop);
    });

    onUnmounted(() => {
      stop();
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
      window.removeEventListener('blur', stop);
    });

    const dirs = [
      { id: 'forward', icon: 'arrow-up', label: '前进' },
      { id: 'left', icon: 'arrow-left', label: '左转' },
      { id: 'stop', icon: 'stop', label: '停止' },
      { id: 'right', icon: 'arrow-right', label: '右转' },
      { id: 'back', icon: 'arrow-down', label: '后退' },
    ];

    return {
      robot, dirs, linearSpeed, angularSpeed, held, moving, online,
      lastLinear, lastAngular,
      press, release, stop,
    };
  },
  template: `
    <section class="card" :class="{ bare }">
      <div class="card-head" v-if="!bare">
        <div class="head-text">
          <h3>遥控</h3>
          <p>按住方向键驱动，松手自动停车（也可用 W/A/S/D 或方向键）</p>
        </div>
        <span class="chip" :class="moving ? 'on' : ''">{{ moving ? '运动中' : '待命' }}</span>
      </div>

      <div class="teleop">
        <div class="teleop-pad">
          <button v-for="dir in dirs" :key="dir.id"
                  class="pad-btn" :class="[dir.id, { active: held === dir.id }]"
                  :title="dir.label"
                  @pointerdown.prevent="press(dir.id)"
                  @pointerup="release"
                  @pointerleave="release"
                  @pointercancel="release"
                  @contextmenu.prevent>
            <Icon :name="dir.icon" :size="18" />
          </button>
        </div>

        <div class="teleop-speed">
          <label class="speed-row">
            <span>线速度</span>
            <input class="range" type="range" min="0.05" max="0.25" step="0.01"
                   v-model.number="linearSpeed" />
            <span class="mono">{{ Number(linearSpeed).toFixed(2) }} m/s</span>
          </label>
          <label class="speed-row">
            <span>角速度</span>
            <input class="range" type="range" min="0.2" max="1" step="0.05"
                   v-model.number="angularSpeed" />
            <span class="mono">{{ Number(angularSpeed).toFixed(2) }} rad/s</span>
          </label>
          <dl class="kv">
            <dt>当前指令</dt>
            <dd class="mono">{{ lastLinear.toFixed(2) }}, {{ lastAngular.toFixed(2) }}</dd>
          </dl>
          <button class="btn danger-ghost sm" @click="stop">立即停车</button>
        </div>
      </div>

      <p class="hint-line" v-if="!online">
        未收到机器人状态：先启动仿真或实车驱动，遥控才会让机器人动起来。
      </p>
      <p class="hint-line" v-else>
        速度命令在后端限幅（±0.25 m/s、±1.0 rad/s）；建图时慢慢走，转弯停下再转，地图更干净。
      </p>
    </section>`,
};
