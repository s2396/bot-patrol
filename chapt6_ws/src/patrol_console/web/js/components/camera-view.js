/* 相机画面：MJPEG 流 + 断流自动重连 */
const { ref, computed, onMounted, onUnmounted } = Vue;

import { robot } from '../store.js';

export default {
  name: 'CameraView',
  props: {
    ratio: { type: String, default: '4 / 3' },
  },
  setup() {
    const src = ref('');
    const alive = computed(() => !!(robot.value && robot.value.camera));
    const topic = computed(() => (robot.value && robot.value.camera_topic)
      || '/camera_sensor/image_raw');
    let timer = null;

    function reload() {
      src.value = `/api/v1/camera/stream?t=${Date.now()}`;
    }

    onMounted(() => {
      timer = setInterval(() => {
        if (!alive.value) reload();
      }, 5000);
      setTimeout(reload, 150);
    });

    onUnmounted(() => {
      if (timer) clearInterval(timer);
    });

    return { src, alive, topic, reload };
  },
  template: `
    <div class="camera-view" :style="{ aspectRatio: ratio }">
      <img v-if="src" :src="src" alt="相机画面" />
      <div class="camera-hint" v-if="!alive">
        <strong>暂无图像</strong>
        <span>等待 {{ topic }}</span>
      </div>
      <div class="camera-badge" :class="{ on: alive }">
        <span class="dot" :class="alive ? 'on' : 'off'"></span>
        {{ alive ? '实时' : '无画面' }}
      </div>
      <button class="camera-reload" @click.stop="reload" title="重新连接">重连</button>
    </div>`,
};
