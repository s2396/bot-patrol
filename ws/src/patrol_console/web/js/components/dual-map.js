/* 2D + 3D 双地图：并排展示当前地图的 2D 栅格与同名 3D 点云，
   点击某个地图（标题或画布空白处）即放大展示该地图并隐藏另一张 */
const { ref, computed, watch, onMounted } = Vue;

import { state, mapMeta, robot, listMaps3d, fetchMap3dCloud } from '../store.js';
import { fmt } from '../format.js';

/** 已保存 3D 地图（P3DM）：16 字节头 + xyz(float32×3) + rgb(uint8×3) */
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

export default {
  name: 'DualMap',
  props: {
    tool: { type: String, default: 'pan' },
    draft: { type: Object, default: null },
    showCost: { type: Boolean, default: false },
    showPlan: { type: Boolean, default: true },
    showRoute: { type: Boolean, default: true },
    interactive: { type: Boolean, default: true },
  },
  emits: ['pick'],
  setup(props, { emit }) {
    const focus = ref('');          // '' 并排 | '2d' | '3d'
    const viewer = ref(null);
    const colorMode = ref('rgb');
    const loading3d = ref(false);
    const loadError = ref('');
    const viewerLayers = { cloud: true, scan: false, traj: false, grid: true };
    let loadSeq = 0;

    // 2D 与 3D 按文件名同名配对，与「地图库」规则一致
    const mapName = computed(() => {
      const path = (mapMeta.value && mapMeta.value.yaml_path) || '';
      if (!path || path.startsWith('<live:')) return '';
      return (path.split('/').pop() || '').replace(/\.ya?ml$/i, '');
    });
    const has2d = computed(() => !!(mapMeta.value && mapMeta.value.loaded));
    const map3dItem = computed(() => {
      const name = mapName.value;
      if (!name) return null;
      return (state.maps3d || []).find((item) => item.name === name) || null;
    });
    const has3d = computed(() => !!map3dItem.value);
    const points = computed(() => (map3dItem.value ? map3dItem.value.points || 0 : 0));

    const meta2d = computed(() => {
      if (!has2d.value) return '未加载地图';
      return `${mapMeta.value.width}×${mapMeta.value.height} px · ${fmt(mapMeta.value.resolution, 3)} m/px`;
    });
    const meta3d = computed(() => {
      if (has3d.value) return `${points.value.toLocaleString()} 点`;
      if (mapName.value) return `地图「${mapName.value}」无 3D 点云`;
      return '暂无 3D 点云';
    });

    function syncPose() {
      const pose = robot.value && robot.value.pose;
      const v = viewer.value;
      if (pose && v) v.setPose(Number(pose[0]), Number(pose[1]), Number(pose[2] || 0));
    }

    async function load3d() {
      const seq = ++loadSeq;
      loadError.value = '';
      const item = map3dItem.value;
      if (!item) {
        loading3d.value = false;
        if (viewer.value) viewer.value.clear();
        return;
      }
      loading3d.value = true;
      try {
        const buffer = await fetchMap3dCloud(
          `/api/v1/map3d/library/${encodeURIComponent(item.name)}/cloud`);
        const cloud = decodeCloud(buffer);
        if (seq !== loadSeq) return;
        await Vue.nextTick();
        const v = viewer.value;
        if (v) {
          v.setCloud(cloud.xyz, cloud.rgb);
          v.fit();
          syncPose();
        }
        loading3d.value = false;
      } catch (err) {
        if (seq !== loadSeq) return;
        loading3d.value = false;
        loadError.value = err.message || String(err);
      }
    }

    function resetView() {
      if (viewer.value) viewer.value.fit();
    }

    function toggle(which) {
      focus.value = focus.value === which ? '' : which;
    }

    // 点击画布放大：仅在无拖动时生效，不干扰平移/选点/旋转
    let down2 = null;
    let down3 = null;
    function onDown2(event) {
      if (event.button !== 0) { down2 = null; return; }
      down2 = { x: event.clientX, y: event.clientY, tool: props.tool };
    }
    function onUp2(event) {
      if (!down2) return;
      const moved = Math.hypot(event.clientX - down2.x, event.clientY - down2.y) > 5;
      const tool = down2.tool;
      down2 = null;
      if (moved || focus.value || tool !== 'pan') return;
      focus.value = '2d';
    }
    function onDown3(event) {
      if (event.button !== 0) { down3 = null; return; }
      down3 = { x: event.clientX, y: event.clientY };
    }
    function onUp3(event) {
      if (!down3) return;
      const moved = Math.hypot(event.clientX - down3.x, event.clientY - down3.y) > 5;
      down3 = null;
      if (moved || focus.value) return;
      focus.value = '3d';
    }

    watch(() => (map3dItem.value && map3dItem.value.name) || '', (name, old) => {
      if (name === old) return;
      load3d();
    });
    watch(() => robot.value.pose, syncPose, { deep: true });

    onMounted(async () => {
      syncPose();
      if (!state.maps3d.length) {
        // listMaps3d 更新 state.maps3d 后由 watch 触发 load3d
        await listMaps3d();
        return;
      }
      load3d();
    });

    return {
      state, focus, viewer, colorMode, loading3d, loadError, viewerLayers,
      mapName, has2d, has3d, points, meta2d, meta3d,
      toggle, resetView,
      onDown2, onUp2, onDown3, onUp3,
      pick: (point) => emit('pick', point),
    };
  },
  template: `
    <div class="dual-map" :class="{ focused: focus, 'has-focus': !!focus }">
      <div class="dual-panel" v-show="focus !== '3d'"
           :class="{ active: focus === '2d' }">
        <div class="dual-head" @click="toggle('2d')"
             :title="focus === '2d' ? '再次点击还原并排显示' : '点击放大 2D 地图'">
          <span class="dual-title">2D 地图</span>
          <span class="dual-meta muted mono">{{ meta2d }}</span>
          <div class="dual-tools" @click.stop>
            <button class="icon-btn" :title="focus === '2d' ? '还原并排' : '放大 2D 地图'"
                    @click="toggle('2d')">
              <Icon :name="focus === '2d' ? 'shrink' : 'expand'" :size="14" />
            </button>
          </div>
        </div>
        <div class="dual-body"
             @pointerdown="onDown2" @pointerup="onUp2">
          <MapCanvas :tool="tool" :interactive="interactive" :draft="draft"
                     :show-route="showRoute" :show-cost="showCost"
                     :show-plan="showPlan" @pick="pick" />
        </div>
      </div>

      <div class="dual-panel" v-show="focus !== '2d'"
           :class="{ active: focus === '3d' }">
        <div class="dual-head" @click="toggle('3d')"
             :title="focus === '3d' ? '再次点击还原并排显示' : '点击放大 3D 地图'">
          <span class="dual-title">3D 地图</span>
          <span class="dual-meta muted mono">{{ meta3d }}</span>
          <div class="dual-tools" @click.stop>
            <div class="seg" v-if="has3d">
              <button :class="{ on: colorMode === 'rgb' }" @click="colorMode = 'rgb'">真彩</button>
              <button :class="{ on: colorMode === 'height' }" @click="colorMode = 'height'">高程</button>
            </div>
            <button class="icon-btn" v-if="has3d" title="复位视角" @click="resetView">⤢</button>
            <button class="icon-btn" :title="focus === '3d' ? '还原并排' : '放大 3D 地图'"
                    @click="toggle('3d')">
              <Icon :name="focus === '3d' ? 'shrink' : 'expand'" :size="14" />
            </button>
          </div>
        </div>
        <div class="dual-body"
             @pointerdown="onDown3" @pointerup="onUp3">
          <Viewer3D v-show="has3d" ref="viewer" :layers="viewerLayers"
                    view-mode="free" :point-size="1" :color-mode="colorMode" />
          <div class="dual-empty" v-if="!has3d">
            <strong>暂无 3D 点云</strong>
            <span v-if="mapName">地图「{{ mapName }}」没有同名 3D 点云：保存地图时需同时保存 2D + 3D</span>
            <span v-else>在「地图库」加载一张带 3D 点云的地图后自动显示</span>
          </div>
          <div class="mk-view-hint" v-if="has3d && loading3d">正在加载 3D 点云…</div>
          <div class="mk-view-hint" v-if="has3d && loadError">{{ loadError }}</div>
        </div>
        <p class="dual-tip muted" v-if="has3d">
          左键旋转 · 右键平移 · 滚轮缩放 · 双击复位
        </p>
      </div>
    </div>`,
};
