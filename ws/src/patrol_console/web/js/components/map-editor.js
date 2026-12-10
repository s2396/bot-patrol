/* 地图编辑器：擦掉建图产生的黑点、补画漏掉的墙，另存为一张新地图 */
const { ref, computed, onMounted, onBeforeUnmount } = Vue;

import { saveMapCopy } from '../store.js';

const TOOLS = [
  {
    id: 'free',
    name: '擦除',
    color: 254,
    tip: '把误画的黑色像素改成可通行区域（白色）',
  },
  {
    id: 'wall',
    name: '补画障碍',
    color: 0,
    tip: '用黑色补上漏掉的墙体',
  },
];

export default {
  name: 'MapEditor',
  props: {
    // 源地图名（不带 .yaml）
    name: { type: String, required: true },
    info: { type: Object, default: () => ({}) },
  },
  emits: ['close', 'saved'],
  setup(props, { emit }) {
    const stage = ref(null);
    const canvas = ref(null);
    const tool = ref('free');
    const brush = ref(4);
    const target = ref(suggestName(props.name));
    const loading = ref(true);
    const error = ref('');
    const dirty = ref(false);
    const saving = ref(false);
    const scaleText = ref('—');
    const dims = ref({ width: 0, height: 0 });

    // work：原尺寸的编辑画布；snapshot：打开时的原始像素，用于「还原」
    let work = null;
    let snapshot = null;
    let observer = null;
    let raf = 0;
    let painting = false;
    let panning = false;
    let userMoved = false;
    let last = null;
    let hover = null;
    let start = { x: 0, y: 0, ox: 0, oy: 0 };
    const view = { scale: 1, ox: 0, oy: 0 };

    const tip = computed(
      () => (TOOLS.find((item) => item.id === tool.value) || TOOLS[0]).tip);

    function suggestName(base) {
      return `${base || 'map'}_edit`;
    }

    // ---------- 画布尺寸与绘制 ----------
    function sizeCanvas() {
      const el = canvas.value;
      const box = stage.value;
      if (!el || !box) return;
      const dpr = window.devicePixelRatio || 1;
      const width = Math.max(1, box.clientWidth);
      const height = Math.max(1, box.clientHeight);
      el.width = Math.round(width * dpr);
      el.height = Math.round(height * dpr);
      el.style.width = `${width}px`;
      el.style.height = `${height}px`;
    }

    function paint() {
      const el = canvas.value;
      if (!el) return;
      const dpr = window.devicePixelRatio || 1;
      const ctx = el.getContext('2d');
      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.fillStyle = '#05070b';
      ctx.fillRect(0, 0, el.width, el.height);
      if (!work) return;

      const k = view.scale * dpr;
      ctx.setTransform(k, 0, 0, k, view.ox * dpr, view.oy * dpr);
      // 放大时保持像素颗粒感，方便对准单个黑点
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(work, 0, 0);

      if (hover) {
        const colors = { free: '#35d07f', wall: '#ff6b5e' };
        ctx.beginPath();
        ctx.arc(hover.x, hover.y, Math.max(1, brush.value), 0, Math.PI * 2);
        ctx.strokeStyle = colors[tool.value] || '#4f8cff';
        ctx.lineWidth = 1 / view.scale;
        ctx.stroke();
      }
      scaleText.value = `${Math.round(view.scale * 100)}%`;
    }

    function schedulePaint() {
      if (raf) return;
      raf = requestAnimationFrame(() => {
        raf = 0;
        paint();
      });
    }

    function fit() {
      const box = stage.value;
      if (!box || !work) return;
      const width = Math.max(1, box.clientWidth);
      const height = Math.max(1, box.clientHeight);
      const scale = Math.min(width / work.width, height / work.height) * 0.96;
      view.scale = Math.max(0.05, scale);
      view.ox = (width - work.width * view.scale) / 2;
      view.oy = (height - work.height * view.scale) / 2;
      userMoved = false;
      paint();
    }

    function toPixel(event) {
      if (!work) return null;
      const rect = canvas.value.getBoundingClientRect();
      const x = (event.clientX - rect.left - view.ox) / view.scale;
      const y = (event.clientY - rect.top - view.oy) / view.scale;
      return {
        x: Math.min(work.width, Math.max(0, x)),
        y: Math.min(work.height, Math.max(0, y)),
      };
    }

    // ---------- 笔刷 ----------
    function stamp(px, py) {
      if (!work) return;
      const color = (TOOLS.find((item) => item.id === tool.value) || TOOLS[0]).color;
      const ctx = work.getContext('2d');
      const radius = Math.max(1, brush.value);
      const x0 = Math.max(0, Math.floor(px - radius));
      const y0 = Math.max(0, Math.floor(py - radius));
      const x1 = Math.min(work.width, Math.ceil(px + radius) + 1);
      const y1 = Math.min(work.height, Math.ceil(py + radius) + 1);
      const width = x1 - x0;
      const height = y1 - y0;
      if (width <= 0 || height <= 0) return;
      // 直接改像素而不是画圆：canvas 画圆边缘会被抗锯齿出过渡灰，
      // 存成 pgm 后会在擦掉的黑点周围留一圈“未知”，导航仍然过不去。
      const image = ctx.getImageData(x0, y0, width, height);
      const data = image.data;
      for (let y = 0; y < height; y += 1) {
        for (let x = 0; x < width; x += 1) {
          const dx = x0 + x + 0.5 - px;
          const dy = y0 + y + 0.5 - py;
          if (dx * dx + dy * dy > radius * radius) continue;
          const index = (y * width + x) * 4;
          data[index] = color;
          data[index + 1] = color;
          data[index + 2] = color;
          data[index + 3] = 255;
        }
      }
      ctx.putImageData(image, x0, y0);
    }

    function strokeTo(px, py) {
      if (last === null) {
        stamp(px, py);
      } else {
        const dx = px - last.x;
        const dy = py - last.y;
        const step = Math.max(0.5, brush.value * 0.4);
        const steps = Math.max(1, Math.ceil(Math.hypot(dx, dy) / step));
        for (let i = 1; i <= steps; i += 1) {
          stamp(last.x + (dx * i) / steps, last.y + (dy * i) / steps);
        }
      }
      last = { x: px, y: py };
      dirty.value = true;
    }

    // ---------- 交互 ----------
    function onWheel(event) {
      if (!work) return;
      const rect = canvas.value.getBoundingClientRect();
      const mx = event.clientX - rect.left;
      const my = event.clientY - rect.top;
      const factor = Math.exp(-event.deltaY * 0.0015);
      const next = Math.min(40, Math.max(0.2, view.scale * factor));
      const ratio = next / view.scale;
      view.ox = mx - (mx - view.ox) * ratio;
      view.oy = my - (my - view.oy) * ratio;
      view.scale = next;
      userMoved = true;
      paint();
    }

    function onDown(event) {
      if (!work) return;
      if (event.button === 1 || event.button === 2 || event.shiftKey) {
        panning = true;
        start = { x: event.clientX, y: event.clientY, ox: view.ox, oy: view.oy };
        if (canvas.value.setPointerCapture) {
          try { canvas.value.setPointerCapture(event.pointerId); } catch (err) { /* 忽略 */ }
        }
        event.preventDefault();
        return;
      }
      if (event.button !== 0) return;
      painting = true;
      last = null;
      const point = toPixel(event);
      if (point) {
        strokeTo(point.x, point.y);
        paint();
      }
      event.preventDefault();
    }

    function onMove(event) {
      const point = toPixel(event);
      if (!point) return;
      hover = point;
      if (panning) {
        view.ox = start.ox + (event.clientX - start.x);
        view.oy = start.oy + (event.clientY - start.y);
        userMoved = true;
        paint();
        return;
      }
      if (painting) {
        strokeTo(point.x, point.y);
        paint();
        return;
      }
      schedulePaint();
    }

    function onUp() {
      panning = false;
      painting = false;
      last = null;
    }

    function onLeave() {
      onUp();
      hover = null;
      paint();
    }

    // ---------- 还原 / 保存 ----------
    function reset() {
      if (!work || !snapshot) return;
      const ctx = work.getContext('2d');
      ctx.clearRect(0, 0, work.width, work.height);
      ctx.drawImage(snapshot, 0, 0);
      dirty.value = false;
      paint();
    }

    async function save() {
      if (!work) return;
      if (!target.value.trim()) {
        error.value = '请填写新地图名';
        return;
      }
      saving.value = true;
      error.value = '';
      const result = await saveMapCopy(
        props.name, target.value.trim(), work.toDataURL('image/png'));
      saving.value = false;
      if (result) emit('saved', result.map || { name: target.value.trim() });
    }

    function close() {
      if (dirty.value && !window.confirm('放弃本次修改？')) return;
      emit('close');
    }

    // ---------- 生命周期 ----------
    onMounted(() => {
      sizeCanvas();
      observer = new ResizeObserver(() => {
        sizeCanvas();
        if (work && !userMoved) fit();
        else paint();
      });
      observer.observe(stage.value);

      const img = new Image();
      img.onload = () => {
        work = document.createElement('canvas');
        work.width = img.naturalWidth;
        work.height = img.naturalHeight;
        work.getContext('2d').drawImage(img, 0, 0);
        snapshot = document.createElement('canvas');
        snapshot.width = work.width;
        snapshot.height = work.height;
        snapshot.getContext('2d').drawImage(img, 0, 0);
        dims.value = { width: work.width, height: work.height };
        loading.value = false;
        sizeCanvas();
        fit();
      };
      img.onerror = () => {
        loading.value = false;
        error.value = '地图图片加载失败';
      };
      img.src = `/api/v1/maps/${encodeURIComponent(props.name)}/image?v=${Date.now()}`;
    });

    onBeforeUnmount(() => {
      if (observer) observer.disconnect();
      observer = null;
      if (raf) cancelAnimationFrame(raf);
      raf = 0;
    });

    return {
      stage, canvas, tool, brush, target, loading, error, dirty, saving,
      scaleText, dims, tip, tools: TOOLS, name: props.name,
      onWheel, onDown, onMove, onUp, onLeave, fit, reset, save, close,
    };
  },
  template: `
    <div class="modal-mask" @click.self="close">
      <div class="modal editor">
        <div class="card-head">
          <div class="head-text">
            <h3>编辑地图</h3>
            <p class="mono">
              {{ name }}<template v-if="dims.width"> · {{ dims.width }}×{{ dims.height }}</template>
            </p>
          </div>
          <button class="icon-btn" @click="close"><Icon name="x" :size="16" /></button>
        </div>

        <div class="editor-tools">
          <button v-for="item in tools" :key="item.id" class="btn sm"
                  :class="tool === item.id ? 'primary' : 'ghost'"
                  @click="tool = item.id">{{ item.name }}</button>
          <label class="inline-field editor-brush">笔刷
            <input class="range" type="range" min="1" max="30" step="1"
                   v-model.number="brush" />
            <span class="mono">{{ brush }}px</span>
          </label>
          <button class="btn ghost sm" @click="reset">还原</button>
          <button class="btn ghost sm" @click="fit">适应窗口</button>
          <span class="chip warn" v-if="dirty">已修改</span>
        </div>

        <div class="editor-stage" ref="stage">
          <canvas ref="canvas" class="editor-canvas"
                  @wheel.prevent="onWheel" @mousedown="onDown" @mousemove="onMove"
                  @mouseup="onUp" @mouseleave="onLeave" @contextmenu.prevent></canvas>
          <div class="map-empty" v-if="loading"><strong>正在载入地图…</strong></div>
          <div class="map-empty" v-else-if="error"><strong>{{ error }}</strong></div>
          <div class="map-readout"><span class="mono">{{ scaleText }}</span></div>
        </div>

        <p class="hint-line">
          {{ tip }}；按住右键、中键或 Shift 拖动平移，滚轮缩放。白色 = 可通行，黑色 = 障碍。
        </p>

        <div class="field-row">
          <input v-model="target" placeholder="新地图名（字母/数字/-/_）" />
          <button class="btn ghost sm" @click="target = name + '_edit'">默认名称</button>
        </div>
        <p class="hint-line">
          保存会生成新的 yaml + pgm，原地图不会被覆盖；分辨率与原点沿用源地图，导航坐标不变。
        </p>

        <div class="modal-actions">
          <button class="btn ghost" @click="close">取消</button>
          <button class="btn primary" :disabled="saving || loading" @click="save">
            {{ saving ? '保存中…' : '另存为新地图' }}
          </button>
        </div>
      </div>
    </div>`,
};
