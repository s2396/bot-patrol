/* 地图画布：渲染栅格地图 + 路线 + 机器人，支持缩放、拖拽与点击取点 */
const { ref, computed, watch, onMounted, onUnmounted } = Vue;

import { state, mapMeta, robot, patrol } from '../store.js';

// 画布调色板需与 style.css 的 CSS 变量保持一致
const DARK = {
  bg: '#0a0e14',
  tint: 'rgba(7, 9, 13, 0.30)',
  line: '#2ee6d6',
  point: '#3ddc97',
  pointActive: '#2ee6d6',
  text: '#e6edf3',
  stroke: '#07090d',
  goal: '#2ee6d6',
  plan: '#4c8dff',
  robot: '#ff5c5c',
  robotLost: '#f5b544',
  draft: '#3ddc97',
};

const LIGHT = {
  bg: '#eef2f6',
  tint: 'rgba(255, 255, 255, 0.18)',
  line: '#0d9488',
  point: '#059669',
  pointActive: '#0d9488',
  text: '#111827',
  stroke: '#ffffff',
  goal: '#0d9488',
  plan: '#2563eb',
  robot: '#dc2626',
  robotLost: '#b45309',
  draft: '#059669',
};

export default {
  name: 'MapCanvas',
  props: {
    tool: { type: String, default: 'pan' },
    interactive: { type: Boolean, default: true },
    showRoute: { type: Boolean, default: true },
    // 叠加全局代价地图（与静态地图同尺寸的透明 PNG）
    showCost: { type: Boolean, default: false },
    // 叠加 Nav2 发布的全局规划路线（导航中会随重规划实时更新）
    showPlan: { type: Boolean, default: true },
    // 正在编辑的临时位姿 {x, y, yaw}，用半透明箭头预览
    draft: { type: Object, default: null },
  },
  emits: ['pick'],
  setup(props, { emit }) {
    const stage = ref(null);
    const canvas = ref(null);
    const hover = ref(null);
    let image = null;
    let costImage = null;
    let costSeq = 0;
    let observer = null;
    let userMoved = false;
    let dragging = false;
    let moved = false;
    let suppressClick = false;
    let start = { x: 0, y: 0, ox: 0, oy: 0 };

    const view = { scale: 1, ox: 0, oy: 0 };

    // 按住拖拽定方向（RViz 的 2D Pose Estimate / 2D Nav Goal 那样）：
    // 按下点是位置，拖出去的方向就是朝向，松开即提交。
    const aiming = ref(null);
    let aimBound = false;
    const hasMap = computed(() => !!(mapMeta.value && mapMeta.value.loaded));
    const palette = computed(() => (state.theme === 'light' ? LIGHT : DARK));
    const scaleText = computed(() => (hasMap.value ? `${Math.round(view.scale * 100)}%` : '—'));
    const cursor = computed(() => {
      if (!hover.value) return '—';
      return `${hover.value.x.toFixed(2)}, ${hover.value.y.toFixed(2)}`;
    });

    function context() {
      const el = canvas.value;
      if (!el) return null;
      const ctx = el.getContext('2d');
      if (!ctx) return null;
      return { ctx, dpr: window.devicePixelRatio || 1, el };
    }

    function sizeCanvas() {
      const el = canvas.value;
      const box = stage.value;
      if (!el || !box || !box.clientWidth || !box.clientHeight) return;
      const dpr = window.devicePixelRatio || 1;
      const width = Math.max(1, box.clientWidth);
      const height = Math.max(1, box.clientHeight);
      el.width = Math.round(width * dpr);
      el.height = Math.round(height * dpr);
      el.style.width = `${width}px`;
      el.style.height = `${height}px`;
    }

    function fit() {
      const meta = mapMeta.value;
      const box = stage.value;
      if (!meta || !meta.loaded || !box || !box.clientWidth || !box.clientHeight) return;
      const width = Math.max(1, box.clientWidth);
      const height = Math.max(1, box.clientHeight);
      const scale = Math.min(width / meta.width, height / meta.height) * 0.96;
      view.scale = Math.max(0.02, scale);
      view.ox = (width - meta.width * view.scale) / 2;
      view.oy = (height - meta.height * view.scale) / 2;
      userMoved = false;
      paint();
    }

    function mapToPixel(x, y) {
      const meta = mapMeta.value;
      return [
        (x - meta.origin_x) / meta.resolution,
        meta.height - (y - meta.origin_y) / meta.resolution,
      ];
    }

    function paint() {
      const res = context();
      if (!res) return;
      const { ctx, dpr, el } = res;
      const colors = palette.value;
      const meta = mapMeta.value;

      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.clearRect(0, 0, el.width, el.height);
      ctx.fillStyle = colors.bg;
      ctx.fillRect(0, 0, el.width, el.height);

      if (!meta || !meta.loaded || !image) return;

      const scale = view.scale * dpr;
      ctx.setTransform(scale, 0, 0, scale, view.ox * dpr, view.oy * dpr);
      ctx.imageSmoothingEnabled = true;
      ctx.drawImage(image, 0, 0, meta.width, meta.height);

      ctx.fillStyle = colors.tint;
      ctx.fillRect(0, 0, meta.width, meta.height);

      // 全局代价地图叠加层（PNG 已按静态地图像素网格对齐）
      if (props.showCost && costImage) {
        ctx.save();
        ctx.globalAlpha = 0.92;
        ctx.drawImage(costImage, 0, 0, meta.width, meta.height);
        ctx.restore();
      }

      // 线宽按屏幕像素换算，避免缩放后变粗
      const k = 1 / view.scale;

      if (props.showRoute && state.route && Array.isArray(state.route.patrol_points)) {
        const points = state.route.patrol_points;
        const pixels = points.map((point) => mapToPixel(Number(point.x), Number(point.y)));
        if (pixels.length > 1) {
          ctx.save();
          ctx.beginPath();
          ctx.setLineDash([6 * k, 5 * k]);
          ctx.strokeStyle = colors.line;
          ctx.globalAlpha = 0.75;
          ctx.lineWidth = 1.6 * k;
          pixels.forEach(([px, py], index) => {
            if (index === 0) ctx.moveTo(px, py);
            else ctx.lineTo(px, py);
          });
          ctx.stroke();
          ctx.restore();
        }

        const running = !!(state.status && state.status.patrol && state.status.patrol.running);
        const activeIndex = running ? (patrol.value.index || 0) : -1;
        pixels.forEach(([px, py], index) => {
          const active = index + 1 === activeIndex;
          const radius = (active ? 8 : 6) * k;
          ctx.beginPath();
          ctx.arc(px, py, radius, 0, Math.PI * 2);
          ctx.fillStyle = active ? colors.pointActive : colors.point;
          ctx.fill();
          ctx.lineWidth = 1.6 * k;
          ctx.strokeStyle = colors.stroke;
          ctx.stroke();

          ctx.fillStyle = colors.stroke;
          ctx.font = `600 ${9 * k}px system-ui, sans-serif`;
          ctx.textAlign = 'center';
          ctx.textBaseline = 'middle';
          ctx.fillText(String(index + 1), px, py + 0.5 * k);

          if (active) {
            ctx.beginPath();
            ctx.arc(px, py, 14 * k, 0, Math.PI * 2);
            ctx.strokeStyle = colors.pointActive;
            ctx.globalAlpha = 0.6;
            ctx.lineWidth = 1.4 * k;
            ctx.stroke();
            ctx.globalAlpha = 1;
          }
        });
      }

      // Nav2 的全局规划路线：导航中随重规划不断更新
      if (props.showPlan) {
        const plan = robot.value && robot.value.plan;
        const points = plan && Array.isArray(plan.points) ? plan.points : null;
        if (points && points.length > 1) {
          ctx.save();
          ctx.beginPath();
          ctx.lineJoin = 'round';
          ctx.lineCap = 'round';
          ctx.strokeStyle = colors.plan;
          ctx.globalAlpha = 0.9;
          ctx.lineWidth = 2.2 * k;
          points.forEach((point, index) => {
            const [px, py] = mapToPixel(Number(point[0]), Number(point[1]));
            if (index === 0) ctx.moveTo(px, py);
            else ctx.lineTo(px, py);
          });
          ctx.stroke();
          ctx.restore();
        }
      }

      const nav = (robot.value && robot.value.nav) || {};
      if (nav.goal) {
        const [px, py] = mapToPixel(nav.goal[0], nav.goal[1]);
        const r = 10 * k;
        ctx.strokeStyle = colors.goal;
        ctx.lineWidth = 2 * k;
        ctx.beginPath();
        ctx.arc(px, py, r, 0, Math.PI * 2);
        ctx.moveTo(px - r * 1.7, py);
        ctx.lineTo(px + r * 1.7, py);
        ctx.moveTo(px, py - r * 1.7);
        ctx.lineTo(px, py + r * 1.7);
        ctx.stroke();
      }

      const aim = aiming.value;
      if (aim) {
        const [ax, ay] = mapToPixel(aim.x0, aim.y0);
        const [bx, by] = mapToPixel(aim.x1, aim.y1);
        const yaw = Math.atan2(aim.y1 - aim.y0, aim.x1 - aim.x0);
        // 从落点拖到光标处：虚线给方向提示
        ctx.save();
        ctx.beginPath();
        ctx.setLineDash([5 * k, 4 * k]);
        ctx.strokeStyle = colors.goal;
        ctx.globalAlpha = 0.7;
        ctx.lineWidth = 1.2 * k;
        ctx.moveTo(ax, ay);
        ctx.lineTo(bx, by);
        ctx.stroke();
        ctx.restore();
        // 落点画一枚指向拖拽方向的箭头，代表最终位姿
        ctx.save();
        ctx.translate(ax, ay);
        ctx.rotate(-yaw);
        ctx.globalAlpha = 0.92;
        ctx.beginPath();
        ctx.moveTo(18 * k, 0);
        ctx.lineTo(-11 * k, 10 * k);
        ctx.lineTo(-6 * k, 0);
        ctx.lineTo(-11 * k, -10 * k);
        ctx.closePath();
        ctx.fillStyle = colors.goal;
        ctx.fill();
        ctx.lineWidth = 1.6 * k;
        ctx.strokeStyle = colors.stroke;
        ctx.stroke();
        ctx.restore();
        // 光标位置的小圆点
        ctx.beginPath();
        ctx.arc(bx, by, 4 * k, 0, Math.PI * 2);
        ctx.fillStyle = colors.goal;
        ctx.fill();
      }

      const draft = props.draft;
      if (draft && draft.x != null && draft.y != null) {
        const [px, py] = mapToPixel(Number(draft.x), Number(draft.y));
        ctx.save();
        ctx.translate(px, py);
        ctx.rotate(-Number(draft.yaw || 0));
        ctx.globalAlpha = 0.9;
        ctx.beginPath();
        ctx.moveTo(16 * k, 0);
        ctx.lineTo(-10 * k, 9 * k);
        ctx.lineTo(-5 * k, 0);
        ctx.lineTo(-10 * k, -9 * k);
        ctx.closePath();
        ctx.fillStyle = colors.draft;
        ctx.fill();
        ctx.lineWidth = 1.6 * k;
        ctx.strokeStyle = colors.stroke;
        ctx.stroke();
        ctx.restore();
        ctx.beginPath();
        ctx.arc(px, py, 13 * k, 0, Math.PI * 2);
        ctx.setLineDash([4 * k, 4 * k]);
        ctx.strokeStyle = colors.draft;
        ctx.lineWidth = 1.2 * k;
        ctx.stroke();
        ctx.setLineDash([]);
      }

      const pose = robot.value && robot.value.pose;
      if (pose) {
        const [px, py] = mapToPixel(pose[0], pose[1]);
        ctx.save();
        ctx.translate(px, py);
        ctx.rotate(-pose[2]);
        ctx.beginPath();
        ctx.moveTo(13 * k, 0);
        ctx.lineTo(-9 * k, 8 * k);
        ctx.lineTo(-4 * k, 0);
        ctx.lineTo(-9 * k, -8 * k);
        ctx.closePath();
        ctx.fillStyle = robot.value.localized ? colors.robot : colors.robotLost;
        ctx.fill();
        ctx.lineWidth = 1.5 * k;
        ctx.strokeStyle = colors.stroke;
        ctx.stroke();
        ctx.restore();
      }
    }

    let lastSize = '';

    function applyImage(img) {
      const meta = mapMeta.value;
      const size = `${meta.width}x${meta.height}`;
      image = img;
      if (size !== lastSize) {
        lastSize = size;
        fit();
      } else {
        paint();
      }
    }

    function loadImage(meta) {
      if (!meta || !meta.loaded) return;
      const img = new Image();
      img.onload = () => applyImage(img);
      img.onerror = () => { image = null; paint(); };
      img.src = `/api/v1/map/image?v=${meta.version || Date.now()}`;
    }

    // ---------- 代价地图叠加层 ----------
    function currentCostSeq() {
      const info = robot.value && robot.value.costmap;
      return info && info.seq ? info.seq : 0;
    }

    function clearCost() {
      costImage = null;
      costSeq = 0;
    }

    function loadCostImage() {
      const meta = mapMeta.value;
      if (!props.showCost || !meta || !meta.loaded) {
        paint();
        return;
      }
      const seq = currentCostSeq();
      if (!seq) {
        clearCost();
        paint();
        return;
      }
      if (seq === costSeq && costImage) return;
      const img = new Image();
      img.onload = () => {
        // 加载期间代价地图又更新了，直接丢弃这张
        if (seq !== currentCostSeq()) return;
        costImage = img;
        costSeq = seq;
        paint();
      };
      img.onerror = () => {
        clearCost();
        paint();
      };
      img.src = `/api/v1/costmap/image?v=${seq}`;
    }

    function toMap(event) {
      const meta = mapMeta.value;
      if (!meta || !meta.loaded) return null;
      const rect = canvas.value.getBoundingClientRect();
      const cx = (event.clientX - rect.left - view.ox) / view.scale;
      const cy = (event.clientY - rect.top - view.oy) / view.scale;
      return {
        x: meta.origin_x + cx * meta.resolution,
        y: meta.origin_y + (meta.height - cy) * meta.resolution,
      };
    }

    function onWheel(event) {
      if (!hasMap.value) return;
      const rect = canvas.value.getBoundingClientRect();
      const mx = event.clientX - rect.left;
      const my = event.clientY - rect.top;
      const factor = Math.exp(-event.deltaY * 0.0015);
      const next = Math.min(24, Math.max(0.05, view.scale * factor));
      const ratio = next / view.scale;
      view.ox = mx - (mx - view.ox) * ratio;
      view.oy = my - (my - view.oy) * ratio;
      view.scale = next;
      userMoved = true;
      paint();
    }

    // ---------- 拖拽定位姿（按下定位置，拖动定朝向） ----------
    function bindAim(on) {
      if (on === aimBound) return;
      aimBound = on;
      if (on) {
        window.addEventListener('mousemove', onAimMove);
        window.addEventListener('mouseup', onAimUp);
      } else {
        window.removeEventListener('mousemove', onAimMove);
        window.removeEventListener('mouseup', onAimUp);
      }
    }

    function updateAim(event) {
      if (!aiming.value) return;
      const point = toMap(event);
      if (!point) return;
      aiming.value.x1 = point.x;
      aiming.value.y1 = point.y;
      // 只要拖出几个像素就算“有方向”，纯点击时由页面用默认朝向
      if (Math.hypot(event.clientX - aiming.value.sx,
        event.clientY - aiming.value.sy) > 3) {
        aiming.value.moved = true;
      }
      hover.value = point;
      paint();
    }

    function onAimMove(event) {
      updateAim(event);
    }

    function onAimUp(event) {
      endAim(event);
    }

    function endAim(event) {
      if (!aiming.value) return;
      const aim = aiming.value;
      aiming.value = null;
      bindAim(false);
      suppressClick = true;
      const yaw = Math.atan2(aim.y1 - aim.y0, aim.x1 - aim.x0);
      emit('pick', {
        x: aim.x0,
        y: aim.y0,
        yaw: aim.moved ? yaw : 0,
        moved: aim.moved,
      });
      paint();
      if (event) event.preventDefault();
    }

    function cancelAim() {
      if (!aiming.value) return;
      aiming.value = null;
      bindAim(false);
      paint();
    }

    function onDown(event) {
      if (!props.interactive || !hasMap.value) return;
      const pan = event.button === 1 || event.button === 2
        || props.tool === 'pan' || event.shiftKey;
      if (pan) {
        dragging = true;
        moved = false;
        start = { x: event.clientX, y: event.clientY, ox: view.ox, oy: view.oy };
        if (canvas.value.setPointerCapture) {
          try { canvas.value.setPointerCapture(event.pointerId); } catch (err) { /* 忽略 */ }
        }
        return;
      }
      if (event.button !== 0) return;
      const point = toMap(event);
      if (!point) return;
      aiming.value = {
        x0: point.x, y0: point.y, x1: point.x, y1: point.y,
        sx: event.clientX, sy: event.clientY, moved: false,
      };
      bindAim(true);
      event.preventDefault();
      paint();
    }

    function onMove(event) {
      if (aiming.value) {
        updateAim(event);
        return;
      }
      const point = toMap(event);
      hover.value = point;
      if (!dragging) return;
      const dx = event.clientX - start.x;
      const dy = event.clientY - start.y;
      if (Math.abs(dx) + Math.abs(dy) > 3) {
        moved = true;
        suppressClick = true;
      }
      view.ox = start.ox + dx;
      view.oy = start.oy + dy;
      userMoved = true;
      paint();
    }

    function onUp() {
      dragging = false;
      moved = false;
    }

    function onLeave() {
      // 拖拽定姿期间离开画布不能当提交，交给 window 上的 mouseup
      onUp();
      hover.value = null;
    }

    function onClick(event) {
      if (!props.interactive || !hasMap.value) return;
      if (suppressClick) {
        suppressClick = false;
        return;
      }
      if (props.tool === 'pan' || event.shiftKey) return;
      const point = toMap(event);
      if (point) emit('pick', { x: point.x, y: point.y, yaw: 0, moved: false });
    }

    function zoom(factor) {
      const box = stage.value;
      if (!box || !hasMap.value) return;
      const mx = box.clientWidth / 2;
      const my = box.clientHeight / 2;
      const next = Math.min(24, Math.max(0.05, view.scale * factor));
      const ratio = next / view.scale;
      view.ox = mx - (mx - view.ox) * ratio;
      view.oy = my - (my - view.oy) * ratio;
      view.scale = next;
      userMoved = true;
      paint();
    }

    function onKeydown(event) {
      if (event.key === 'Escape') cancelAim();
    }

    onMounted(() => {
      sizeCanvas();
      observer = new ResizeObserver(() => {
        const box = stage.value;
        if (!box || !box.clientWidth || !box.clientHeight) return;
        sizeCanvas();
        if (!userMoved) fit();
        else paint();
      });
      observer.observe(stage.value);
      window.addEventListener('keydown', onKeydown);
      if (hasMap.value) {
        loadImage(mapMeta.value);
      }
      if (props.showCost) loadCostImage();
    });

    onUnmounted(() => {
      if (observer) observer.disconnect();
      observer = null;
      window.removeEventListener('keydown', onKeydown);
      bindAim(false);
    });

    watch(() => props.tool, cancelAim);

    watch(() => (mapMeta.value && mapMeta.value.version), (version, old) => {
      if (!version || version === old) return;
      clearCost();
      if (!mapMeta.value.loaded) {
        image = null;
        paint();
        return;
      }
      if (!image) {
        loadImage(mapMeta.value);
      } else {
        const probe = new Image();
        probe.onload = () => applyImage(probe);
        probe.src = `/api/v1/map/image?v=${version}`;
      }
      if (props.showCost) loadCostImage();
    });

    watch(() => (robot.value.costmap && robot.value.costmap.seq) || 0, (seq, old) => {
      if (seq === old) return;
      if (!props.showCost) return;
      if (!seq) {
        clearCost();
        paint();
        return;
      }
      loadCostImage();
    });

    watch(() => props.showCost, (on) => {
      if (on) {
        loadCostImage();
      } else {
        clearCost();
        paint();
      }
    });

    watch(() => state.status, () => {
      // 页面切回来/首帧时状态里可能才刚有代价地图数据，缺图就补一次
      if (props.showCost && !costImage && currentCostSeq()) loadCostImage();
      paint();
    });
    watch(() => state.route, paint, { deep: true });
    watch(() => state.theme, paint);
    watch(() => props.draft, paint, { deep: true });

    return {
      stage, canvas, hasMap, cursor, scaleText, palette, mapMeta,
      onWheel, onDown, onMove, onUp, onLeave, onClick, zoom, fit,
    };
  },
  template: `
    <div class="map-stage" ref="stage">
      <canvas ref="canvas" class="map-canvas" :class="{ grab: tool === 'pan' }"
              @wheel.prevent="onWheel" @mousedown="onDown" @mousemove="onMove"
              @mouseup="onUp" @mouseleave="onLeave"
              @click="onClick" @contextmenu.prevent></canvas>

      <div class="map-empty" v-if="!hasMap">
        <strong>地图尚未加载</strong>
        <span v-if="mapMeta.error">{{ mapMeta.error }}</span>
        <span v-else>建图完成后保存，或在「地图库」里选择一张地图</span>
      </div>

      <div class="map-controls">
        <button class="icon-btn" title="放大" @click.stop="zoom(1.25)">+</button>
        <button class="icon-btn" title="缩小" @click.stop="zoom(0.8)">−</button>
        <button class="icon-btn" title="适应窗口" @click.stop="fit">⤢</button>
      </div>

      <div class="map-readout">
        <span class="mono">{{ cursor }}</span>
        <span class="sep"></span>
        <span class="mono">{{ scaleText }}</span>
      </div>
    </div>`,
};
