/* 3D 点云视图：原生 WebGL2 渲染，鼠标轨道控制，零三方依赖。
   图层：点云（真彩/高程）、当前帧扫描、轨迹、地面网格、机器人标记；
   视角：follow（跟随机器人）/ free（自由）/ top（俯视）。 */
const { ref, watch, onMounted, onUnmounted } = Vue;

const VERT = `#version 300 es
precision highp float;
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aCol;
uniform mat4 uView;
uniform mat4 uProj;
uniform float uPointSize;
uniform float uDpr;
uniform float uUseHeight;
uniform vec2 uZRange;
out vec3 vCol;
vec3 ramp(float t) {
  vec3 low = vec3(0.25, 0.62, 1.0);
  vec3 mid = vec3(0.12, 0.95, 0.80);
  vec3 high = vec3(1.0, 0.78, 0.30);
  return t < 0.5 ? mix(low, mid, t * 2.0) : mix(mid, high, (t - 0.5) * 2.0);
}
void main() {
  vec4 eye = uView * vec4(aPos, 1.0);
  gl_Position = uProj * eye;
  gl_PointSize = clamp(uPointSize / max(-eye.z, 0.05), 1.0, 12.0 * uDpr);
  float t = clamp((aPos.z - uZRange.x) / max(uZRange.y - uZRange.x, 0.001), 0.0, 1.0);
  // aCol 已按归一化字节传入（0~1）
  vCol = mix(aCol, ramp(t), uUseHeight);
}`;

const FRAG = `#version 300 es
precision highp float;
in vec3 vCol;
uniform float uRound;
out vec4 outColor;
void main() {
  if (uRound > 0.5) {
    vec2 d = gl_PointCoord - 0.5;
    if (dot(d, d) > 0.25) discard;
  }
  outColor = vec4(vCol, 1.0);
}`;

const DEFAULT_VIEW = { yaw: -2.2, pitch: 0.82 };
const TOP_VIEW = { yaw: -Math.PI / 2, pitch: 1.53 };
// 与 HUD 图层色块保持一致
const COLOR_MARKER = [46, 230, 214];
const COLOR_MARKER_AXIS = [24, 110, 104];
const COLOR_SCAN = [56, 189, 248];
const COLOR_TRAJ = [251, 146, 60];
const COLOR_GRID = [78, 96, 118];
const COLOR_AXIS_X = [132, 96, 96];
const COLOR_AXIS_Y = [92, 134, 104];

function perspective(fov, aspect, near, far) {
  const f = 1 / Math.tan(fov / 2);
  const out = new Float32Array(16);
  out[0] = f / aspect;
  out[5] = f;
  out[10] = (far + near) / (near - far);
  out[11] = -1;
  out[14] = (2 * far * near) / (near - far);
  return out;
}

function lookAt(eye, target, up) {
  let zx = eye[0] - target[0];
  let zy = eye[1] - target[1];
  let zz = eye[2] - target[2];
  let len = Math.hypot(zx, zy, zz) || 1;
  zx /= len; zy /= len; zz /= len;
  let xx = up[1] * zz - up[2] * zy;
  let xy = up[2] * zx - up[0] * zz;
  let xz = up[0] * zy - up[1] * zx;
  len = Math.hypot(xx, xy, xz) || 1;
  xx /= len; xy /= len; xz /= len;
  const yx = zy * xz - zz * xy;
  const yy = zz * xx - zx * xz;
  const yz = zx * xy - zy * xx;
  return new Float32Array([
    xx, yx, zx, 0,
    xy, yy, zy, 0,
    xz, yz, zz, 0,
    -(xx * eye[0] + xy * eye[1] + xz * eye[2]),
    -(yx * eye[0] + yy * eye[1] + yz * eye[2]),
    -(zx * eye[0] + zy * eye[1] + zz * eye[2]),
    1,
  ]);
}

/** 组装交错的「顶点 3×f32 + 颜色 3×u8」缓冲：每顶点 16 字节 */
function packVertices(positions, color) {
  const count = positions.length / 3;
  const buffer = new ArrayBuffer(count * 16);
  const floats = new Float32Array(buffer);
  const bytes = new Uint8Array(buffer);
  for (let i = 0; i < count; i += 1) {
    floats[i * 4] = positions[i * 3];
    floats[i * 4 + 1] = positions[i * 3 + 1];
    floats[i * 4 + 2] = positions[i * 3 + 2];
    bytes[i * 16 + 12] = color[0];
    bytes[i * 16 + 13] = color[1];
    bytes[i * 16 + 14] = color[2];
  }
  return { buffer, count };
}

/** xy 折线 → 交错的 3D 顶点（z = 0.02，避免与网格重叠闪烁） */
function packTrajectory(xy, color) {
  const count = xy.length / 2;
  const buffer = new ArrayBuffer(Math.max(count, 1) * 16);
  const floats = new Float32Array(buffer);
  const bytes = new Uint8Array(buffer);
  for (let i = 0; i < count; i += 1) {
    floats[i * 4] = xy[i * 2];
    floats[i * 4 + 1] = xy[i * 2 + 1];
    floats[i * 4 + 2] = 0.02;
    bytes[i * 16 + 12] = color[0];
    bytes[i * 16 + 13] = color[1];
    bytes[i * 16 + 14] = color[2];
  }
  return { buffer, count };
}

/** xy 平面网格线（含 x/y 轴高亮） */
function packGrid(half, step) {
  const positions = [];
  const colors = [];
  const line = (ax, ay, bx, by, color) => {
    positions.push(ax, ay, 0, bx, by, 0);
    colors.push(color[0], color[1], color[2]);
  };
  for (let value = -half; value <= half + 1e-6; value += step) {
    const isXAxis = Math.abs(value) < 1e-6;
    line(-half, value, half, value, isXAxis ? COLOR_AXIS_X : COLOR_GRID);
    line(value, -half, value, half, isXAxis ? COLOR_AXIS_Y : COLOR_GRID);
  }
  const count = positions.length / 3;
  const buffer = new ArrayBuffer(count * 16);
  const floats = new Float32Array(buffer);
  const bytes = new Uint8Array(buffer);
  for (let i = 0; i < count; i += 1) {
    floats[i * 4] = positions[i * 3];
    floats[i * 4 + 1] = positions[i * 3 + 1];
    floats[i * 4 + 2] = positions[i * 3 + 2];
    bytes[i * 16 + 12] = colors[i * 3];
    bytes[i * 16 + 13] = colors[i * 3 + 1];
    bytes[i * 16 + 14] = colors[i * 3 + 2];
  }
  return { buffer, count };
}

function parseColor(text, fallback) {
  const match = /^#?([0-9a-f]{6})$/i.exec((text || '').trim());
  if (!match) return fallback;
  const value = parseInt(match[1], 16);
  return [((value >> 16) & 255) / 255, ((value >> 8) & 255) / 255, (value & 255) / 255];
}

export default {
  name: 'Viewer3D',
  props: {
    // { cloud, scan, traj, grid } 图层开关
    layers: {
      type: Object,
      default: () => ({ cloud: true, scan: true, traj: true, grid: true }),
    },
    viewMode: { type: String, default: 'free' },   // follow | free | top
    pointSize: { type: Number, default: 1 },       // 0.5 ~ 3
    colorMode: { type: String, default: 'rgb' },   // rgb | height
  },
  setup(props) {
    const stage = ref(null);
    const canvas = ref(null);
    const pointCount = ref(0);
    const error = ref('');
    const hasData = ref(false);

    let gl = null;
    let program = null;
    let loc = {};
    let cloudVao = null;
    let cloudXyz = null;
    let cloudRgb = null;
    let cloudCount = 0;
    // 交错布局的图层：网格 / 机器人 / 扫描 / 轨迹
    const layer = {};
    let gridHalf = 0;
    let gridCount = 0;
    let markerCount = 0;
    let scanCount = 0;
    let trajCount = 0;
    let bounds = null;
    let fitted = false;
    let dirty = true;
    let needResize = true;
    let raf = 0;
    let observer = null;
    let drag = null;
    let stageColor = [0.027, 0.035, 0.051];
    const cam = { target: [0, 0, 0.4], dist: 6, ...DEFAULT_VIEW };
    const lastPose = [0, 0, 0];

    function compile(type, source) {
      const shader = gl.createShader(type);
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
        throw new Error(gl.getShaderInfoLog(shader) || '着色器编译失败');
      }
      return shader;
    }

    function makeLayer(name) {
      const vao = gl.createVertexArray();
      gl.bindVertexArray(vao);
      const buffer = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 16, 0);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 3, gl.UNSIGNED_BYTE, true, 16, 12);
      gl.bindVertexArray(null);
      return { vao, buffer, count: 0 };
    }

    function uploadLayer(name, packed) {
      const target = layer[name];
      if (!target) return;
      target.count = packed.count;
      gl.bindBuffer(gl.ARRAY_BUFFER, target.buffer);
      gl.bufferData(gl.ARRAY_BUFFER, packed.buffer, gl.DYNAMIC_DRAW);
    }

    function init() {
      const el = canvas.value;
      gl = el.getContext('webgl2', { antialias: true });
      if (!gl) {
        error.value = '当前浏览器不支持 WebGL2，无法显示 3D 视图';
        return;
      }
      program = gl.createProgram();
      gl.attachShader(program, compile(gl.VERTEX_SHADER, VERT));
      gl.attachShader(program, compile(gl.FRAGMENT_SHADER, FRAG));
      gl.linkProgram(program);
      if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
        error.value = gl.getProgramInfoLog(program) || '着色器链接失败';
        return;
      }
      ['uView', 'uProj', 'uPointSize', 'uDpr', 'uUseHeight', 'uZRange', 'uRound']
        .forEach((name) => { loc[name] = gl.getUniformLocation(program, name); });

      // 点云：xyz 与 rgb 各用一个缓冲
      cloudVao = gl.createVertexArray();
      gl.bindVertexArray(cloudVao);
      cloudXyz = gl.createBuffer();
      cloudRgb = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, cloudXyz);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, cloudRgb);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 3, gl.UNSIGNED_BYTE, true, 0, 0);
      gl.bindVertexArray(null);

      ['grid', 'marker', 'scan', 'traj'].forEach((name) => { layer[name] = makeLayer(name); });
      ensureGrid(6);
      setPose(0, 0, 0);
      syncStageColor();
      gl.enable(gl.DEPTH_TEST);
    }

    function syncStageColor() {
      const style = getComputedStyle(document.documentElement);
      stageColor = parseColor(style.getPropertyValue('--stage'), stageColor);
    }

    function ensureGrid(half) {
      if (!gl || half <= gridHalf) return;
      const step = half <= 6 ? 0.5 : (half <= 20 ? 1 : (half <= 60 ? 5 : 10));
      gridHalf = Math.ceil(half / step) * step;
      uploadLayer('grid', packGrid(gridHalf, step));
      gridCount = layer.grid.count;
      dirty = true;
    }

    function setPose(x, y, yaw) {
      if (!gl) return;
      lastPose[0] = x; lastPose[1] = y; lastPose[2] = yaw;
      const c = Math.cos(yaw);
      const s = Math.sin(yaw);
      const rot = (px, py, z) => [x + px * c - py * s, y + px * s + py * c, z];
      const buffer = new ArrayBuffer(5 * 16);
      const floats = new Float32Array(buffer);
      const bytes = new Uint8Array(buffer);
      const put = (index, point, color) => {
        floats[index * 4] = point[0];
        floats[index * 4 + 1] = point[1];
        floats[index * 4 + 2] = point[2];
        bytes[index * 16 + 12] = color[0];
        bytes[index * 16 + 13] = color[1];
        bytes[index * 16 + 14] = color[2];
      };
      // 箭头（3 顶点三角形）+ 竖直轴线（2 顶点）
      put(0, rot(0.30, 0, 0.02), COLOR_MARKER);
      put(1, rot(-0.14, 0.15, 0.02), COLOR_MARKER);
      put(2, rot(-0.14, -0.15, 0.02), COLOR_MARKER);
      put(3, [x, y, 0], COLOR_MARKER_AXIS);
      put(4, [x, y, 0.6], COLOR_MARKER_AXIS);
      markerCount = 5;
      gl.bindBuffer(gl.ARRAY_BUFFER, layer.marker.buffer);
      gl.bufferData(gl.ARRAY_BUFFER, buffer, gl.DYNAMIC_DRAW);
      if (props.viewMode === 'follow' || props.viewMode === 'top') {
        cam.target[0] = x;
        cam.target[1] = y;
      }
      dirty = true;
    }

    function setCloud(xyz, rgb) {
      if (!gl) return;
      cloudCount = xyz.length / 3;
      gl.bindVertexArray(cloudVao);
      gl.bindBuffer(gl.ARRAY_BUFFER, cloudXyz);
      gl.bufferData(gl.ARRAY_BUFFER, xyz, gl.DYNAMIC_DRAW);
      gl.bindBuffer(gl.ARRAY_BUFFER, cloudRgb);
      gl.bufferData(gl.ARRAY_BUFFER,
        rgb || new Uint8Array(cloudCount * 3).fill(200), gl.DYNAMIC_DRAW);
      gl.bindVertexArray(null);
      bounds = measure(xyz);
      pointCount.value = cloudCount;
      hasData.value = cloudCount > 0;
      if (bounds) {
        ensureGrid(Math.max(Math.abs(bounds.min[0]), Math.abs(bounds.max[0]),
          Math.abs(bounds.min[1]), Math.abs(bounds.max[1])) + 0.5);
      }
      syncStageColor();
      // 首帧自动取景，之后保持用户视角
      if (!fitted && bounds) {
        fitted = true;
        fit();
      }
      dirty = true;
    }

    function setScan(xyz) {
      if (!gl) return;
      const packed = packVertices(xyz || new Float32Array(0), COLOR_SCAN);
      scanCount = packed.count;
      uploadLayer('scan', packed);
      dirty = true;
    }

    function setTrajectory(xy) {
      if (!gl) return;
      const packed = packTrajectory(xy || new Float32Array(0), COLOR_TRAJ);
      trajCount = packed.count;
      uploadLayer('traj', packed);
      dirty = true;
    }

    function clear() {
      cloudCount = 0;
      scanCount = 0;
      trajCount = 0;
      bounds = null;
      fitted = false;
      pointCount.value = 0;
      hasData.value = false;
      dirty = true;
    }

    function measure(xyz) {
      if (!xyz.length) return null;
      const min = [Infinity, Infinity, Infinity];
      const max = [-Infinity, -Infinity, -Infinity];
      for (let i = 0; i < xyz.length; i += 3) {
        for (let axis = 0; axis < 3; axis += 1) {
          const value = xyz[i + axis];
          if (value < min[axis]) min[axis] = value;
          if (value > max[axis]) max[axis] = value;
        }
      }
      return { min, max };
    }

    function fit() {
      if (bounds) {
        const [ax, ay, az] = bounds.min;
        const [bx, by, bz] = bounds.max;
        cam.target = [(ax + bx) / 2, (ay + by) / 2, (az + bz) / 2];
        const radius = Math.max(Math.hypot(bx - ax, by - ay, bz - az) / 2, 0.8);
        cam.dist = Math.min(Math.max(radius * 2.3, 2.0), 120);
      } else if (lastPose && (lastPose[0] || lastPose[1])) {
        cam.target = [lastPose[0], lastPose[1], 0.3];
        cam.dist = 6;
      } else {
        cam.target = [0, 0, 0.4];
        cam.dist = 6;
      }
      const preset = props.viewMode === 'top' ? TOP_VIEW : DEFAULT_VIEW;
      cam.yaw = preset.yaw;
      cam.pitch = preset.pitch;
      dirty = true;
    }

    function eye() {
      const cp = Math.cos(cam.pitch);
      const sp = Math.sin(cam.pitch);
      return [
        cam.target[0] + cam.dist * cp * Math.cos(cam.yaw),
        cam.target[1] + cam.dist * cp * Math.sin(cam.yaw),
        cam.target[2] + cam.dist * sp,
      ];
    }

    function resize() {
      const el = canvas.value;
      const box = stage.value;
      if (!el || !box) return;
      const dpr = window.devicePixelRatio || 1;
      const width = Math.max(1, Math.round(box.clientWidth * dpr));
      const height = Math.max(1, Math.round(box.clientHeight * dpr));
      if (el.width !== width || el.height !== height) {
        el.width = width;
        el.height = height;
      }
      gl.viewport(0, 0, width, height);
    }

    function draw() {
      dirty = false;
      if (!gl || !program) return;
      if (needResize) {
        needResize = false;
        resize();
      }
      const dpr = window.devicePixelRatio || 1;
      gl.clearColor(stageColor[0], stageColor[1], stageColor[2], 1);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      gl.useProgram(program);
      const aspect = canvas.value.width / Math.max(1, canvas.value.height);
      gl.uniformMatrix4fv(loc.uProj, false, perspective(0.9, aspect, 0.05, 500));
      gl.uniformMatrix4fv(loc.uView, false, lookAt(eye(), cam.target, [0, 0, 1]));
      gl.uniform1f(loc.uDpr, dpr);
      gl.uniform1f(loc.uUseHeight, 0);
      gl.uniform1f(loc.uRound, 0);
      gl.uniform1f(loc.uPointSize, 0);

      // 地面网格
      if (props.layers.grid && gridCount) {
        gl.bindVertexArray(layer.grid.vao);
        gl.drawArrays(gl.LINES, 0, gridCount);
      }
      // 机器人标记：箭头 + 竖直轴
      if (markerCount) {
        gl.bindVertexArray(layer.marker.vao);
        gl.drawArrays(gl.TRIANGLES, 0, 3);
        gl.drawArrays(gl.LINES, 3, 2);
      }
      // 轨迹
      if (props.layers.traj && trajCount >= 2) {
        gl.bindVertexArray(layer.traj.vao);
        gl.drawArrays(gl.LINE_STRIP, 0, trajCount);
      }
      // 当前帧扫描
      if (props.layers.scan && scanCount) {
        gl.bindVertexArray(layer.scan.vao);
        gl.uniform1f(loc.uPointSize, 9 * dpr);
        gl.uniform1f(loc.uRound, 1);
        gl.drawArrays(gl.POINTS, 0, scanCount);
        gl.uniform1f(loc.uRound, 0);
      }
      // 点云
      if (props.layers.cloud && cloudCount && bounds) {
        gl.bindVertexArray(cloudVao);
        gl.uniform1f(loc.uPointSize, 16 * dpr * Math.max(0.3, Number(props.pointSize) || 1));
        gl.uniform1f(loc.uUseHeight, props.colorMode === 'height' ? 1 : 0);
        gl.uniform1f(loc.uRound, 1);
        gl.uniform2f(loc.uZRange, bounds.min[2], bounds.max[2]);
        gl.drawArrays(gl.POINTS, 0, cloudCount);
      }
      gl.bindVertexArray(null);
    }

    function loop() {
      if (dirty) draw();
      raf = requestAnimationFrame(loop);
    }

    // ---------- 交互 ----------
    function onDown(event) {
      if (!gl) return;
      const panOnly = props.viewMode === 'top';
      drag = {
        mode: (event.button !== 0 || event.shiftKey || panOnly) ? 'pan' : 'rotate',
        x: event.clientX,
        y: event.clientY,
      };
      if (canvas.value.setPointerCapture) {
        try { canvas.value.setPointerCapture(event.pointerId); } catch (err) { /* 忽略 */ }
      }
    }

    function onMove(event) {
      if (!drag) return;
      const dx = event.clientX - drag.x;
      const dy = event.clientY - drag.y;
      drag.x = event.clientX;
      drag.y = event.clientY;
      if (drag.mode === 'rotate' && props.viewMode !== 'top') {
        cam.yaw -= dx * 0.008;
        cam.pitch = Math.min(1.5, Math.max(0.05, cam.pitch + dy * 0.006));
      } else {
        // 沿相机的右方向与上方向平移目标点
        const k = cam.dist * 0.0016;
        const sy = Math.sin(cam.yaw);
        const cy = Math.cos(cam.yaw);
        const sp = Math.sin(cam.pitch);
        const cp = Math.cos(cam.pitch);
        cam.target[0] += (sy * dx - sp * cy * dy) * k;
        cam.target[1] += (-cy * dx - sp * sy * dy) * k;
        cam.target[2] += cp * dy * k;
      }
      dirty = true;
    }

    function onUp() {
      drag = null;
    }

    function onWheel(event) {
      if (!gl) return;
      cam.dist = Math.min(200, Math.max(0.4, cam.dist * Math.exp(event.deltaY * 0.0012)));
      dirty = true;
    }

    onMounted(() => {
      init();
      observer = new ResizeObserver(() => {
        needResize = true;
        dirty = true;
      });
      observer.observe(stage.value);
      raf = requestAnimationFrame(loop);
    });

    onUnmounted(() => {
      cancelAnimationFrame(raf);
      if (observer) observer.disconnect();
      if (gl) gl.getExtension('WEBGL_lose_context')?.loseContext();
    });

    watch(() => props.viewMode, (mode) => {
      if (mode === 'top') {
        cam.yaw = TOP_VIEW.yaw;
        cam.pitch = TOP_VIEW.pitch;
      } else if (mode === 'follow') {
        cam.target[0] = lastPose[0];
        cam.target[1] = lastPose[1];
      }
      dirty = true;
    });
    watch(() => props.colorMode, () => { dirty = true; });
    watch(() => props.pointSize, () => { dirty = true; });
    watch(() => props.layers, () => { dirty = true; }, { deep: true });

    return {
      stage, canvas, pointCount, error, hasData,
      setCloud, setScan, setTrajectory, setPose, clear, fit,
      onDown, onMove, onUp, onWheel,
    };
  },
  template: `
    <div class="view3d" ref="stage">
      <canvas ref="canvas"
              @pointerdown="onDown" @pointermove="onMove" @pointerup="onUp"
              @pointerleave="onUp" @pointercancel="onUp" @wheel.prevent="onWheel"
              @dblclick="fit" @contextmenu.prevent></canvas>
    </div>`,
};
