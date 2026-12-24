/* 全局状态与 API 封装：所有页面共享同一份 status / 路线 / 主题 */
const { reactive, computed } = Vue;

const THEME_KEY = 'fishbot-console-theme';
const PAGE_KEY = 'fishbot-console-page';
const LAYERS_KEY = 'fishbot-console-layers';
const WORLD_KEY = 'fishbot-console-world';

/** 地图图层开关（代价地图/全局路线）跨页面、跨刷新都保持 */
function readLayers() {
  try {
    const saved = JSON.parse(localStorage.getItem(LAYERS_KEY) || '{}');
    return { cost: saved.cost === true, plan: saved.plan !== false };
  } catch (err) {
    return { cost: false, plan: true };
  }
}

export const PAGES = [
  { id: 'mapping', name: '建图', icon: 'map', desc: '选择仿真场景，实时 3D 建图并保存 2D + 3D 地图' },
  { id: 'maps', name: '地图库', icon: 'layers', desc: '浏览、预览与清理已保存的地图' },
  { id: 'navigation', name: '导航', icon: 'navigation', desc: '在地图上设置初始位姿与导航目标' },
  { id: 'patrol', name: '巡检', icon: 'route', desc: '编辑巡检路线、执行任务与查看结果' },
  { id: 'images', name: '巡检图像', icon: 'image', desc: '巡检过程中自动留存的现场照片' },
  { id: 'monitor', name: '监控', icon: 'activity', desc: '进程、话题、节点与日志' },
  { id: 'settings', name: '设置', icon: 'settings', desc: '外观、连接与运行参数' },
];

export const state = reactive({
  page: localStorage.getItem(PAGE_KEY) || 'mapping',
  theme: localStorage.getItem(THEME_KEY) || 'dark',
  connected: false,
  status: null,
  routes: [],
  route: null,
  images: [],
  maps: [],
  maps3d: [],
  worlds: [],
  selectedWorld: localStorage.getItem(WORLD_KEY) || '',
  monitor: null,
  settings: null,
  busy: {},
  toast: { id: 0, text: '', error: false },
  logName: '',
  tool: 'goal',
  layers: readLayers(),
});

export function setLayer(name, on) {
  if (!(name in state.layers)) return;
  state.layers[name] = !!on;
  localStorage.setItem(LAYERS_KEY, JSON.stringify(state.layers));
}

export const pageMeta = computed(
  () => PAGES.find((item) => item.id === state.page) || PAGES[0]);

export const mapMeta = computed(() => (state.status && state.status.map) || {});

export const robot = computed(() => (state.status && state.status.robot) || {});

export const patrol = computed(() => (state.status && state.status.patrol) || {});

/** 3D 点云摘要（体素数/来源/范围），由 SSE 每秒刷新 */
export const map3d = computed(() => (robot.value && robot.value.map3d) || {});

export function setPage(id) {
  if (!PAGES.some((item) => item.id === id)) return;
  state.page = id;
  localStorage.setItem(PAGE_KEY, id);
  if (window.location.hash !== `#${id}`) {
    window.history.replaceState(null, '', `#${id}`);
  }
}

export function setTheme(name) {
  state.theme = name === 'light' ? 'light' : 'dark';
  document.documentElement.dataset.theme = state.theme;
  localStorage.setItem(THEME_KEY, state.theme);
}

export function notify(text, error = false) {
  state.toast = { id: Date.now(), text: String(text || ''), error: !!error };
}

export async function api(path, options = {}) {
  const init = { ...options };
  init.headers = { 'Content-Type': 'application/json', ...(options.headers || {}) };
  if (init.body && typeof init.body !== 'string') {
    init.body = JSON.stringify(init.body);
  }
  const res = await fetch(path, init);
  let data = {};
  try {
    data = await res.json();
  } catch (err) {
    data = {};
  }
  if (!res.ok || data.ok === false) {
    throw new Error(data.message || `请求失败（HTTP ${res.status}）`);
  }
  return data;
}

/** 统一的“执行 + 错误提示 + 忙碌标记”包装 */
export async function run(key, fn) {
  if (key) state.busy[key] = true;
  try {
    return await fn();
  } catch (err) {
    notify(err.message || String(err), true);
    return null;
  } finally {
    if (key) state.busy[key] = false;
  }
}

export function isBusy(key) {
  return !!state.busy[key];
}

// ==================== 状态推送 ====================
let source = null;

export function connectEvents() {
  if (source) source.close();
  source = new EventSource('/api/v1/events');
  source.onopen = () => { state.connected = true; };
  source.onmessage = (event) => {
    state.connected = true;
    try {
      state.status = JSON.parse(event.data);
    } catch (err) {
      /* 忽略单帧坏数据 */
    }
  };
  source.onerror = () => { state.connected = false; };
}

// ==================== 路线 ====================
export async function refreshRoutes() {
  return run('routes', async () => {
    const data = await api('/api/v1/routes');
    state.routes = data.routes || [];
    const current = state.route ? state.route.name : '';
    const exists = state.routes.some((item) => item.name === current);
    if (!exists && state.routes.length) {
      await selectRoute(state.routes[0].name);
    } else if (!state.routes.length) {
      state.route = null;
    }
  });
}

export async function selectRoute(name) {
  if (!name) return;
  return run('route', async () => {
    state.route = await api(`/api/v1/routes/${encodeURIComponent(name)}`);
  });
}

export async function createRoute(name, loop, waitTime, onFailure = 'stop') {
  return run('route-new', async () => {
    await api('/api/v1/routes', {
      method: 'POST',
      body: {
        name,
        loop: !!loop,
        wait_time: Number(waitTime) || 2.0,
        on_failure: onFailure,
      },
    });
    await refreshRoutes();
    await selectRoute(name);
    notify(`路线 ${name} 已创建`);
  });
}

export async function deleteRoute(name) {
  if (!name) return null;
  return run('route-del', async () => {
    const data = await api(`/api/v1/routes/${encodeURIComponent(name)}`, {
      method: 'DELETE',
    });
    notify(data.message || `路线 ${name} 已删除`);
    await refreshRoutes();
    return data;
  });
}

export async function patchRoute(patch) {
  if (!state.route) return;
  return run('route-patch', async () => {
    const data = await api(`/api/v1/routes/${encodeURIComponent(state.route.name)}`, {
      method: 'PATCH',
      body: patch,
    });
    state.route = data.route;
    await refreshRoutes();
  });
}

export async function addPoint(body) {
  if (!state.route) {
    notify('请先选择路线', true);
    return;
  }
  return run('point-add', async () => {
    const data = await api(
      `/api/v1/routes/${encodeURIComponent(state.route.name)}/points`,
      { method: 'POST', body });
    state.route = data.route;
    notify(`已记录 ${data.point.name}`);
    await refreshRoutes();
  });
}

export async function updatePoint(index, fields) {
  if (!state.route) return null;
  return run('point-edit', async () => {
    const data = await api(
      `/api/v1/routes/${encodeURIComponent(state.route.name)}/points/${index}`,
      { method: 'PATCH', body: fields });
    state.route = data.route;
    notify(`点位 ${data.point.name} 已更新`);
    await refreshRoutes();
    return data.point;
  });
}

export async function deletePoint(index) {
  if (!state.route) return;
  return run('point-del', async () => {
    const data = await api(
      `/api/v1/routes/${encodeURIComponent(state.route.name)}/points/${index}`,
      { method: 'DELETE' });
    state.route = data.route;
    notify(`已删除点位 ${index}`);
    await refreshRoutes();
  });
}

// ==================== 巡检任务 ====================
export async function startPatrol() {
  if (!state.route) {
    notify('请先选择路线', true);
    return;
  }
  return run('patrol', async () => {
    const data = await api('/api/v1/patrol/start', {
      method: 'POST',
      body: { route: state.route.name },
    });
    notify(data.message || '巡检已开始');
  });
}

export async function stopPatrol() {
  return run('patrol', async () => {
    const data = await api('/api/v1/patrol/stop', { method: 'POST' });
    notify(data.message || '已停止');
  });
}

export async function skipPatrol() {
  return run('patrol', async () => {
    const data = await api('/api/v1/patrol/skip', { method: 'POST' });
    notify(data.message || '已跳过当前点');
  });
}

// ==================== 导航 ====================
export async function sendGoal(x, y, yaw) {
  return run('goal', async () => {
    const data = await api('/api/v1/goal', { method: 'POST', body: { x, y, yaw } });
    notify(data.message || '导航目标已发送');
  });
}

export async function cancelGoal() {
  return run('goal', async () => {
    const data = await api('/api/v1/goal', { method: 'DELETE' });
    notify(data.message || '已取消导航');
  });
}

export async function setInitialPose(x, y, yaw) {
  return run('pose', async () => {
    await api('/api/v1/localization', { method: 'POST', body: { x, y, yaw } });
    notify(`初始位姿已发布：${x.toFixed(2)}, ${y.toFixed(2)}`);
  });
}

export const PLANNER_FALLBACK = [
  { id: 'navfn', name: 'NavFn（Dijkstra）', desc: '栅格最短路，稳定但贴近障碍' },
  { id: 'navfn_astar', name: 'NavFn（A*）', desc: '搜索更快、容差更小' },
  { id: 'smac', name: 'Smac 2D（A* + 平滑）', desc: '带运动学约束并平滑路径' },
  { id: 'theta', name: 'Theta*（任意角度）', desc: '任意角度折线，绕障更灵活' },
];

export async function setPlanner(id) {
  return run('planner', async () => {
    const data = await api('/api/v1/planner', {
      method: 'POST',
      body: { planner: id },
    });
    if (state.settings && state.settings.planner) {
      state.settings.planner.active = id;
    }
    if (data.mode === 'navigation') {
      notify('正在重启导航模式以应用规划器…');
      await setMode('stop');
      await setMode('navigation');
      notify('导航模式已按新规划器重启');
    } else {
      notify(data.message || '规划器已切换');
    }
    return data;
  });
}

export async function clearCostmaps() {
  return run('costmap', async () => {
    const data = await api('/api/v1/costmap/clear', { method: 'POST' });
    notify(data.message || '已清除代价地图');
  });
}

// ==================== 仿真 / 模式 ====================
export function setSelectedWorld(file) {
  state.selectedWorld = String(file || '');
  localStorage.setItem(WORLD_KEY, state.selectedWorld);
}

export async function listWorlds() {
  return run('worlds', async () => {
    const data = await api('/api/v1/worlds');
    state.worlds = data.worlds || [];
    if (!state.worlds.some((item) => item.file === state.selectedWorld)) {
      const active = state.worlds.find((item) => item.active);
      const fallback = active ? active.file : (
        state.worlds[0] ? state.worlds[0].file : '');
      if (fallback) setSelectedWorld(fallback);
    }
    return state.worlds;
  });
}

export async function toggleSimulation(world = '') {
  const running = !!robot.value.sim_running;
  return run('sim', async () => {
    const body = running ? { action: 'stop' } : { action: 'start', gui: true };
    const choice = typeof world === 'string' && world
      ? world : state.selectedWorld;
    if (!running && choice) body.world = choice;
    const data = await api('/api/v1/simulation', { method: 'POST', body });
    if (!running && choice) {
      state.worlds = state.worlds.map((item) => (
        { ...item, active: item.file === choice }));
    }
    notify(data.message || (running ? '仿真已停止' : '仿真启动中'));
    return data;
  });
}

export async function setMode(mode) {
  return run('mode', async () => {
    const data = await api('/api/v1/mode', { method: 'POST', body: { mode } });
    notify(data.message || `模式：${mode}`);
  });
}

/** 强制复位：把仿真里的机器人瞬移回原点，并重置定位估计 */
export async function resetToHome() {
  return run('home', async () => {
    const data = await api('/api/v1/home', {
      method: 'POST',
      body: { action: 'reset' },
    });
    notify(data.message || '机器人已复位到原点');
    return data;
  });
}

/** 建图画花了：停 SLAM → 回原点 → 重新开始建图 */
export async function restartMapping() {
  return run('home', async () => {
    const data = await api('/api/v1/home', {
      method: 'POST',
      body: { action: 'restart_mapping' },
    });
    notify(data.message || '已回原点并重新开始建图');
    return data;
  });
}

export async function startExplore() {
  return run('explore', async () => {
    const data = await api('/api/v1/mapping/explore', {
      method: 'POST',
      body: { action: 'start' },
    });
    notify(data.message || '自动探索建图已启动');
    return data;
  });
}

export async function stopExplore() {
  return run('explore', async () => {
    const data = await api('/api/v1/mapping/explore', {
      method: 'POST',
      body: { action: 'stop' },
    });
    notify(data.message || '已停止自动探索');
    return data;
  });
}

export async function teleop(linear, angular) {
  // 高频调用，失败静默，避免连续弹提示
  try {
    await api('/api/v1/teleop', {
      method: 'POST',
      body: { linear: Number(linear) || 0, angular: Number(angular) || 0 },
    });
  } catch (err) {
    /* 忽略单次失败 */
  }
}

export async function estop() {
  return run('estop', async () => {
    const data = await api('/api/v1/estop', { method: 'POST' });
    notify(data.message || '已急停');
  });
}

// ==================== 地图 ====================
export async function refreshMap() {
  return run('map-refresh', async () => {
    const data = await api('/api/v1/maps/refresh', { method: 'POST' });
    notify(data.message || '地图已刷新');
  });
}

/** 静默拉取 /map 实时栅格（建图页轮询用，失败不打扰用户） */
export async function refreshLiveMap() {
  try {
    await api('/api/v1/map/live', { method: 'POST' });
    return true;
  } catch (err) {
    return false;
  }
}

export async function saveMap(name) {
  return run('map-save', async () => {
    const data = await api('/api/v1/map/save', {
      method: 'POST',
      body: name ? { name } : {},
    });
    notify(`地图已保存：${data.map.yaml_path}`);
    await listMaps();
    return data.map;
  });
}

export async function listMaps() {
  return run('maps', async () => {
    const data = await api('/api/v1/maps');
    state.maps = data.maps || [];
  });
}

export async function loadMap(name) {
  return run('map-load', async () => {
    const data = await api('/api/v1/maps/load', { method: 'POST', body: { name } });
    notify(data.message || '地图已加载');
    await listMaps();
  });
}

/** 把编辑后的地图（image 为画布导出的 data URL）另存为新地图 */
export async function saveMapCopy(source, name, image) {
  return run('map-save-as', async () => {
    const body = { source, name };
    if (image) body.image = image;
    const data = await api('/api/v1/maps/save-as', { method: 'POST', body });
    notify(`已另存为新地图：${data.map.name}`);
    await listMaps();
    return data;
  });
}

export async function deleteMap(name) {
  return run('map-del', async () => {
    const data = await api(`/api/v1/maps/${encodeURIComponent(name)}`, {
      method: 'DELETE',
    });
    notify(data.message || '地图已删除');
    await listMaps();
  });
}

// ==================== 3D 建图 ====================
export async function listMaps3d() {
  return run('maps3d', async () => {
    const data = await api('/api/v1/map3d/library');
    state.maps3d = data.maps || [];
  });
}

export async function resetMap3d() {
  return run('map3d-reset', async () => {
    const data = await api('/api/v1/map3d/reset', { method: 'POST' });
    notify(data.message || '3D 点云已清空');
  });
}

export async function saveMap3d(name) {
  return run('map3d-save', async () => {
    const data = await api('/api/v1/map3d/save', {
      method: 'POST',
      body: name ? { name } : {},
    });
    notify(`3D 地图已保存：${data.map.name}（${data.map.points.toLocaleString()} 点）`);
    await listMaps3d();
    return data.map;
  });
}

export async function deleteMap3d(name) {
  if (!name) return null;
  return run('map3d-del', async () => {
    const data = await api(`/api/v1/map3d/library/${encodeURIComponent(name)}`, {
      method: 'DELETE',
    });
    notify(data.message || '3D 地图已删除');
    await listMaps3d();
    return data;
  });
}

/** 点云是二进制，不能走 api() 的 JSON 解析 */
async function fetchBinary(url, label) {
  const res = await fetch(url, { cache: 'no-store' });
  if (!res.ok) {
    let message = `${label}下载失败（HTTP ${res.status}）`;
    try {
      const data = await res.json();
      if (data.message) message = data.message;
    } catch (err) {
      /* 非 JSON 错误体，沿用默认提示 */
    }
    throw new Error(message);
  }
  return res.arrayBuffer();
}

/** 建图实时帧（P3DF：点云 + 当前扫描 + 轨迹） */
export function fetchMap3dFrame(url = '/api/v1/map3d/frame?max=100000') {
  return fetchBinary(url, '实时点云');
}

/** 已保存 3D 地图的回放点云（P3DM） */
export function fetchMap3dCloud(url) {
  return fetchBinary(url, '点云');
}

// ==================== 图像 ====================
export async function refreshImages(limit = 60) {
  return run('images', async () => {
    const data = await api(`/api/v1/images?limit=${limit}`);
    state.images = data.images || [];
  });
}

export async function deleteImage(name) {
  if (!name) return null;
  return run('image-del', async () => {
    const data = await api(`/api/v1/images/${encodeURIComponent(name)}`, {
      method: 'DELETE',
    });
    notify(data.message || '图片已删除');
    await refreshImages(120);
    return data;
  });
}

export async function speak(text) {
  return run('speak', async () => {
    if (!String(text || '').trim()) {
      notify('请输入播报内容', true);
      return;
    }
    await api('/api/v1/voice', { method: 'POST', body: { text } });
    notify('播报已发送');
  });
}

// ==================== 监控 / 设置 ====================
export async function refreshMonitor() {
  const suffix = state.logName ? `?log=${encodeURIComponent(state.logName)}` : '';
  return run('monitor', async () => {
    state.monitor = await api(`/api/v1/monitor${suffix}`);
    if (state.monitor.logs && state.monitor.logs.name) {
      state.logName = state.monitor.logs.name;
    }
  });
}

export async function refreshSettings() {
  return run('settings', async () => {
    state.settings = await api('/api/v1/settings');
  });
}
