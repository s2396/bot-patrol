/* 地图库（布局参考 slam-autonav-console）：
   上方列表（名称 / 时间 / 3D 点数 / 2D 分辨率 / 范围 / 能力标签），
   下方详情：2D 栅格 与 3D 点云 并排预览，支持加载导航、编辑 2D、下载 PLY、删除 */
const { ref, computed, watch, onMounted } = Vue;

import {
  state, mapMeta, listMaps, listMaps3d, loadMap, deleteMap, deleteMap3d,
  fetchMap3dCloud, setPage,
} from '../store.js';
import { fmt, bytes } from '../format.js';
import MapEditor from '../components/map-editor.js';

/** 已保存 3D 地图（P3DM）：16 字节头 + xyz(float32×3) + rgb(uint8×3) */
function decodeCloud(buffer) {
  const bytesView = new Uint8Array(buffer);
  if (String.fromCharCode(...bytesView.subarray(0, 4)) !== 'P3DM') {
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
  name: 'MapsPage',
  components: { MapEditor },
  setup() {
    const keyword = ref('');
    const selectedName = ref('');
    const editing = ref(null);
    const viewer = ref(null);
    const colorMode = ref('height');
    const loading3d = ref(false);
    const loadError = ref('');
    const viewerLayers = { cloud: true, scan: false, traj: false, grid: true };
    let loadSeq = 0;

    // 2D 地图与 3D 点云按名字配对：同一张地图的 yaml/pgm 与 ply 同名
    const all = computed(() => {
      const merged = new Map();
      for (const m of state.maps || []) {
        merged.set(m.name, {
          name: m.name,
          time: m.time || '',
          mtime: m.mtime || 0,
          resolution: m.resolution || 0,
          width: m.width || 0,
          height: m.height || 0,
          extent: m.width && m.resolution
            ? `${(m.width * m.resolution).toFixed(1)}×${(m.height * m.resolution).toFixed(1)} m`
            : '—',
          has_image: !!m.has_image,
          has2d: true,
          active: !!m.active,
          has3d: false,
          points: 0,
          plySize: 0,
        });
      }
      for (const m of state.maps3d || []) {
        const cur = merged.get(m.name) || {
          name: m.name,
          time: m.time || '',
          mtime: m.mtime || 0,
          resolution: 0,
          width: 0,
          height: 0,
          extent: '—',
          has_image: false,
          has2d: false,
          active: false,
          has3d: false,
          points: 0,
          plySize: 0,
        };
        cur.has3d = true;
        cur.points = m.points || 0;
        cur.plySize = m.size || 0;
        if ((m.mtime || 0) > (cur.mtime || 0)) {
          cur.mtime = m.mtime || 0;
          cur.time = m.time || cur.time;
        }
        merged.set(m.name, cur);
      }
      return Array.from(merged.values()).sort((a, b) => (b.mtime || 0) - (a.mtime || 0));
    });

    const items = computed(() => {
      const word = keyword.value.trim().toLowerCase();
      if (!word) return all.value;
      return all.value.filter((item) => item.name.toLowerCase().includes(word));
    });

    const selected = computed(() => {
      const list = items.value;
      if (!list.length) return null;
      return list.find((item) => item.name === selectedName.value) || list[0];
    });

    const rasterSrc = computed(() => {
      const item = selected.value;
      if (!item || !item.has2d || !item.has_image) return '';
      return `/api/v1/maps/${encodeURIComponent(item.name)}/image?v=${item.mtime || 0}`;
    });

    const busyLoad = computed(() => !!state.busy['map-load']);

    function select(name) {
      selectedName.value = name;
    }

    async function refresh() {
      await Promise.all([listMaps(), listMaps3d()]);
    }

    async function load3d(item) {
      const seq = ++loadSeq;
      loadError.value = '';
      if (!item || !item.has3d) {
        loading3d.value = false;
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

    function download(name) {
      window.open(`/api/v1/map3d/library/${encodeURIComponent(name)}/file`, '_blank');
    }

    async function useForNav(item) {
      if (!item || !item.has2d) return;
      await loadMap(item.name);
      const path = (mapMeta.value && mapMeta.value.yaml_path) || '';
      if (path.endsWith(`${item.name}.yaml`)) setPage('navigation');
    }

    async function remove(item) {
      if (!item) return;
      const what = [item.has2d ? '2D 栅格' : '', item.has3d ? '3D 点云' : '']
        .filter(Boolean).join(' + ');
      if (!window.confirm(`删除地图 ${item.name}？\n将一并删除：${what}（${bytes(item.plySize || 0)} 级文件），不可恢复。`)) {
        return;
      }
      if (item.has2d) await deleteMap(item.name);
      if (item.has3d) await deleteMap3d(item.name);
      if (selectedName.value === item.name) selectedName.value = '';
      await refresh();
    }

    function edit(item) {
      editing.value = item;
    }

    /** 编辑并另存成功后载入新地图，方便继续核对效果 */
    async function onSaved(saved) {
      editing.value = null;
      if (saved && saved.name) await loadMap(saved.name);
      await refresh();
    }

    watch(() => selected.value && selected.value.name, () => {
      load3d(selected.value);
    });

    onMounted(async () => {
      await refresh();
      load3d(selected.value);
    });

    return {
      state, keyword, items, selected, rasterSrc, editing, viewer, colorMode,
      viewerLayers, loading3d, loadError, busyLoad,
      select, refresh, edit, onSaved, remove, download, useForNav, resetView,
      // 兼容模板里未用的旧字段引用
      fmt, bytes,
    };
  },
  template: `
    <div class="page">
      <div class="maps-page">
        <section class="card">
          <div class="card-head">
            <div class="head-text">
              <h3>地图库</h3>
              <p>共 {{ items.length }} 张地图（2D 栅格 + 3D 点云同名配对），点击行查看预览</p>
            </div>
            <div class="head-tools">
              <input class="search" v-model="keyword" placeholder="搜索地图" />
              <button class="btn ghost sm" @click="refresh">刷新</button>
            </div>
          </div>

          <div class="table-wrap mk-table-wrap" v-if="items.length">
            <table class="table mk-table">
              <thead>
                <tr>
                  <th>名称</th>
                  <th>保存时间</th>
                  <th>3D 点数</th>
                  <th>2D 分辨率</th>
                  <th>2D 范围</th>
                  <th>数据</th>
                </tr>
              </thead>
              <tbody>
                <tr v-for="item in items" :key="item.name"
                    :class="{ active: selected && selected.name === item.name }"
                    @click="select(item.name)">
                  <td>
                    <span class="mk-name mono">{{ item.name }}</span>
                    <span class="chip on mk-flag" v-if="item.active">当前导航</span>
                  </td>
                  <td class="mono">{{ item.time }}</td>
                  <td class="mono">{{ item.has3d ? item.points.toLocaleString() : '—' }}</td>
                  <td class="mono">{{ item.has2d ? fmt(item.resolution, 3) + ' m/px' : '—' }}</td>
                  <td class="mono">{{ item.has2d ? item.extent : '—' }}</td>
                  <td>
                    <span class="chip" :class="item.has2d ? 'on' : ''">2D</span>
                    <span class="chip" :class="item.has3d ? 'on' : ''">3D</span>
                  </td>
                </tr>
              </tbody>
            </table>
          </div>
          <div class="empty" v-else>
            <Icon name="layers" :size="26" />
            <strong>还没有保存的地图</strong>
            <span>在「建图」页完成建图后点「保存地图（2D + 3D）」，地图会出现在这里</span>
          </div>
        </section>

        <section class="card" v-if="selected">
          <div class="card-head">
            <div class="head-text">
              <h3 class="mk-title mono">{{ selected.name }}</h3>
              <div class="chip-list mk-chips">
                <span class="chip" :class="selected.has2d ? 'on' : 'warn'">
                  {{ selected.has2d ? '2D 栅格' : '无 2D 栅格' }}
                </span>
                <span class="chip" :class="selected.has3d ? 'on' : 'warn'">
                  {{ selected.has3d ? '3D 点云' : '无 3D 点云' }}
                </span>
                <span class="chip on" v-if="selected.active">当前导航地图</span>
              </div>
            </div>
            <div class="head-tools">
              <button class="btn ghost sm" v-if="selected.has3d" @click="download(selected.name)">下载 PLY</button>
              <button class="btn ghost sm" :disabled="!selected.has2d || !selected.has_image" @click="edit(selected)">
                编辑 2D 地图
              </button>
              <button class="btn danger-ghost sm" @click="remove(selected)">删除地图</button>
              <button class="btn primary sm" :disabled="!selected.has2d || busyLoad" @click="useForNav(selected)">
                使用此地图导航
              </button>
            </div>
          </div>
          <p class="para mk-note">
            2D 栅格用于导航与避障（<span class="mono">~/bot/maps</span>），3D 点云用于三维预览（<span class="mono">~/bot/maps3d</span>），按同名配对。
          </p>

          <div class="mk-panels">
            <div class="card mk-panel">
              <div class="mk-panel-head">
                <span class="mk-panel-title">2D 栅格</span>
                <span class="muted mono" v-if="selected.has2d">
                  {{ selected.width }}×{{ selected.height }} px · {{ fmt(selected.resolution, 3) }} m/px
                </span>
                <span class="muted" v-else>无</span>
              </div>
              <div class="mk-panel-body">
                <img v-if="selected.has2d && selected.has_image" class="mk-raster"
                     :src="rasterSrc" alt="2D 栅格预览" />
                <div class="empty-inline" v-else>
                  {{ selected.has2d ? '该地图缺少栅格图片' : '该地图未保存 2D 栅格（只有 3D 点云）' }}
                </div>
              </div>
            </div>

            <div class="card mk-panel">
              <div class="mk-panel-head">
                <span class="mk-panel-title">3D 点云</span>
                <span class="muted mono" v-if="selected.has3d">{{ selected.points.toLocaleString() }} 点</span>
                <div class="mk-panel-tools" v-if="selected.has3d">
                  <div class="seg">
                    <button :class="{ on: colorMode === 'rgb' }" @click="colorMode = 'rgb'">真彩</button>
                    <button :class="{ on: colorMode === 'height' }" @click="colorMode = 'height'">高程</button>
                  </div>
                  <button class="icon-btn" title="复位视角" @click="resetView">⤢</button>
                </div>
              </div>
              <div class="mk-view">
                <Viewer3D v-if="selected.has3d" ref="viewer" :layers="viewerLayers"
                          view-mode="free" :point-size="1" :color-mode="colorMode" />
                <div class="mk-view-empty" v-else>
                  该地图未保存 3D 点云：建图时保持深度相机开启，保存地图会同时写出 PLY
                </div>
                <div class="mk-view-hint" v-if="selected.has3d && loading3d">正在加载 3D 点云…</div>
                <div class="mk-view-hint" v-if="selected.has3d && loadError">{{ loadError }}</div>
              </div>
              <p class="mk-view-tip muted" v-if="selected.has3d">左键旋转 · 右键平移 · 滚轮缩放 · 双击复位</p>
            </div>
          </div>
        </section>
      </div>

      <MapEditor v-if="editing" :key="editing.name"
                 :name="editing.name" :info="editing"
                 @close="editing = null" @saved="onSaved" />
    </div>`,
};
