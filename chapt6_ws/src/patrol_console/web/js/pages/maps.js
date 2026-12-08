/* 地图库：浏览 maps 目录，切换控制台预览并清理旧地图 */
const { ref, computed, onMounted } = Vue;

import { state, mapMeta, listMaps, loadMap, deleteMap, setPage } from '../store.js';
import { fmt, bytes } from '../format.js';
import MapEditor from '../components/map-editor.js';

export default {
  name: 'MapsPage',
  components: { MapEditor },
  setup() {
    const keyword = ref('');
    // 正在编辑的地图（点击卡片上的编辑按钮打开）
    const editing = ref(null);

    const maps = computed(() => {
      const word = keyword.value.trim().toLowerCase();
      const items = state.maps || [];
      if (!word) return items;
      return items.filter((item) => item.name.toLowerCase().includes(word));
    });

    const current = computed(() => {
      const path = mapMeta.value.yaml_path || '';
      return path ? path.split('/').pop() : '未加载';
    });

    const total = computed(() => (state.maps || []).length);

    const mapsDir = computed(() => {
      const dirs = state.settings && state.settings.dirs;
      return (dirs && dirs.maps) || '~/chapt6/maps';
    });

    async function preview(name) {
      await loadMap(name);
    }

    async function remove(name) {
      if (!window.confirm(`删除地图 ${name}？（yaml 与图片一并删除）`)) return;
      await deleteMap(name);
    }

    function edit(item) {
      editing.value = item;
    }

    /** 编辑并另存成功后，直接载入新地图，方便继续核对效果 */
    async function onSaved(saved) {
      editing.value = null;
      if (saved && saved.name) await loadMap(saved.name);
      else await listMaps();
    }

    onMounted(() => {
      listMaps();
    });

    return {
      state, keyword, maps, current, total, mapsDir, preview, remove, listMaps,
      editing, edit, onSaved,
      fmt, bytes,
      goto: setPage,
    };
  },
  template: `
    <div class="page">
      <div class="page-grid maps">
        <section class="card">
          <div class="card-head">
            <div class="head-text">
              <h3>地图库</h3>
              <p>共 {{ total }} 张地图，点击卡片载入控制台预览</p>
            </div>
            <div class="head-tools">
              <input class="search" v-model="keyword" placeholder="搜索地图" />
              <button class="btn ghost sm" @click="listMaps">刷新</button>
            </div>
          </div>

          <div class="map-grid" v-if="maps.length">
            <article v-for="item in maps" :key="item.name" class="map-item"
                     :class="{ active: item.active }" @click="preview(item.name)">
              <div class="map-item-icon"><Icon name="layers" :size="20" /></div>
              <div class="map-item-body">
                <div class="map-item-title">
                  {{ item.name }}
                  <span class="chip on" v-if="item.active">当前</span>
                  <span class="chip warn" v-if="!item.has_image">缺图片</span>
                </div>
                <div class="map-item-meta">
                  <span>{{ item.width }}×{{ item.height }}</span>
                  <span>{{ fmt(item.resolution, 3) }} m/px</span>
                  <span>{{ bytes(item.size) }}</span>
                </div>
                <div class="map-item-time">{{ item.time }}</div>
              </div>
              <div class="map-item-tools">
                <button class="icon-btn" title="编辑地图并另存"
                        :disabled="!item.has_image" @click.stop="edit(item)">
                  <Icon name="edit" :size="16" />
                </button>
                <button class="icon-btn danger" title="删除地图"
                        @click.stop="remove(item.name)">
                  <Icon name="trash" :size="16" />
                </button>
              </div>
            </article>
          </div>
          <div class="empty" v-else>
            <Icon name="layers" :size="26" />
            <strong>还没有保存的地图</strong>
            <span>在「建图」页完成建图后保存，地图会出现在这里</span>
          </div>
        </section>

        <div class="side-col">
          <section class="card map-card">
            <div class="card-head">
              <div class="head-text"><h3>预览</h3><p class="mono">{{ current }}</p></div>
              <button class="btn ghost sm" @click="goto('navigation')">去导航</button>
            </div>
            <div class="map-body short">
              <MapCanvas tool="pan" :show-route="false" />
            </div>
            <div class="legend">
              <span class="muted">选中后即作为导航地图，启动或重启「导航模式」时生效</span>
            </div>
          </section>

          <section class="card">
            <div class="card-head"><div class="head-text"><h3>地图目录</h3></div></div>
            <p class="para mono">{{ mapsDir }}</p>
            <p class="para muted">
              保存地图时会写入 yaml + pgm。删除地图不可恢复，请先确认没有导航任务在使用。
              建图有黑点或漏墙时，点卡片右侧的编辑按钮修补后另存为新图，不必重建。
            </p>
          </section>
        </div>
      </div>

      <MapEditor v-if="editing" :key="editing.name"
                 :name="editing.name" :info="editing"
                 @close="editing = null" @saved="onSaved" />
    </div>`,
};
