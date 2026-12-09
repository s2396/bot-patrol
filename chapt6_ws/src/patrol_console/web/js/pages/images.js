/* 巡检图像：全部现场照片与灯箱预览 */
const { ref, computed, onMounted, onUnmounted } = Vue;

import { state, refreshImages, deleteImage } from '../store.js';
import { bytes } from '../format.js';

export default {
  name: 'ImagesPage',
  setup() {
    const keyword = ref('');
    const active = ref(null);
    let timer = null;

    const list = computed(() => {
      const word = keyword.value.trim().toLowerCase();
      const items = state.images || [];
      if (!word) return items;
      return items.filter((item) => item.name.toLowerCase().includes(word));
    });

    function close() {
      active.value = null;
    }

    async function load() {
      await refreshImages(120);
    }

    async function remove(item) {
      if (!item) return;
      if (!window.confirm(`删除这张图片？\n${item.name}\n删除后不可恢复`)) return;
      const result = await deleteImage(item.name);
      if (result && active.value && active.value.name === item.name) {
        active.value = null;
      }
    }

    onMounted(() => {
      load();
      timer = setInterval(load, 10000);
    });
    onUnmounted(() => {
      if (timer) clearInterval(timer);
    });

    return { state, keyword, active, list, bytes, close, load, remove };
  },
  template: `
    <div class="page">
      <section class="card">
        <div class="card-head">
          <div class="head-text">
            <h3>巡检图像</h3>
            <p>共 {{ list.length }} 张，巡检到达点位后自动留存</p>
          </div>
          <div class="head-tools">
            <input class="search" v-model="keyword" placeholder="按文件名搜索" />
            <button class="btn ghost sm" @click="load">刷新</button>
          </div>
        </div>

        <div class="gallery-grid" v-if="list.length">
          <div class="shot" v-for="item in list" :key="item.name"
               @click="active = item" :title="item.name">
            <img :src="item.url" :alt="item.name" loading="lazy" />
            <button class="shot-del" title="删除这张图片" @click.stop="remove(item)">
              <Icon name="trash" :size="14" />
            </button>
            <span class="shot-meta">
              <span class="shot-time">{{ item.time }}</span>
              <span class="shot-size">{{ bytes(item.size) }}</span>
            </span>
          </div>
        </div>
        <div class="empty" v-else>
          <Icon name="image" :size="26" />
          <strong>还没有巡检图像</strong>
          <span>执行一次巡检任务，到达点位时会自动拍照</span>
        </div>
      </section>

      <div class="modal-mask" v-if="active" @click.self="close">
        <div class="modal lightbox">
          <div class="card-head">
            <div class="head-text"><h3>{{ active.name }}</h3><p>{{ active.time }}</p></div>
            <button class="icon-btn" @click="close"><Icon name="x" :size="16" /></button>
          </div>
          <img :src="active.url" :alt="active.name" />
          <div class="modal-actions">
            <button class="btn danger-ghost" @click="remove(active)">删除</button>
            <a class="btn ghost" :href="active.url" target="_blank">新窗口打开</a>
            <button class="btn primary" @click="close">关闭</button>
          </div>
        </div>
      </div>
    </div>`,
};
