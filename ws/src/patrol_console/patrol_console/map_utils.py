"""地图读取：yaml + pgm -> PNG，以及像素/地图坐标换算。"""
import io
import os
import threading

import yaml
from PIL import Image


class MapManager:
    """线程安全的地图管理器（地图变化后可重新加载）。"""

    def __init__(self, yaml_path=None):
        self._lock = threading.Lock()
        self._meta = {}
        self._png = b''
        self._png_version = 0
        if yaml_path:
            self.load(yaml_path)

    @staticmethod
    def resolve(yaml_path):
        """校验 yaml 并返回 (yaml 绝对路径, yaml 内容, 图片绝对路径)。

        单独抽出来是为了能让「地图编辑」直接读取某张地图的原始图像，
        而不必先把它切换成当前导航地图。
        """
        yaml_path = os.path.abspath(os.path.expanduser(str(yaml_path)))
        if not os.path.exists(yaml_path):
            raise FileNotFoundError(f'地图 yaml 不存在：{yaml_path}')

        with open(yaml_path, 'r', encoding='utf-8') as fp:
            meta = yaml.safe_load(fp) or {}

        image_file = meta.get('image')
        if not image_file:
            raise ValueError(f'{yaml_path} 缺少 image 字段')
        image_path = str(image_file)
        if not os.path.isabs(image_path):
            image_path = os.path.join(os.path.dirname(yaml_path), image_file)
        if not os.path.exists(image_path):
            raise FileNotFoundError(f'地图图片不存在：{image_path}')
        return yaml_path, meta, image_path

    def load(self, yaml_path):
        yaml_path, meta, image_path = self.resolve(yaml_path)

        image = Image.open(image_path).convert('L')
        buffer = io.BytesIO()
        image.save(buffer, format='PNG', optimize=True)

        width, height = image.size
        new_meta = {
            'yaml_path': yaml_path,
            'image_name': str(meta.get('image', '')),
            'width': width,
            'height': height,
            'resolution': float(meta.get('resolution', 0.05)),
            'origin': [float(value) for value in meta.get('origin', [0.0, 0.0, 0.0])],
            'negate': int(meta.get('negate', 0)),
            'occupied_thresh': float(meta.get('occupied_thresh', 0.65)),
            'free_thresh': float(meta.get('free_thresh', 0.196)),
            'version': int(os.path.getmtime(image_path) * 1000),
        }
        for key in ('robot', 'world', 'mode'):
            if meta.get(key) is not None:
                new_meta[key] = str(meta.get(key))

        with self._lock:
            self._meta = new_meta
            self._png = buffer.getvalue()
            self._png_version += 1

    def clear(self):
        """卸载当前地图（删除地图文件后使用）。"""
        with self._lock:
            self._meta = {}
            self._png = b''
            self._png_version += 1

    def set_png(self, meta, png):
        """直接注入一张渲染好的地图（用于 /map 实时栅格）。"""
        with self._lock:
            self._png_version += 1
            new_meta = dict(meta)
            new_meta['version'] = self._png_version
            self._meta = new_meta
            self._png = png
            return dict(new_meta)

    def meta(self):
        with self._lock:
            return dict(self._meta)

    def png(self):
        with self._lock:
            return self._png, self._png_version

    def pixel_to_map(self, px, py):
        """图像像素（左上角为原点、y 向下）转 map 坐标。"""
        with self._lock:
            meta = dict(self._meta)
        if not meta:
            raise RuntimeError('地图尚未加载')
        resolution = meta['resolution']
        origin_x, origin_y = meta['origin'][0], meta['origin'][1]
        x = origin_x + float(px) * resolution
        y = origin_y + (meta['height'] - float(py)) * resolution
        return x, y

    def map_to_pixel(self, x, y):
        with self._lock:
            meta = dict(self._meta)
        if not meta:
            raise RuntimeError('地图尚未加载')
        resolution = meta['resolution']
        px = (float(x) - meta['origin'][0]) / resolution
        py = meta['height'] - (float(y) - meta['origin'][1]) / resolution
        return px, py
