"""应用层：把网关、路线、地图、巡检任务聚合成 HTTP 层能直接调用的接口。

HTTP 层只负责参数解析与 JSON 序列化，任何业务判断都留在这一层，
这样换前端、加接口都不会碰 ROS 代码。
"""
import base64
import io
import os
import time

import yaml

from .map_utils import MapManager
from .mapping3d import encode_cloud, read_ply, write_ply
from .runner import PatrolRunner
from .store import RouteStore

IMAGE_SUFFIXES = ('.jpg', '.jpeg', '.png')
MAP_SUFFIXES = ('.yaml', '.yml')
MAP_KEYS = ('yaml_path', 'image_name', 'width', 'height',
            'resolution', 'origin', 'version')

APP_VERSION = '1.0.0'


class ConsoleApp:
    def __init__(self, gateway, web_dir, routes_dir,
                 builtin_points_file='', images_dir='~/bot/patrol_images',
                 map_yaml='', maps_dir='~/bot/maps',
                 maps3d_dir='~/bot/maps3d'):
        self.gateway = gateway
        self.web_dir = os.path.abspath(os.path.expanduser(web_dir))
        self.images_dir = os.path.abspath(os.path.expanduser(images_dir))
        self.maps_dir = os.path.abspath(os.path.expanduser(maps_dir))
        self.maps3d_dir = os.path.abspath(os.path.expanduser(maps3d_dir))
        os.makedirs(self.images_dir, exist_ok=True)
        os.makedirs(self.maps_dir, exist_ok=True)
        os.makedirs(self.maps3d_dir, exist_ok=True)

        self.store = RouteStore(routes_dir, builtin_points_file)
        self.map = MapManager()
        self.map_error = ''
        self.running = True
        self.started_at = time.time()
        self._grid_seq = -1
        self._costmap_cache = None

        if map_yaml:
            try:
                self.map.load(map_yaml)
                gateway.set_navigation_map(map_yaml)
            except Exception as exc:  # noqa: BLE001
                self.map_error = str(exc)
                gateway.get_logger().warn(f'地图加载失败：{exc}')

        self.runner = PatrolRunner(gateway, self.store, self.images_dir)
        gateway.get_logger().info(
            f'控制台资源目录：{self.web_dir}；地图：{map_yaml or "未加载"}；'
            f'路线目录：{self.store.routes_dir}')

    # ==================== 状态 ====================
    def status(self):
        return {
            'stamp': round(time.time(), 3),
            'uptime': round(time.time() - self.started_at, 1),
            'map': self.map_meta(),
            'robot': self.gateway.status(),
            'patrol': self.runner.status(),
            'image_count': self._count_images(),
            'routes': len(self.store.list_routes()),
            'map_error': self.map_error,
        }

    def map_meta(self):
        meta = self.map.meta()
        payload = {'loaded': bool(meta), 'error': self.map_error}
        for key in MAP_KEYS:
            if key in meta:
                payload[key] = meta[key]
        if meta:
            # 方便前端直接按分辨率换算像素坐标
            payload['origin_x'] = meta['origin'][0]
            payload['origin_y'] = meta['origin'][1]
        return payload

    def reload_map(self, yaml_path):
        try:
            self.map.load(yaml_path)
            self.map_error = ''
            return True
        except Exception as exc:  # noqa: BLE001
            self.map_error = str(exc)
            self.gateway.get_logger().error(f'重新加载地图失败：{exc}')
            return False

    # ==================== 实时地图 ====================
    @staticmethod
    def _grid_png(grid):
        """把 OccupancyGrid 转成 PNG；未知区域灰、空闲白、占用黑。"""
        try:
            import numpy as np
            from PIL import Image
        except ImportError as exc:  # noqa: BLE001
            raise ValueError(f'实时地图需要 numpy 与 Pillow：{exc}') from exc

        width = int(grid['width'])
        height = int(grid['height'])
        if width <= 0 or height <= 0:
            return None
        raw = np.frombuffer(grid['data'], dtype=np.int8)
        if raw.size != width * height:
            raw = np.frombuffer(grid['data'], dtype=np.uint8).astype(np.int16)
        cells = raw.astype(np.int16).reshape(height, width)[::-1]
        image = np.full((height, width), 205, dtype=np.uint8)
        image[cells == 0] = 254
        image[cells >= 50] = 0
        buffer = io.BytesIO()
        Image.fromarray(image, mode='L').save(buffer, format='PNG')
        return buffer.getvalue()

    def live_map(self):
        """用 /map 话题的最新栅格刷新预览图，返回 None 表示暂无数据。"""
        # 3 秒没有新栅格就当作"slam 已停"：slam_toolbox 的刷新间隔是 1 秒，
        # 超时还在返回上一帧，界面就会把旧图当成新一局的实时图。
        grid = self.gateway.map_grid(max_age=3.0)
        if not grid:
            meta = self.map.meta()
            if str(meta.get('yaml_path', '')).startswith('<live:'):
                self.map.clear()
                self._grid_seq = -1
                self.map_error = '实时地图已停止发布（slam_toolbox 未运行）'
            return None
        if grid['seq'] == self._grid_seq:
            return self.map_meta()
        png = self._grid_png(grid)
        if png is None:
            return None
        meta = {
            'yaml_path': f"<live:{self.gateway.map_topic}>",
            'image_name': 'live',
            'width': grid['width'],
            'height': grid['height'],
            'resolution': grid['resolution'],
            'origin': list(grid['origin']),
        }
        self.map.set_png(meta, png)
        self._grid_seq = grid['seq']
        self.map_error = ''
        return self.map_meta()

    # ==================== 代价地图叠加层 ====================
    def costmap_png(self):
        """把全局代价地图画成与当前地图同尺寸的透明 PNG，前端直接叠上去。

        代价地图是 Nav2 自己的一小块栅格（分辨率/原点都可能和静态地图不同），
        这里按世界坐标把它重采样到静态地图的像素网格，画布就不用再做坐标换算。
        """
        grid = self.gateway.costmap_grid(max_age=5.0)
        meta = self.map.meta()
        if grid is None or not meta:
            return None
        key = (grid['seq'], meta['width'], meta['height'],
               round(float(meta['resolution']), 4))
        cache = self._costmap_cache
        if cache is not None and cache[0] == key:
            return cache[1]
        png = self._costmap_overlay_png(grid, meta)
        if png is None:
            return None
        self._costmap_cache = (key, png)
        return png

    @staticmethod
    def _costmap_overlay_png(grid, meta):
        """cost>0 的格子按代价着色：致命障碍红、膨胀层黄，其余透明。"""
        try:
            import numpy as np
            from PIL import Image
        except ImportError:  # noqa: BLE001
            return None

        width = int(grid['width'])
        height = int(grid['height'])
        data = np.frombuffer(grid['data'], dtype=np.uint8)
        if width <= 0 or height <= 0 or data.size != width * height:
            return None
        costs = data.reshape(height, width)

        map_w = int(meta['width'])
        map_h = int(meta['height'])
        map_res = float(meta['resolution'])
        map_x = float(meta['origin'][0])
        map_y = float(meta['origin'][1])
        res = float(grid['resolution'])
        grid_x = float(grid['origin'][0])
        grid_y = float(grid['origin'][1])

        # 每个代价栅格中心的列/行（代价地图行序是自下而上，地图像素是自上而下）
        xs = ((grid_x + (np.arange(width) + 0.5) * res - map_x) / map_res
              ).astype(np.int32)
        ys = ((grid_y + (np.arange(height) + 0.5) * res - map_y) / map_res
              ).astype(np.int32)
        cols = xs
        rows = map_h - 1 - ys
        cols_ok = (cols >= 0) & (cols < map_w)
        rows_ok = (rows >= 0) & (rows < map_h)

        rr, cc = np.meshgrid(rows, cols, indexing='ij')
        mask = rows_ok[:, None] & cols_ok[None, :]
        target = (rr[mask] * map_w + cc[mask]).astype(np.int64)
        costs_hit = costs[mask]

        rgba = np.zeros((map_h * map_w, 4), dtype=np.uint8)
        # 255 是 Nav2 的未知格，不能当成致命障碍涂红
        lethal = (costs_hit >= 99) & (costs_hit < 255)
        if lethal.any():
            rgba[target[lethal]] = (255, 60, 60, 205)
        inflate = (costs_hit >= 1) & (costs_hit <= 98)
        if inflate.any():
            cells = target[inflate]
            ratio = costs_hit[inflate].astype(np.float32) / 98.0
            rgba[cells, 0] = 255
            rgba[cells, 1] = (170 + 60 * (1.0 - ratio)).astype(np.uint8)
            rgba[cells, 2] = 60
            rgba[cells, 3] = (25 + 150 * ratio).astype(np.uint8)

        image = rgba.reshape(map_h, map_w, 4)
        buffer = io.BytesIO()
        Image.fromarray(image, mode='RGBA').save(buffer, format='PNG')
        return buffer.getvalue()

    def reset_live_map(self, reason=''):
        """清空实时建图缓存与画布，强制下一局从空图开始。"""
        self.gateway.clear_map_cache()
        self._grid_seq = -1
        meta = self.map.meta()
        if str(meta.get('yaml_path', '')).startswith('<live:'):
            self.map.clear()
            self.map_error = reason

    # ==================== 模式 / 仿真（顺带清理地图缓存） ====================
    def start_mode(self, mode):
        if mode == 'mapping':
            self.reset_live_map()
        return self.gateway.start_mode(mode)

    def stop_mode(self):
        was_mapping = self.gateway.status().get('mode') == 'mapping'
        result = self.gateway.stop_mode()
        if was_mapping:
            self.reset_live_map()
        return result

    def list_worlds(self):
        return self.gateway.list_worlds()

    def start_simulation(self, gui=True, world=''):
        return self.gateway.start_simulation(gui=gui, world=world)

    def reset_to_home(self):
        return self.gateway.reset_to_home()

    def restart_mapping(self):
        ok, message = self.gateway.restart_mapping()
        if ok:
            # 新一局从空图开始，页面上那张已经画花的地图必须一起丢掉
            self.reset_live_map()
        return ok, message

    def stop_simulation(self):
        was_mapping = self.gateway.status().get('mode') == 'mapping'
        ok, message = self.gateway.stop_simulation()
        if ok and was_mapping:
            # 机器人已经没了，继续"建图"只会把旧图当成新图，直接一并停掉
            self.gateway.stop_mode()
            self.reset_live_map()
            message = f'{message}；建图模式已一并停止，重新建图请点「开始建图」'
        return ok, message

    # ==================== 地图库 ====================
    def _map_path(self, name):
        """把地图名/文件名解析成 maps_dir 下的 yaml，禁止路径穿越。"""
        name = os.path.basename(str(name or '').strip())
        if not name or name.startswith('.'):
            raise ValueError('非法的地图名')
        if not name.lower().endswith(MAP_SUFFIXES):
            name = f'{name}.yaml'
        path = os.path.join(self.maps_dir, name)
        if not os.path.isfile(path):
            raise FileNotFoundError(f'地图不存在：{name}')
        return path

    def _map_summary(self, name):
        path = os.path.join(self.maps_dir, name)
        meta = {}
        try:
            with open(path, 'r', encoding='utf-8') as fp:
                meta = yaml.safe_load(fp) or {}
        except Exception:  # noqa: BLE001
            meta = {}
        image = str(meta.get('image', ''))
        image_path = ''
        if image:
            image_path = image if os.path.isabs(image) else os.path.join(
                self.maps_dir, image)
        width = height = 0
        has_image = bool(image_path and os.path.isfile(image_path))
        if has_image:
            try:
                from PIL import Image
                with Image.open(image_path) as img:
                    width, height = img.size
            except Exception:  # noqa: BLE001
                has_image = False
        stat = os.stat(path)
        return {
            'name': os.path.splitext(name)[0],
            'file': name,
            'resolution': float(meta.get('resolution', 0.0)),
            'width': width,
            'height': height,
            'image': os.path.basename(image),
            'has_image': has_image,
            'size': stat.st_size,
            'mtime': int(stat.st_mtime),
            'time': time.strftime('%Y-%m-%d %H:%M', time.localtime(stat.st_mtime)),
        }

    def list_maps(self):
        try:
            names = sorted(os.listdir(self.maps_dir))
        except OSError:
            return []
        current = self.map.meta().get('yaml_path', '')
        items = []
        for name in names:
            if not name.lower().endswith(MAP_SUFFIXES) or name.startswith('.'):
                continue
            try:
                item = self._map_summary(name)
            except OSError:
                continue
            item['active'] = os.path.join(
                self.maps_dir, name) == os.path.abspath(current or '')
            items.append(item)
        items.sort(key=lambda item: item['mtime'], reverse=True)
        return items

    def load_map(self, name):
        path = self._map_path(name)
        if not self.reload_map(path):
            raise ValueError(f'地图加载失败：{self.map_error}')
        # 选中地图后，导航模式启动时就用这张图
        self.gateway.set_navigation_map(path)
        return self.map_meta()

    def refresh_map(self):
        path = self.map.meta().get('yaml_path')
        if not path:
            raise ValueError('当前没有已加载的地图')
        if not self.reload_map(path):
            raise ValueError(f'地图刷新失败：{self.map_error}')
        return self.map_meta()

    # ---------- 地图编辑（擦黑点/补墙）与另存 ----------
    def map_image_png(self, name):
        """按名字读取一张地图的原始灰度图（PNG），供编辑器加载。

        与 /api/v1/map/image 不同，这里不改变“当前地图”，可以随便看任意一张。
        """
        path = self._map_path(name)
        _, _, image_path = MapManager.resolve(path)
        from PIL import Image
        image = Image.open(image_path).convert('L')
        buffer = io.BytesIO()
        image.save(buffer, format='PNG', optimize=True)
        return buffer.getvalue()

    @staticmethod
    def _quantize_map_image(image):
        """把任意灰度图量化成 ROS 地图的三档：0 障碍 / 205 未知 / 254 自由。

        编辑时画笔边缘会被浏览器画出一圈抗锯齿的过渡灰，直接存进 pgm 会被
        map_server 按 free_thresh 判成奇怪的中间态，所以统一就近归到这三档。
        """
        lut = [0 if value < 102 else (205 if value < 230 else 254)
               for value in range(256)]
        return image.point(lut).convert('L')

    def save_map_copy(self, source, name, png_data=None):
        """把一张地图（含手工修补后的图像）另存为新地图，原图保持不变。

        png_data 为空时就是单纯复制一份；带上编辑器的 data URL 时，用编辑器
        画布里的像素覆盖图像内容，但分辨率/原点沿用源地图，保证坐标不变。
        """
        src = self._map_path(source)
        _, meta, image_path = MapManager.resolve(src)
        safe = ''.join(
            char for char in str(name) if char.isalnum() or char in '-_')
        if not safe:
            raise ValueError('地图名不能为空')
        base = os.path.join(self.maps_dir, safe)
        yaml_path = base + '.yaml'
        pgm_path = base + '.pgm'
        if os.path.exists(yaml_path) or os.path.exists(pgm_path):
            raise FileExistsError(f'地图已存在：{safe}，换一个名字再保存')

        from PIL import Image
        if png_data:
            raw = str(png_data)
            if ',' in raw:
                raw = raw.split(',', 1)[1]
            try:
                image = Image.open(
                    io.BytesIO(base64.b64decode(raw))).convert('L')
            except Exception as exc:  # noqa: BLE001
                raise ValueError(f'编辑后的图像无法解析：{exc}') from exc
        else:
            image = Image.open(image_path).convert('L')
        image = self._quantize_map_image(image)

        width, height = image.size
        with open(pgm_path, 'wb') as fp:
            fp.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
            fp.write(image.tobytes())

        new_meta = {
            'image': f'{safe}.pgm',
            'mode': str(meta.get('mode', 'trinary')),
            'resolution': float(meta.get('resolution', 0.05)),
            'origin': [
                float(value) for value in meta.get('origin', [0.0, 0.0, 0.0])],
            'negate': int(meta.get('negate', 0)),
            'occupied_thresh': float(meta.get('occupied_thresh', 0.65)),
            'free_thresh': float(meta.get('free_thresh', 0.25)),
        }
        with open(yaml_path, 'w', encoding='utf-8') as fp:
            fp.write(f'# 由 {os.path.basename(src)} 编辑另存\n')
            yaml.safe_dump(new_meta, fp, sort_keys=False, allow_unicode=True)

        self.gateway.get_logger().info(f'地图已另存：{yaml_path}')
        summary = self._map_summary(f'{safe}.yaml')
        summary['source'] = os.path.splitext(os.path.basename(src))[0]
        return summary

    def delete_map(self, name):
        path = self._map_path(name)
        active = os.path.abspath(
            self.map.meta().get('yaml_path', '') or '') == os.path.abspath(path)
        removed = []
        try:
            with open(path, 'r', encoding='utf-8') as fp:
                meta = yaml.safe_load(fp) or {}
        except Exception:  # noqa: BLE001
            meta = {}
        targets = [path]
        image = str(meta.get('image', '') or '')
        if image:
            image_path = image if os.path.isabs(image) else os.path.join(
                self.maps_dir, image)
            image_path = os.path.abspath(image_path)
            if os.path.dirname(image_path) == self.maps_dir:
                targets.append(image_path)
        for target in targets:
            if os.path.isfile(target):
                os.remove(target)
                removed.append(os.path.basename(target))
        if active:
            self.map.clear()
            self.map_error = '当前地图已删除'
            if os.path.abspath(
                    getattr(self.gateway, 'nav_map', '') or '') == \
                    os.path.abspath(path):
                self.gateway.set_navigation_map('')
        return removed

    # ==================== 3D 建图 ====================
    def map3d_info(self):
        return self.gateway.cloud.info()

    def map3d_cloud(self, max_points=120000):
        """当前点云的二进制快照；空图也返回合法的 0 点数据。"""
        limit = max(1000, min(int(max_points), 400000))
        xyz, colors = self.gateway.cloud.snapshot(limit)
        return (encode_cloud(xyz, colors, self.gateway.cloud.voxels.voxel),
                self.gateway.cloud.version)

    def map3d_frame(self, max_points=100000):
        """建图实时帧（P3DF）：点云 + 当前扫描 + 轨迹，一次取回。"""
        limit = max(1000, min(int(max_points), 400000))
        return self.gateway.cloud.frame_bytes(limit)

    def reset_map3d(self):
        self.gateway.cloud.reset()
        self.gateway.get_logger().info('3D 点云已清空')
        return True, '3D 点云已清空'

    def _map3d_path(self, name):
        """把名字解析成 maps3d_dir 下的 ply，禁止路径穿越。"""
        name = os.path.basename(str(name or '').strip())
        if not name or name.startswith('.'):
            raise ValueError('非法的 3D 地图名')
        if not name.lower().endswith('.ply'):
            name = f'{name}.ply'
        return os.path.join(self.maps3d_dir, name)

    @staticmethod
    def _ply_point_count(path):
        """只读文件头拿点数，不必把几 MB 的点云整个载入。"""
        try:
            with open(path, 'rb') as fp:
                head = fp.read(2048).decode('ascii', errors='replace')
            for line in head.splitlines():
                if line.startswith('element vertex'):
                    return int(line.split()[-1])
        except (OSError, ValueError, IndexError):
            return 0
        return 0

    def _map3d_summary(self, path):
        stat = os.stat(path)
        return {
            'name': os.path.splitext(os.path.basename(path))[0],
            'file': os.path.basename(path),
            'points': self._ply_point_count(path),
            'size': stat.st_size,
            'mtime': int(stat.st_mtime),
            'time': time.strftime('%Y-%m-%d %H:%M', time.localtime(stat.st_mtime)),
        }

    def list_maps3d(self):
        try:
            names = sorted(os.listdir(self.maps3d_dir))
        except OSError:
            return []
        items = []
        for name in names:
            path = os.path.join(self.maps3d_dir, name)
            if (not name.lower().endswith('.ply') or name.startswith('.')
                    or not os.path.isfile(path)):
                continue
            try:
                items.append(self._map3d_summary(path))
            except OSError:
                continue
        items.sort(key=lambda item: item['mtime'], reverse=True)
        return items

    def save_map3d(self, name):
        xyz, colors = self.gateway.cloud.snapshot()
        if xyz.shape[0] == 0:
            raise ValueError('当前没有 3D 点云：先启动仿真与建图，让机器人走一圈')
        raw_name = str(name or '').strip()
        safe = ''.join(char for char in raw_name if char.isalnum() or char in '-_')
        if raw_name and not safe:
            raise ValueError('3D 地图名只能是字母、数字、下划线与短横线')
        safe = safe or time.strftime('map3d_%Y%m%d_%H%M%S')
        path = self._map3d_path(safe)
        if os.path.exists(path):
            raise FileExistsError(f'3D 地图已存在：{safe}，换一个名字再保存')
        profile = self.gateway.profile
        write_ply(
            path, xyz, colors,
            comments=('patrol_console 3d map',
                      f'robot {profile.id or self.gateway.robot_id}',
                      f'voxel {self.gateway.cloud.voxels.voxel}',
                      f'saved {time.strftime("%Y-%m-%d %H:%M:%S")}'))
        self.gateway.get_logger().info(f'3D 地图已保存：{path}')
        return self._map3d_summary(path)

    def load_map3d(self, name):
        path = self._map3d_path(name)
        if not os.path.isfile(path):
            raise FileNotFoundError(f'3D 地图不存在：{name}')
        xyz, colors, _ = read_ply(path)
        return encode_cloud(xyz, colors, self.gateway.cloud.voxels.voxel), \
            os.path.getmtime(path)

    def map3d_file(self, name):
        path = self._map3d_path(name)
        if not os.path.isfile(path):
            raise FileNotFoundError(f'3D 地图不存在：{name}')
        return path

    def delete_map3d(self, name):
        path = self._map3d_path(name)
        if not os.path.isfile(path):
            raise FileNotFoundError(f'3D 地图不存在：{name}')
        os.remove(path)
        self.gateway.get_logger().info(f'3D 地图已删除：{path}')
        return os.path.basename(path)

    # ==================== 监控 / 设置 ====================
    @staticmethod
    def _system_snapshot():
        info = {
            'load': [round(value, 2) for value in os.getloadavg()],
            'mem_total': 0,
            'mem_used': 0,
            'uptime': 0,
        }
        try:
            with open('/proc/meminfo', 'r', encoding='utf-8') as fp:
                values = {}
                for line in fp:
                    key, _, rest = line.partition(':')
                    values[key] = int(rest.strip().split()[0])
            total = values.get('MemTotal', 0)
            available = values.get('MemAvailable', 0)
            info['mem_total'] = round(total / 1024 / 1024, 1)
            info['mem_used'] = round((total - available) / 1024 / 1024, 1)
        except (OSError, ValueError, IndexError):
            pass
        try:
            with open('/proc/uptime', 'r', encoding='utf-8') as fp:
                info['uptime'] = round(float(fp.read().split()[0]), 0)
        except (OSError, ValueError, IndexError):
            pass
        return info

    def monitor(self, log_name=''):
        return {
            'processes': self.gateway.process_snapshot(),
            'topics': self.gateway.topic_snapshot(),
            'nodes': self.gateway.node_snapshot(),
            'logs': self.gateway.log_tail(log_name, lines=160),
            'system': self._system_snapshot(),
            'console_uptime': round(time.time() - self.started_at, 1),
            'nav': self.gateway.nav_snapshot(),
        }

    def settings(self):
        return {
            'version': APP_VERSION,
            'params': self.gateway.param_snapshot(),
            'dirs': {
                'web': self.web_dir,
                'maps': self.maps_dir,
                'routes': self.store.routes_dir,
                'images': self.images_dir,
                'maps3d': self.maps3d_dir,
            },
            'counts': {
                'maps': len(self.list_maps()),
                'maps3d': len(self.list_maps3d()),
                'routes': len(self.store.list_routes()),
                'images': self._count_images(),
            },
            'planner': self.gateway.planner_snapshot(),
            'on_failure_choices': [
                {'id': 'stop', 'name': '停止任务'},
                {'id': 'skip', 'name': '跳过该点'},
            ],
        }

    def estop(self):
        stopped = False
        if self.runner.status()['running']:
            stopped = self.runner.stop()[0]
        ok, message = self.gateway.estop()
        return ok, f'{message}（巡检任务：{"已停止" if stopped else "未运行"}）'

    # ==================== 路线 ====================
    def list_routes(self):
        return self.store.list_routes()

    def get_route(self, name):
        data = self.store.load(name)
        points = data['patrol_points']
        return {
            'name': name,
            'loop': data['loop'],
            'wait_time': data['wait_time'],
            'on_failure': data.get('on_failure', 'stop'),
            'total': len(points),
            'patrol_points': points,
        }

    def create_route(self, name, loop=False, wait_time=2.0,
                     on_failure='stop'):
        return self.store.create(name, loop=loop, wait_time=wait_time,
                                 on_failure=on_failure)

    def delete_route(self, name):
        """删除路线；正在跑这条路线时先拒绝，避免任务读到半截数据。"""
        status = self.runner.status()
        if status.get('running') and status.get('route') == str(name):
            raise ValueError(f'巡检任务正在使用路线 {name}，请先停止任务再删除')
        return self.store.delete(name)

    def add_point(self, name, x, y, yaw, speech=None, point_name=None):
        return self.store.add_point(
            name, x, y, yaw, speech, point_name=point_name)

    def update_point(self, name, index, fields):
        return self.store.update_point(name, index, fields)

    # ==================== 图片 ====================
    def _iter_images(self):
        try:
            names = os.listdir(self.images_dir)
        except OSError:
            return []
        items = []
        for name in names:
            if not name.lower().endswith(IMAGE_SUFFIXES):
                continue
            path = os.path.join(self.images_dir, name)
            try:
                stat = os.stat(path)
            except OSError:
                continue
            items.append((stat.st_mtime, name, stat.st_size))
        items.sort(reverse=True)
        return items

    def _count_images(self):
        return len(self._iter_images())

    def list_images(self, limit=60):
        images = []
        for mtime, name, size in self._iter_images()[:max(1, int(limit))]:
            images.append({
                'name': name,
                'size': size,
                'mtime': int(mtime),
                'time': time.strftime('%H:%M:%S', time.localtime(mtime)),
                'url': f'/api/v1/images/{name}',
            })
        return images

    def image_path(self, name):
        """只允许取 images_dir 下的文件名，防止路径穿越。"""
        name = os.path.basename(str(name or ''))
        if not name or name.startswith('.'):
            return None
        path = os.path.join(self.images_dir, name)
        return path if os.path.isfile(path) else None

    def delete_image(self, name):
        """删除一张现场照片（只允许 images_dir 下的文件名）。"""
        path = self.image_path(name)
        if path is None:
            raise FileNotFoundError(f'图片不存在：{name}')
        os.remove(path)
        self.gateway.get_logger().info(f'图片已删除：{path}')
        return os.path.basename(path)

    # ==================== 生命周期 ====================
    def shutdown(self):
        self.running = False
        if self.runner.status()['running']:
            self.runner.stop()
        # 控制台自己拉起的仿真/导航进程一并回收，避免孤儿进程
        for stop in (self.gateway.stop_simulation, self.gateway.stop_mode):
            try:
                stop()
            except Exception as exc:  # noqa: BLE001
                self.gateway.get_logger().warn(f'退出清理失败：{exc}')
