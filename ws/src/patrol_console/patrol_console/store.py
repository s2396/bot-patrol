"""巡检路线 YAML 的读写。

Web 控制台是路线的唯一写者，格式与 patrol_missions/config/patrol_points.yaml 完全一致：
    loop: false
    wait_time: 2.0
    patrol_points:
      - name: P1
        x: 0.0
        y: 0.0
        yaw: 0.0
        speech: "已到达P1，巡检正常"
"""
import os
import re
import shutil
import threading

import yaml

HEADER = (
    '# 巡检路线配置（patrol_console 写入）\n'
    '# 坐标系 map，单位：米 / 弧度\n'
)

DEFAULT_WAIT_TIME = 2.0
# 单点导航失败（重试后仍失败）时的处理：skip 跳过该点 / stop 停止任务
DEFAULT_ON_FAILURE = 'stop'
ON_FAILURE_CHOICES = ('skip', 'stop')


class RouteStore:
    def __init__(self, routes_dir, builtin_file=''):
        self._lock = threading.Lock()
        self.routes_dir = os.path.abspath(os.path.expanduser(routes_dir))
        self.builtin_file = os.path.abspath(os.path.expanduser(builtin_file)) \
            if builtin_file else ''
        os.makedirs(self.routes_dir, exist_ok=True)

    # ==================== 路径 ====================
    @staticmethod
    def _validate(name):
        name = (name or '').strip()
        if not name or os.path.basename(name) != name or name.startswith('.'):
            raise ValueError('非法的路线名')
        if not re.match(r'^[\w\-\u4e00-\u9fa5]+$', name):
            raise ValueError('路线名只能包含字母、数字、下划线、短横线或汉字')
        return name

    def _path(self, name):
        return os.path.join(self.routes_dir, f'{self._validate(name)}.yaml')

    def _builtin_name(self):
        if not self.builtin_file:
            return ''
        return os.path.splitext(os.path.basename(self.builtin_file))[0]

    def _path_for_write(self, name):
        """返回可写路径：内置路线首次写入时复制到 routes_dir。"""
        path = self._path(name)
        if os.path.exists(path):
            return path
        if self.builtin_file and name == self._builtin_name() \
                and os.path.exists(self.builtin_file):
            shutil.copyfile(self.builtin_file, path)
            return path
        self._write_file(path, self._default_data())
        return path

    # ==================== 读写 ====================
    @staticmethod
    def _default_data():
        return {'loop': False, 'wait_time': DEFAULT_WAIT_TIME,
                'on_failure': DEFAULT_ON_FAILURE, 'patrol_points': []}

    def _read_file(self, path):
        data = {}
        if os.path.exists(path):
            with open(path, 'r', encoding='utf-8') as fp:
                data = yaml.safe_load(fp) or {}
        if not isinstance(data.get('patrol_points', []), list):
            raise ValueError(f'{path} 中的 patrol_points 不是列表')
        on_failure = str(data.get('on_failure', DEFAULT_ON_FAILURE) or '').lower()
        if on_failure not in ON_FAILURE_CHOICES:
            on_failure = DEFAULT_ON_FAILURE
        ordered = {
            'loop': bool(data.get('loop', False)),
            'wait_time': float(data.get('wait_time', DEFAULT_WAIT_TIME)),
            'on_failure': on_failure,
            'patrol_points': data.get('patrol_points') or [],
        }
        for key, value in data.items():
            if key not in ordered:
                ordered[key] = value
        return ordered

    def _write_file(self, path, data):
        directory = os.path.dirname(path)
        if directory:
            os.makedirs(directory, exist_ok=True)
        text = yaml.safe_dump(
            data, allow_unicode=True, sort_keys=False, default_flow_style=False)
        tmp_path = f'{path}.tmp'
        with open(tmp_path, 'w', encoding='utf-8') as fp:
            fp.write(HEADER + text)
        os.replace(tmp_path, path)

    @staticmethod
    def _next_index(points):
        max_index = 0
        for index, point in enumerate(points, start=1):
            match = re.match(r'^P(\d+)$', str(point.get('name', '')))
            max_index = max(max_index, int(match.group(1)) if match else index)
        return max_index + 1

    # ==================== 对外接口 ====================
    def list_routes(self):
        with self._lock:
            routes = []
            builtin_name = self._builtin_name()
            seen = set()
            for filename in sorted(os.listdir(self.routes_dir)):
                if not filename.endswith('.yaml'):
                    continue
                name = filename[:-5]
                path = os.path.join(self.routes_dir, filename)
                try:
                    data = self._read_file(path)
                except Exception:  # noqa: BLE001
                    continue
                routes.append({
                    'name': name,
                    'points': len(data['patrol_points']),
                    'loop': data['loop'],
                    'wait_time': data['wait_time'],
                    'builtin': False,
                    'mtime': int(os.path.getmtime(path)),
                })
                seen.add(name)

            if builtin_name and builtin_name not in seen \
                    and os.path.exists(self.builtin_file):
                try:
                    data = self._read_file(self.builtin_file)
                except Exception:  # noqa: BLE001
                    data = self._default_data()
                routes.insert(0, {
                    'name': builtin_name,
                    'points': len(data['patrol_points']),
                    'loop': data['loop'],
                    'wait_time': data['wait_time'],
                    'builtin': True,
                    'mtime': int(os.path.getmtime(self.builtin_file)),
                })
            return routes

    def load(self, name):
        with self._lock:
            path = self._path(name)
            if not os.path.exists(path):
                if name == self._builtin_name() and os.path.exists(self.builtin_file):
                    path = self.builtin_file
                else:
                    raise FileNotFoundError(f'路线不存在：{name}')
            return self._read_file(path)

    def create(self, name, loop=False, wait_time=DEFAULT_WAIT_TIME,
               on_failure=DEFAULT_ON_FAILURE):
        with self._lock:
            path = self._path(name)
            if os.path.exists(path):
                raise FileExistsError(f'路线已存在：{name}')
            if on_failure not in ON_FAILURE_CHOICES:
                on_failure = DEFAULT_ON_FAILURE
            data = {'loop': bool(loop), 'wait_time': float(wait_time),
                    'on_failure': on_failure, 'patrol_points': []}
            self._write_file(path, data)
            return data

    def delete(self, name):
        """删除整条路线文件。内置路线来自软件包目录，不允许在这里删。"""
        with self._lock:
            name = self._validate(name)
            if name == self._builtin_name():
                raise ValueError(f'内置路线 {name} 不可删除，请新建自己的路线')
            path = self._path(name)
            if not os.path.exists(path):
                raise FileNotFoundError(f'路线不存在：{name}')
            os.remove(path)
            return name

    def add_point(self, name, x, y, yaw, speech=None, point_name=None):
        with self._lock:
            path = self._path_for_write(name)
            data = self._read_file(path)
            points = data['patrol_points']
            index = self._next_index(points)
            display_name = str(point_name or '').strip() or f'P{index}'
            point = {
                'name': display_name,
                'x': round(float(x), 2),
                'y': round(float(y), 2),
                'yaw': round(float(yaw), 2),
                'speech': speech or f'已到达{display_name}，巡检正常',
            }
            points.append(point)
            self._write_file(path, data)
            return point

    def delete_point(self, name, index):
        """index 从 1 开始（与页面显示一致）。"""
        with self._lock:
            path = self._path(name)
            if not os.path.exists(path):
                raise FileNotFoundError(f'路线不存在：{name}')
            data = self._read_file(path)
            points = data['patrol_points']
            index = int(index)
            if index < 1 or index > len(points):
                raise IndexError(f'点位序号越界：{index}')
            removed = points.pop(index - 1)
            self._write_file(path, data)
            return removed

    def update_point(self, name, index, fields):
        """修改单个点位（坐标、朝向、名称、语音播报）。index 从 1 开始。"""
        with self._lock:
            path = self._path_for_write(name)
            data = self._read_file(path)
            points = data['patrol_points']
            index = int(index)
            if index < 1 or index > len(points):
                raise IndexError(f'点位序号越界：{index}')
            point = dict(points[index - 1])
            if fields.get('name') not in (None, ''):
                point['name'] = str(fields['name']).strip()
            for key in ('x', 'y', 'yaw'):
                if fields.get(key) is not None:
                    point[key] = round(float(fields[key]), 2)
            if fields.get('speech') is not None:
                point['speech'] = str(fields['speech']).strip()
            points[index - 1] = point
            self._write_file(path, data)
            return point

    def update_settings(self, name, loop=None, wait_time=None,
                        on_failure=None):
        with self._lock:
            path = self._path_for_write(name)
            data = self._read_file(path)
            if loop is not None:
                data['loop'] = bool(loop)
            if wait_time is not None:
                data['wait_time'] = float(wait_time)
            if on_failure is not None:
                if on_failure not in ON_FAILURE_CHOICES:
                    raise ValueError(f'未知失败策略：{on_failure}')
                data['on_failure'] = on_failure
            self._write_file(path, data)
            return data
