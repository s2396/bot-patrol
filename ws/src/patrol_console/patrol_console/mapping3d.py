"""3D 建图：把深度点云（或 2D 激光）按 SLAM 位姿累积成带颜色的体素地图。

位姿来自 TF（map ← 传感器坐标系），由 slam_toolbox / AMCL 提供；
本模块只做「传感器点 → map 坐标系 → 体素去重」，不参与定位，
所以没有深度相机的机器人也能退回 2D 激光，得到一张「平铺」的点云。
"""
import math
import os
import struct
import threading
import time
from collections import deque

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2

MAGIC = b'P3DM'
VERSION = 1
# version(B) flags(B) reserved(H) count(I) voxel(f)，其后是 xyz 与 rgb
HEADER = struct.Struct('<BBHIf')
FLAG_RGB = 1

# 建图实时帧 P3DF：cloud(xyz+rgb) + 当前帧扫描 + 轨迹，一次请求全部取回
FRAME_MAGIC = b'P3DF'
FRAME_HEADER = struct.Struct('<4sBBHfIII')
# 轨迹点上限与最小间距（米），避免原地抖动把轨迹撑爆
MAX_TRAJ_POINTS = 6000
TRAJ_MIN_STEP = 0.05
# 点云有效高度范围（map 坐标系，米）：地图 z=0 为地面，
# 低于 MIN_Z 的地面/机腹点与高于 MAX_Z 的天花板点都不算障碍物。
DEFAULT_MIN_Z = 0.08
DEFAULT_MAX_Z = 2.5
# 深度点云断流超过该时长（秒）才允许激光点入图兜底，
# 避免深度相机偶发掉帧时往体素图里混进一整圈激光平面。
SCAN_FALLBACK_AFTER = 5.0
# 兜底用「最新变换」时允许的最大时间差（秒）：超过就跳过该帧，
# 宁缺毋滥，避免移动中的点云按错误位姿入图后变成永久重影/假障碍。
MAX_TF_LAG = 0.3

# sensor_msgs/PointField 的 datatype → numpy 类型
FIELD_DTYPES = {
    1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2', 5: '<i4', 6: '<u4',
    7: '<f4', 8: '<f8',
}
# 每帧最多参与累积的点数（体素去重前先按步长抽稀）
MAX_POINTS_PER_FRAME = 20000


# ==================== 点云编解码 ====================
def decode_cloud(msg):
    """PointCloud2 → (xyz float32 Nx3, rgb uint8 Nx3 或 None)；字段不全返回 None。"""
    if msg.is_bigendian or msg.point_step <= 0:
        return None
    fields = {field.name: field for field in msg.fields if field.count == 1}
    if any(name not in fields for name in ('x', 'y', 'z')):
        return None
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    rows = min(int(msg.width) * int(msg.height), raw.size // int(msg.point_step))
    if rows <= 0:
        return None
    records = raw[:rows * int(msg.point_step)].reshape(rows, int(msg.point_step))

    def column(name):
        field = fields[name]
        dtype = np.dtype(FIELD_DTYPES[int(field.datatype)])
        width = dtype.itemsize
        start = int(field.offset)
        if start + width > int(msg.point_step):
            raise ValueError(f'字段 {name} 超出点长度')
        block = np.ascontiguousarray(records[:, start:start + width])
        return block.view(dtype).reshape(rows)

    xyz = np.stack([column('x'), column('y'), column('z')],
                   axis=1).astype(np.float32)
    colors = None
    if 'rgb' in fields or 'rgba' in fields:
        packed = column('rgb' if 'rgb' in fields else 'rgba')
        # 颜色常被打包进 float32，按位重解释才能还原，不能走浮点转换
        values = (packed.view(np.uint32) if packed.dtype.kind == 'f'
                  else packed.astype(np.uint32))
        colors = np.stack([values & 0xFF, (values >> 8) & 0xFF,
                           (values >> 16) & 0xFF], axis=1).astype(np.uint8)
    else:
        names = next((group for group in (('r', 'g', 'b'),
                                          ('red', 'green', 'blue'))
                      if all(name in fields for name in group)), None)
        if names:
            colors = np.stack([column(name) for name in names],
                              axis=1).astype(np.uint8)
    return xyz, colors


def encode_frame(xyz, colors, scan_xyz, traj_xy, voxel):
    """实时帧二进制：头 + 点云 xyz + 扫描 xyz + 轨迹 xy +（可选）点云 rgb。

    浮点数组全部排在前面、字节颜色放最后：各段起始偏移都是 4 的倍数，
    浏览器可以直接用 Float32Array(view) 零拷贝读取。
    """
    flags = FLAG_RGB if colors is not None else 0
    header = FRAME_HEADER.pack(
        FRAME_MAGIC, VERSION, flags, 0, float(voxel),
        int(xyz.shape[0]), int(scan_xyz.shape[0]), int(traj_xy.shape[0]))
    parts = [header,
             xyz.astype('<f4').tobytes(),
             scan_xyz.astype('<f4').tobytes(),
             traj_xy.astype('<f4').tobytes()]
    if colors is not None:
        parts.append(colors.astype(np.uint8).tobytes())
    return b''.join(parts)


def encode_cloud(xyz, colors, voxel):
    """体素地图 → 浏览器可直接读取的二进制（P3DM）。"""
    flags = FLAG_RGB if colors is not None else 0
    body = xyz.astype('<f4').tobytes()
    if colors is not None:
        body += colors.astype(np.uint8).tobytes()
    return MAGIC + HEADER.pack(VERSION, flags, 0, int(xyz.shape[0]),
                               float(voxel)) + body


PLY_TYPES = {
    'float': '<f4', 'float32': '<f4', 'double': '<f8',
    'uchar': 'u1', 'uint8': 'u1', 'char': 'i1', 'int8': 'i1',
    'ushort': '<u2', 'uint16': '<u2', 'short': '<i2', 'int16': '<i2',
    'uint': '<u4', 'uint32': '<u4', 'int': '<i4', 'int32': '<i4',
}


def write_ply(path, xyz, colors, comments=()):
    """写出二进制 PLY（CloudCompare / MeshLab / RViz 都能打开）。"""
    has_rgb = colors is not None
    dtype = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4')]
                     + ([('red', 'u1'), ('green', 'u1'), ('blue', 'u1')]
                        if has_rgb else []))
    rows = np.empty(xyz.shape[0], dtype=dtype)
    for axis, name in enumerate(('x', 'y', 'z')):
        rows[name] = xyz[:, axis]
    if has_rgb:
        for channel, name in enumerate(('red', 'green', 'blue')):
            rows[name] = colors[:, channel]
    header = ['ply', 'format binary_little_endian 1.0']
    header += [f'comment {item}' for item in comments]
    header.append(f'element vertex {rows.shape[0]}')
    header += [f'property float {name}' for name in ('x', 'y', 'z')]
    if has_rgb:
        header += [f'property uchar {name}'
                   for name in ('red', 'green', 'blue')]
    header.append('end_header')
    tmp = f'{path}.tmp'
    with open(tmp, 'wb') as fp:
        fp.write(('\n'.join(header) + '\n').encode('ascii'))
        fp.write(rows.tobytes())
    os.replace(tmp, path)


def read_ply(path):
    """读取本模块写出的二进制 PLY（也兼容同布局的第三方文件）。"""
    with open(path, 'rb') as fp:
        lines = []
        while True:
            raw = fp.readline()
            if not raw:
                raise ValueError('PLY 文件头不完整')
            text = raw.decode('ascii', errors='replace').strip()
            lines.append(text)
            if text == 'end_header':
                break
        if 'format binary_little_endian 1.0' not in lines:
            raise ValueError('只支持二进制小端 PLY 文件')
        count_line = next((line for line in lines
                           if line.startswith('element vertex')), '')
        if not count_line:
            raise ValueError('PLY 缺少 element vertex')
        count = int(count_line.split()[-1])
        names, formats = [], []
        for line in lines:
            parts = line.split()
            if len(parts) == 3 and parts[0] == 'property':
                if parts[1] not in PLY_TYPES:
                    raise ValueError(f'不支持的 PLY 属性类型：{parts[1]}')
                names.append(parts[2])
                formats.append(PLY_TYPES[parts[1]])
        rows = np.fromfile(fp, dtype=np.dtype(dict(names=names,
                                                   formats=formats)),
                           count=count)
    if not all(name in names for name in ('x', 'y', 'z')):
        raise ValueError('PLY 缺少 x/y/z 属性')
    xyz = np.stack([rows['x'], rows['y'], rows['z']],
                   axis=1).astype(np.float32)
    colors = None
    if all(name in names for name in ('red', 'green', 'blue')):
        colors = np.stack([rows['red'], rows['green'], rows['blue']],
                          axis=1).astype(np.uint8)
    comments = [line[len('comment '):] for line in lines
                if line.startswith('comment ')]
    return xyz, colors, comments


# ==================== 体素地图 ====================
class VoxelMap:
    """按体素去重并做颜色滑动平均的稀疏点云，读写都在锁内完成。"""

    BITS = 21          # 每个轴 21 位：0.03 m 体素下足够覆盖约 ±31 km
    OFFSET = 1 << 20
    DEFAULT_COLOR = (200, 200, 200)

    def __init__(self, voxel=0.03, max_voxels=400000):
        self.voxel = max(0.005, float(voxel))
        self.max_voxels = max(1000, int(max_voxels))
        self._lock = threading.Lock()
        self._version = 0
        self._cache = None
        self._clear()

    def _clear(self):
        """调用方必须已持锁。"""
        self._index = {}
        self._keys = np.zeros(0, dtype=np.int64)
        self._color_sum = np.zeros((0, 3), dtype=np.float32)
        self._counts = np.zeros(0, dtype=np.int64)
        self._full = False
        self._version += 1
        self._cache = None

    def reset(self):
        with self._lock:
            self._clear()

    @property
    def version(self):
        with self._lock:
            return self._version

    @classmethod
    def _pack(cls, index):
        shifted = index + cls.OFFSET
        return ((shifted[:, 0] << (2 * cls.BITS))
                | (shifted[:, 1] << cls.BITS) | shifted[:, 2])

    @classmethod
    def _unpack(cls, keys):
        shifted = np.stack([keys >> (2 * cls.BITS),
                            (keys >> cls.BITS) & ((1 << cls.BITS) - 1),
                            keys & ((1 << cls.BITS) - 1)], axis=1)
        return shifted.astype(np.float32)

    def _centers(self, keys):
        """体素键 → 体素中心坐标。"""
        return (self._unpack(keys) - self.OFFSET + 0.5) * self.voxel

    def add(self, points, colors=None):
        """并入一批 map 坐标系的点，返回本批点数。"""
        points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
        if points.shape[0] == 0:
            return 0
        index = np.floor(points / self.voxel).astype(np.int64)
        keys = self._pack(index)
        unique, inverse = np.unique(keys, return_inverse=True)
        counts = np.bincount(inverse, minlength=unique.size).astype(np.float32)
        sums = None
        if colors is not None:
            colors = np.asarray(colors, dtype=np.float32).reshape(-1, 3)
            sums = np.zeros((unique.size, 3), dtype=np.float32)
            for channel in range(3):
                np.add.at(sums[:, channel], inverse, colors[:, channel])

        added = 0
        with self._lock:
            known = np.fromiter(
                (self._index.get(int(key), -1) for key in unique),
                dtype=np.int64, count=unique.size)
            hit = known >= 0
            if hit.any():
                rows = known[hit]
                self._counts[rows] += counts[hit].astype(np.int64)
                if sums is not None:
                    # 存「颜色和」而不是平均值：同一个体素被多次看到时
                    # 最终颜色就是所有观测的均值
                    self._color_sum[rows] += sums[hit]
            fresh = unique[~hit]
            if fresh.size:
                fresh_counts = counts[~hit]
                fresh_sums = sums[~hit] if sums is not None else None
                room = self.max_voxels - self._keys.size
                if room <= 0:
                    self._full = True
                else:
                    if fresh.size > room:
                        fresh, fresh_counts = fresh[:room], fresh_counts[:room]
                        if fresh_sums is not None:
                            fresh_sums = fresh_sums[:room]
                        self._full = True
                    start = self._keys.size
                    self._keys = np.concatenate([self._keys, fresh])
                    self._counts = np.concatenate([self._counts,
                                                   fresh_counts.astype(np.int64)])
                    if fresh_sums is None:
                        fresh_sums = np.tile(
                            np.asarray(self.DEFAULT_COLOR, dtype=np.float32),
                            (fresh.size, 1)) * fresh_counts[:, None]
                    self._color_sum = np.concatenate([self._color_sum,
                                                      fresh_sums])
                    for offset, key in enumerate(fresh):
                        self._index[int(key)] = start + offset
                    added = int(fresh.size)
            self._version += 1
            self._cache = None
        return added

    def snapshot(self, max_points=None):
        """返回 (体素中心 xyz, 颜色)；超过 max_points 时按等距抽稀。"""
        with self._lock:
            cache = self._cache
            if cache is None or cache[0] != self._version:
                xyz = self._centers(self._keys)
                colors = np.clip(
                    self._color_sum / np.maximum(self._counts, 1)[:, None],
                    0, 255).astype(np.uint8)
                cache = (self._version, xyz, colors)
                self._cache = cache
            xyz, colors = cache[1], cache[2]
            count = xyz.shape[0]
            if max_points is not None and count > int(max_points):
                limit = max(1, int(max_points))
                pick = np.linspace(0, count - 1, limit).astype(np.int64)
                return xyz[pick].copy(), colors[pick].copy()
            return xyz.copy(), colors.copy()

    def info(self):
        with self._lock:
            cache = self._cache
            if cache is None:
                xyz = self._centers(self._keys)
            else:
                xyz = cache[1]
            count = int(self._keys.size)
            payload = {
                'voxels': count,
                'version': self._version,
                'full': self._full,
                'voxel': self.voxel,
                'max_voxels': self.max_voxels,
                'bounds': None,
            }
            if count:
                low = xyz.min(axis=0)
                high = xyz.max(axis=0)
                payload['bounds'] = [round(float(value), 3)
                                     for value in (*low, *high)]
        return payload


# ==================== ROS 接入 ====================
class CloudMapper:
    """订阅深度点云 / 激光，变换到 map 坐标系后并入体素地图。"""

    def __init__(self, node, points_topic, scan_topic, map_frame, tf_getter,
                 voxel=0.03, max_range=3.0, min_interval=0.3, cloud_frame='',
                 scan_frame='', max_voxels=400000, lidar_color=(46, 230, 214),
                 base_frame='', odom_topic='', min_z=DEFAULT_MIN_Z,
                 max_z=DEFAULT_MAX_Z, odom_frame=''):
        self._node = node
        self.points_topic = str(points_topic or '')
        self.scan_topic = str(scan_topic or '')
        self.odom_topic = str(odom_topic or '')
        self.map_frame = str(map_frame or 'map').lstrip('/')
        self.base_frame = str(base_frame or '').lstrip('/')
        self.odom_frame = str(odom_frame or 'odom').lstrip('/')
        self._tf_getter = tf_getter
        self.max_range = max(0.5, float(max_range))
        self.min_z = float(min_z)
        self.max_z = max(self.min_z + 0.1, float(max_z))
        # 两种传感器共用一个节流，避免谁频率高谁把另一个饿死
        self.min_interval = max(0.05, float(min_interval))
        self.cloud_frame = str(cloud_frame or '').lstrip('/')
        self.scan_frame = str(scan_frame or '').lstrip('/')
        self.lidar_color = np.asarray(lidar_color, dtype=np.float32)
        self.voxels = VoxelMap(voxel, max_voxels)
        self._lock = threading.Lock()
        self._warned = set()
        self._clear_state()

        if self.points_topic:
            node.create_subscription(
                PointCloud2, self.points_topic, self._cloud_cb,
                qos_profile_sensor_data)
        if self.scan_topic:
            node.create_subscription(
                LaserScan, self.scan_topic, self._scan_cb,
                qos_profile_sensor_data)
        if self.odom_topic:
            node.create_subscription(
                Odometry, self.odom_topic, self._odom_cb,
                qos_profile_sensor_data)
        node.get_logger().info(
            f'3D 建图：点云 {self.points_topic or "（未配置）"}，'
            f'激光 {self.scan_topic or "（未配置）"}，'
            f'里程计 {self.odom_topic or "（未配置）"}，'
            f'体素 {self.voxels.voxel} m')

    def _clear_state(self):
        """清空累积状态（调用方无需持锁，构造函数与 reset 调用）。"""
        self._frames = 0
        self._source = ''
        self._last_frame = 0.0
        self._started = 0.0
        # 深度点云与激光各自节流：共用一个节流窗时，频率高的激光会把
        # 深度点云永远挡在窗外，表面上「有数据」其实一直在用激光兜底
        self._last_cloud = 0.0
        self._last_cloud_ingest = 0.0
        self._last_scan_ingest = 0.0
        # 当前帧扫描（map 坐标系）与轨迹（xy）
        self._scan_points = np.zeros((0, 3), dtype=np.float32)
        self._traj = np.zeros((0, 2), dtype=np.float32)
        # 外部 3D LiDAR LIO 地图接管后，不再往同一体素图里混入深度/激光点
        self._external = False
        self._length = 0.0
        self._pose = None            # (x, y, yaw)
        self._prev_pose = None       # (x, y)
        self._prev_pose_t = 0.0
        self._speed = 0.0
        self._last_pose_t = 0.0
        # 话题频率用时间窗口统计
        self._scan_times = deque(maxlen=40)
        self._odom_times = deque(maxlen=40)

    # ---------- 工具 ----------
    def _warn_once(self, key, text):
        if key not in self._warned:
            self._warned.add(key)
            self._node.get_logger().warn(text)

    def _lookup_latest(self, source_frame):
        """查 map ← source_frame 的最新 TF；查不到返回 None。"""
        buffer = self._tf_getter()
        if buffer is None or not source_frame:
            return None
        try:
            return buffer.lookup_transform(
                self.map_frame, source_frame, Time()).transform
        except Exception:  # noqa: BLE001
            # 没开建图/导航时没有 map 坐标系，属于正常情况
            return None

    @staticmethod
    def _to_matrix(transform):
        """Transform → (旋转矩阵 R, 平移向量 t)，满足 p_map = R @ p + t。"""
        q = transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        rotation = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ], dtype=np.float32)
        t = transform.translation
        return rotation, np.array([t.x, t.y, t.z], dtype=np.float32)

    @staticmethod
    def _compose(a, b):
        """两个 (R, t) 变换的复合：先 b 再 a。"""
        return a[0] @ b[0], a[0] @ b[1] + a[1]

    @staticmethod
    def _stamp_lag(stamp, transform):
        """消息时间戳相对 TF 时间戳的差（秒，正数表示 TF 更新）。"""
        tf_stamp = transform.header.stamp
        return (Time.from_msg(stamp).nanoseconds
                - (tf_stamp.sec * 1_000_000_000 + tf_stamp.nanosec)) / 1e9

    def _pose_matrix(self, source_frame, stamp=None):
        """查 map ← source_frame 在消息时间戳时刻的 (R, t)；失败返回 None。

        运动中的点云必须按「拍摄时刻」的位姿摆放：直接取最新 TF 会整体错位，
        在墙上叠出重影、空地上凭空出现障碍物点云。优先级：
        1) 按消息时间戳精确查询 TF（最准确）；
        2) 最新 map←odom 校正 × 该时刻 odom←source 位姿（SLAM 校正会跳变，
           但 odom 段平滑，组合后既能跟上校正又能对齐拍摄时刻）；
        3) 最新 map←source，且必须离消息时间戳足够近（≤ MAX_TF_LAG）。
        """
        buffer = self._tf_getter()
        if buffer is None or not source_frame:
            return None
        has_stamp = stamp is not None and bool(stamp.sec or stamp.nanosec)
        when = Time.from_msg(stamp) if has_stamp else Time()
        try:
            transform = buffer.lookup_transform(
                self.map_frame, source_frame, when).transform
            return self._to_matrix(transform)
        except Exception:  # noqa: BLE001
            pass
        if has_stamp and self.odom_frame and self.odom_frame not in (
                self.map_frame, source_frame):
            map_odom = None
            try:
                map_odom = self._to_matrix(buffer.lookup_transform(
                    self.map_frame, self.odom_frame, Time()).transform)
            except Exception:  # noqa: BLE001
                map_odom = None
            if map_odom is not None:
                try:
                    odom_src = self._to_matrix(buffer.lookup_transform(
                        self.odom_frame, source_frame, when).transform)
                    return self._compose(map_odom, odom_src)
                except Exception:  # noqa: BLE001
                    try:
                        tr = buffer.lookup_transform(
                            self.odom_frame, source_frame, Time())
                        if abs(self._stamp_lag(stamp, tr)) <= MAX_TF_LAG:
                            return self._compose(
                                map_odom, self._to_matrix(tr.transform))
                    except Exception:  # noqa: BLE001
                        pass
        try:
            tr = buffer.lookup_transform(
                self.map_frame, source_frame, Time())
            if has_stamp and abs(self._stamp_lag(stamp, tr)) > MAX_TF_LAG:
                return None
            return self._to_matrix(tr.transform)
        except Exception:  # noqa: BLE001
            return None

    def _to_map(self, xyz, frame, stamp=None):
        """把传感器坐标系下的点变换到 map 坐标系；TF 不可用时返回 None。"""
        pose = self._pose_matrix(frame, stamp)
        if pose is None:
            if not frame:
                return None
            if stamp is not None and (stamp.sec or stamp.nanosec):
                self._warn_once(
                    'tf_stamp',
                    f'{self.map_frame} ← {frame} 在消息时间戳下没有可用 TF，'
                    '已跳过该帧（等待建图/导航发布位姿）')
            else:
                self._warn_once('tf', f'等待 {self.map_frame} ← {frame} 的 TF'
                                '（需要先开始建图或导航）')
            return None
        rotation, translation = pose
        return xyz @ rotation.T + translation

    def _thin(self, xyz, colors):
        if xyz.shape[0] > MAX_POINTS_PER_FRAME:
            step = int(np.ceil(xyz.shape[0] / MAX_POINTS_PER_FRAME))
            xyz = xyz[::step]
            colors = colors[::step] if colors is not None else None
        return xyz, colors

    def _update_pose(self, now):
        """从 TF 读 base 在 map 下的位姿，累计轨迹、里程与速度（节流 0.15 s）。"""
        if not self.base_frame:
            return
        with self._lock:
            if now - self._last_pose_t < 0.15:
                return
            self._last_pose_t = now
        transform = self._lookup_latest(self.base_frame)
        if transform is None:
            self._warn_once(
                'pose_tf', f'等待 {self.map_frame} ← {self.base_frame} 的 TF')
            return
        t = transform.translation
        q = transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = float(t.x), float(t.y)
        with self._lock:
            prev = self._prev_pose
            if prev is not None:
                step = math.hypot(x - prev[0], y - prev[1])
                dt = now - self._prev_pose_t
                if 0.02 < dt < 1.0:
                    self._speed = 0.7 * self._speed + 0.3 * (step / dt)
                elif dt >= 1.0:
                    self._speed = 0.0
                if step > 0.005:
                    self._length += step
                    grow = (self._traj.shape[0] < MAX_TRAJ_POINTS) and (
                        self._traj.shape[0] == 0
                        or math.hypot(x - float(self._traj[-1, 0]),
                                      y - float(self._traj[-1, 1]))
                        >= TRAJ_MIN_STEP)
                    if grow:
                        self._traj = np.concatenate(
                            [self._traj,
                             np.array([[x, y]], dtype=np.float32)])
            elif self._frames > 0:
                self._traj = np.array([[x, y]], dtype=np.float32)
            self._prev_pose = (x, y)
            self._prev_pose_t = now
            self._pose = (x, y, yaw)

    def _in_height(self, xyz):
        """只保留地面以上的障碍物点（map 坐标系 z 带通）。"""
        return (xyz[:, 2] > self.min_z) & (xyz[:, 2] < self.max_z)

    def _ingest(self, xyz, colors, now, source):
        self.voxels.add(xyz, colors)
        with self._lock:
            if self._frames == 0:
                self._started = now
            self._frames += 1
            self._source = source
            self._last_frame = now
        self._update_pose(now)

    # ---------- 回调（跑在执行器线程，异常必须自己兜住） ----------
    def _odom_cb(self, msg):
        try:
            now = time.time()
            with self._lock:
                self._odom_times.append(now)
            self._update_pose(now)
        except Exception as exc:  # noqa: BLE001
            self._warn_once('odom', f'里程计回调异常：{exc}')

    def _cloud_cb(self, msg):
        try:
            now = time.time()
            with self._lock:
                if self._external:
                    return
                # 到达时间先记下来：用来判断「深度相机还活着」，
                # 即便这一帧因节流被跳过，也不该让激光插进来
                self._last_cloud = now
                if now - self._last_cloud_ingest < self.min_interval:
                    return
            decoded = decode_cloud(msg)
            if decoded is None:
                self._warn_once('decode', '点云缺少 x/y/z 字段，已忽略')
                return
            xyz, colors = decoded
            frame = (msg.header.frame_id or self.cloud_frame).lstrip('/')
            # 量程过滤在传感器坐标系里做：距离就是点到相机光心的长度
            distance = np.linalg.norm(xyz, axis=1)
            keep = np.isfinite(distance) & (distance > 0.15) \
                & (distance < self.max_range)
            if not keep.any():
                return
            xyz = xyz[keep]
            colors = colors[keep] if colors is not None else None
            xyz = self._to_map(xyz, frame, msg.header.stamp)
            if xyz is None:
                return
            # 去掉地面/机腹与超高杂点：地面点会把体素图铺成大片平板，
            # 高程着色下看起来就像凭空多出来的障碍物
            keep = self._in_height(xyz)
            if not keep.any():
                return
            xyz = xyz[keep]
            colors = colors[keep] if colors is not None else None
            xyz, colors = self._thin(xyz, colors)
            with self._lock:
                self._last_cloud_ingest = now
            self._ingest(xyz, colors, now, 'depth')
        except Exception as exc:  # noqa: BLE001
            self._warn_once('cloud', f'深度点云处理失败，已跳过：{exc}')

    def _scan_cb(self, msg):
        try:
            now = time.time()
            with self._lock:
                self._scan_times.append(now)
                if self._external:
                    return
            ranges = np.asarray(msg.ranges, dtype=np.float32)
            if ranges.size == 0:
                return
            angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
            far = min(float(msg.range_max) or self.max_range, self.max_range)
            keep = np.isfinite(ranges) & (ranges > max(float(msg.range_min), 0.15)) \
                & (ranges < far)
            if not keep.any():
                return
            xyz = np.stack([
                ranges[keep] * np.cos(angles[keep]),
                ranges[keep] * np.sin(angles[keep]),
                np.zeros(int(keep.sum()), dtype=np.float32),
            ], axis=1)
            frame = (msg.header.frame_id or self.scan_frame).lstrip('/')
            xyz = self._to_map(xyz, frame, msg.header.stamp)
            if xyz is None:
                return
            # 保持 TF 变换后的真实扫描平面高度（激光装在离地十几厘米处），
            # 不再压到固定高度：压平后的平面与真实墙体对不上，还容易被误当障碍物
            with self._lock:
                self._scan_points = xyz.astype(np.float32)
                # 深度相机还活着时不要混入激光，否则点云会多出一圈平面
                if now - self._last_cloud < SCAN_FALLBACK_AFTER:
                    return
                if now - self._last_scan_ingest < self.min_interval:
                    return
            keep = self._in_height(xyz)
            if not keep.any():
                return
            xyz = xyz[keep]
            colors = np.tile(self.lidar_color, (xyz.shape[0], 1))
            with self._lock:
                self._last_scan_ingest = now
            self._ingest(xyz, colors, now, 'scan')
        except Exception as exc:  # noqa: BLE001
            self._warn_once('scan', f'激光点云处理失败，已跳过：{exc}')

    # ---------- 外部 3D LiDAR LIO 地图接管 ----------
    def ingest_external(self, points, colors=None, source='lidar3d'):
        """用 3D LiDAR LIO 的全局地图替换体素地图（已有配准位姿，无需再查 TF）。"""
        points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
        if points.shape[0] == 0:
            return 0
        finite = np.isfinite(points).all(axis=1)
        points = points[finite]
        if points.shape[0] == 0:
            return 0
        if colors is not None:
            colors = np.asarray(colors, dtype=np.uint8).reshape(-1, 3)
            if colors.shape[0] != finite.shape[0]:
                colors = None
            else:
                colors = colors[finite]
        if colors is None:
            # 没有 RGB 时按高度做暖色梯度，便于 WebGL 预览
            z = np.clip((points[:, 2] + 0.1) / 1.3, 0.0, 1.0)
            colors = np.stack([
                (70 + 170 * z), (95 + 115 * z), (165 - 85 * z)
            ], axis=1).clip(0, 255).astype(np.uint8)
        self.voxels.reset()
        added = self.voxels.add(points, colors)
        now = time.time()
        with self._lock:
            self._external = True
            self._source = str(source or 'lidar3d')
            self._frames += 1
            self._last_frame = now
            if not self._started:
                self._started = now
            self._scan_points = points[:0].copy()
        return added

    @property
    def external_active(self):
        with self._lock:
            return self._external

    # ---------- 对外 ----------
    def reset(self):
        self.voxels.reset()
        with self._lock:
            self._clear_state()

    def snapshot(self, max_points=None):
        return self.voxels.snapshot(max_points)

    def frame_snapshot(self, max_points=None):
        """实时帧：体素点云 + 当前帧扫描 + 轨迹。"""
        xyz, colors = self.voxels.snapshot(max_points)
        with self._lock:
            scan = self._scan_points.copy()
            traj = self._traj.copy()
        return xyz, colors, scan, traj

    def frame_bytes(self, max_points=None):
        xyz, colors, scan, traj = self.frame_snapshot(max_points)
        return (encode_frame(xyz, colors, scan, traj, self.voxels.voxel),
                self.voxels.version)

    @property
    def version(self):
        return self.voxels.version

    @staticmethod
    def _rate(times):
        if len(times) < 2:
            return 0.0
        span = times[-1] - times[0]
        return round((len(times) - 1) / span, 1) if span > 0.05 else 0.0

    def info(self):
        now = time.time()
        with self._lock:
            frames = self._frames
            source = self._source
            last = self._last_frame
            started = self._started
            pose = self._pose
            speed = self._speed
            length = self._length
            scan_hz = self._rate(self._scan_times)
            odom_hz = self._rate(self._odom_times)
        payload = self.voxels.info()
        pose_list = ([round(pose[0], 3), round(pose[1], 3), round(pose[2], 3)]
                     if pose else None)
        payload.update({
            'frames': frames,
            'source': source if source else None,
            # 3 秒内还有新点进来才算「正在采集」
            'alive': bool(last and now - last < 3.0),
            'age': round(now - last, 1) if last else None,
            'topic': self.points_topic,
            'external': bool(self._external),
            'max_range': self.max_range,
            'duration': round(max(0.0, last - started), 1) if frames > 1 else 0.0,
            'length': round(length, 2),
            'pose': pose_list,
            'speed': round(speed, 2),
            'scan_hz': scan_hz,
            'odom_hz': odom_hz,
        })
        return payload
