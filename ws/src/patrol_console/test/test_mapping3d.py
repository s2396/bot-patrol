"""3D 建图核心（体素地图 / PLY 读写）的离线回归测试，不依赖 ROS 运行."""
import numpy as np

from patrol_console.mapping3d import (
    VoxelMap,
    decode_cloud,
    encode_cloud,
    encode_frame,
    read_ply,
    write_ply,
)


def test_encode_frame_layout_is_aligned():
    import struct

    xyz = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype=np.float32)
    colors = np.array([[1, 2, 3], [4, 5, 6]], dtype=np.uint8)
    scan = np.array([[0.5, 0.6, 0.06]], dtype=np.float32)
    traj = np.array([[0.0, 0.0], [1.0, 2.0]], dtype=np.float32)
    data = encode_frame(xyz, colors, scan, traj, 0.03)

    magic, ver, flags, _, voxel, cc, sc, tc = struct.unpack('<4sBBHfIII', data[:24])
    assert magic == b'P3DF'
    assert (ver, flags, cc, sc, tc) == (1, 1, 2, 1, 2)
    assert np.isclose(voxel, 0.03, atol=1e-6)
    assert len(data) == 24 + 2 * 12 + 1 * 12 + 2 * 8 + 2 * 3
    # 各浮点段必须 4 字节对齐，浏览器才能直接 new Float32Array(buffer, off, n)
    assert 24 % 4 == 0 and (24 + 24) % 4 == 0 and (24 + 24 + 12) % 4 == 0
    assert np.allclose(np.frombuffer(data, dtype='<f4', count=6, offset=24), xyz.ravel())
    assert np.allclose(np.frombuffer(data, dtype='<f4', count=3, offset=48), scan.ravel())
    assert np.allclose(np.frombuffer(data, dtype='<f4', count=4, offset=60), traj.ravel())
    assert list(data[-6:]) == [1, 2, 3, 4, 5, 6]


def test_frame_snapshot_carries_scan_and_trajectory():
    import threading

    import patrol_console.mapping3d as mod

    voxels = VoxelMap(voxel=0.1)
    voxels.add(np.array([[0.0, 0.0, 0.0]], dtype=np.float32))

    class _Stub:
        """只提供 frame_snapshot 需要的属性，不依赖 ROS 运行。"""

        def __init__(self):
            self.voxels = voxels
            self._lock = threading.Lock()
            self._scan_points = np.array([[1.0, 1.0, 0.06]], dtype=np.float32)
            self._traj = np.array([[0.0, 0.0], [0.5, 0.0]], dtype=np.float32)

    xyz, colors, scan, traj = mod.CloudMapper.frame_snapshot(_Stub(), None)
    assert xyz.shape == (1, 3) and colors.shape == (1, 3)
    assert scan.shape == (1, 3) and traj.shape == (2, 2)


def test_voxel_map_dedups_and_blends_colors():
    voxels = VoxelMap(voxel=0.1)
    # 同一体素内的四个点应合并成一个，颜色取平均
    xyz = np.array([
        [0.01, 0.01, 0.01], [0.02, 0.03, 0.01],
        [0.04, 0.02, 0.03], [0.03, 0.04, 0.02],
    ], dtype=np.float32)
    colors = np.array([[0, 0, 0], [100, 100, 100],
                       [200, 200, 200], [100, 100, 100]], dtype=np.uint8)
    voxels.add(xyz, colors)
    points, rgb = voxels.snapshot()
    assert points.shape == (1, 3)
    assert np.allclose(points[0], [0.05, 0.05, 0.05], atol=1e-5)
    assert rgb.shape == (1, 3)
    assert np.allclose(rgb[0], [100, 100, 100])

    # 再看到同一格时颜色做滑动平均，而不是被新值直接覆盖
    voxels.add(np.array([[0.06, 0.06, 0.06]], dtype=np.float32),
               np.array([[0, 0, 0]], dtype=np.uint8))
    points, rgb = voxels.snapshot()
    assert points.shape == (1, 3)
    assert rgb[0][0] == 80


def test_voxel_map_handles_negative_and_limits_points():
    voxels = VoxelMap(voxel=0.5)
    xyz = np.array([[-3.2, 2.1, -0.4], [-3.3, 2.0, -0.2], [5.0, 5.0, 5.0]],
                   dtype=np.float32)
    voxels.add(xyz)
    assert voxels.info()['voxels'] == 2
    points, _ = voxels.snapshot(max_points=1)
    assert points.shape == (1, 3)
    voxels.reset()
    assert voxels.info()['voxels'] == 0


def test_voxel_map_caps_capacity():
    voxels = VoxelMap(voxel=0.1, max_voxels=1000)
    rng = np.random.default_rng(7)
    xyz = rng.random((3000, 3), dtype=np.float32) * 10.0
    voxels.add(xyz)
    info = voxels.info()
    assert info['voxels'] == 1000
    assert info['full'] is True


def test_ply_roundtrip_and_binary_encoding(tmp_path):
    xyz = np.array([[0.1, 0.2, 0.3], [-1.0, 2.0, 0.5]], dtype=np.float32)
    colors = np.array([[255, 0, 0], [0, 255, 0]], dtype=np.uint8)
    path = str(tmp_path / 'map.ply')
    write_ply(path, xyz, colors, comments=('unit test',))
    loaded, loaded_rgb, comments = read_ply(path)
    assert np.allclose(loaded, xyz)
    assert np.array_equal(loaded_rgb, colors)
    assert comments == ['unit test']

    with open(path, 'rb') as fp:
        lines = []
        while True:
            line = fp.readline().decode('ascii').strip()
            lines.append(line)
            if line == 'end_header':
                break
    assert 'element vertex 2' in lines
    assert 'property uchar red' in lines


def test_encode_cloud_layout():
    xyz = np.array([[1.0, 2.0, 3.0]], dtype=np.float32)
    colors = np.array([[10, 20, 30]], dtype=np.uint8)
    data = encode_cloud(xyz, colors, 0.05)
    assert data[:4] == b'P3DM'
    # 魔数 4 字节 + 头 12 字节 + xyz 12 字节 + rgb 3 字节
    assert len(data) == 4 + 12 + 12 + 3
    assert data[4] == 1          # 版本
    assert data[5] == 1          # 带颜色标志
    assert int.from_bytes(data[8:12], 'little') == 1
    assert np.allclose(np.frombuffer(data, dtype='<f4', count=3, offset=16),
                       [1.0, 2.0, 3.0])
    assert list(data[28:31]) == [10, 20, 30]


class _Field:
    def __init__(self, name, offset, datatype, count=1):
        self.name = name
        self.offset = offset
        self.datatype = datatype
        self.count = count


class _Cloud:
    """最小的 PointCloud2 替身：x/y/z float32 + rgb float32."""

    is_bigendian = False
    point_step = 16
    width = 2
    height = 1
    fields = [_Field('x', 0, 7), _Field('y', 4, 7), _Field('z', 8, 7),
              _Field('rgb', 12, 7)]

    def __init__(self, rows):
        self.data = np.asarray(rows, dtype='<f4').tobytes()


def test_decode_cloud_unpacks_packed_rgb():
    packed = np.array([0.0], dtype='<f4').view(np.uint32)
    packed[0] = (30 << 16) | (20 << 8) | 10
    rgb_float = packed.view('<f4')[0]
    cloud = _Cloud([
        [0.5, -0.5, 1.0, rgb_float],
        [1.5, 2.5, 0.5, rgb_float],
    ])
    xyz, rgb = decode_cloud(cloud)
    assert xyz.shape == (2, 3)
    assert np.allclose(xyz[1], [1.5, 2.5, 0.5])
    assert rgb.shape == (2, 3)
    assert rgb[0].tolist() == [10, 20, 30]


# ==================== 位姿/高度过滤回归 ====================
class _Logger:
    def info(self, *args, **kwargs):
        pass

    def warn(self, *args, **kwargs):
        pass


class _StubNode:
    def create_subscription(self, *args, **kwargs):
        return None

    def get_logger(self):
        return _Logger()


class _StubBuffer:
    def __init__(self, resolver):
        self.resolver = resolver
        self.calls = []

    def lookup_transform(self, target, source, when):
        self.calls.append((target, source, when.nanoseconds))
        return self.resolver(target, source, when)


def _tf(x, stamp_sec=0.0, stamp_ns=0):
    from geometry_msgs.msg import TransformStamped
    msg = TransformStamped()
    msg.header.stamp.sec = int(stamp_sec)
    msg.header.stamp.nanosec = int(stamp_ns)
    msg.transform.translation.x = float(x)
    msg.transform.rotation.w = 1.0
    return msg


def _make_mapper(buffer, **kwargs):
    from patrol_console.mapping3d import CloudMapper
    return CloudMapper(
        _StubNode(), '', '', 'map', lambda: buffer, **kwargs)


def test_point_cloud_uses_message_timestamp_not_latest():
    """运动中的点云必须按消息时间戳的位姿入图，而不是最新 TF。"""
    from builtin_interfaces.msg import Time as Stamp

    def resolver(target, source, when):
        # 最新位姿在 x=0，拍摄时刻位姿在 x=5
        return _tf(0.0 if when.nanoseconds == 0 else 5.0)

    mapper = _make_mapper(_StubBuffer(resolver), odom_frame='odom')
    stamp = Stamp(sec=100, nanosec=250_000_000)
    mapped = mapper._to_map(np.zeros((1, 3), dtype=np.float32), 'cam', stamp)
    assert np.allclose(mapped[0], [5.0, 0.0, 0.0])

    # 没有时间戳时才退回最新位姿
    mapped = mapper._to_map(np.zeros((1, 3), dtype=np.float32), 'cam', None)
    assert np.allclose(mapped[0], [0.0, 0.0, 0.0])


def test_point_cloud_falls_back_to_latest_map_odom_plus_stamped_odom():
    """精确时间戳查不到时：最新 map←odom × 消息时刻 odom←source。"""
    from builtin_interfaces.msg import Time as Stamp

    def resolver(target, source, when):
        if target == 'map' and source == 'cam':
            raise RuntimeError('extrapolation')
        if target == 'map' and source == 'odom':
            return _tf(1.0)
        if target == 'odom' and source == 'cam':
            if when.nanoseconds == 0:
                raise AssertionError('odom←cam 必须按消息时间戳查询')
            return _tf(2.0)
        raise RuntimeError('unexpected')

    buffer = _StubBuffer(resolver)
    mapper = _make_mapper(buffer, odom_frame='odom')
    stamp = Stamp(sec=100, nanosec=0)
    mapped = mapper._to_map(np.zeros((1, 3), dtype=np.float32), 'cam', stamp)
    assert np.allclose(mapped[0], [3.0, 0.0, 0.0])


def test_point_cloud_rejects_stale_latest_tf():
    """最后兜底的最新 TF 与消息时间差太大时跳过该帧，宁缺毋滥。"""
    from builtin_interfaces.msg import Time as Stamp

    def resolver(target, source, when):
        if when.nanoseconds != 0:
            raise RuntimeError('extrapolation')
        return _tf(7.0, stamp_sec=1.0)

    mapper = _make_mapper(_StubBuffer(resolver), odom_frame='')
    stamp = Stamp(sec=2, nanosec=0)
    assert mapper._to_map(
        np.zeros((1, 3), dtype=np.float32), 'cam', stamp) is None

    resolver_ok = lambda target, source, when: _tf(7.0, stamp_sec=1, stamp_ns=900_000_000)
    mapper_ok = _make_mapper(_StubBuffer(resolver_ok), odom_frame='')
    mapped = mapper_ok._to_map(
        np.zeros((1, 3), dtype=np.float32), 'cam', stamp)
    assert np.allclose(mapped[0], [7.0, 0.0, 0.0])


def test_height_filter_drops_ground_and_ceiling():
    mapper = _make_mapper(_StubBuffer(lambda *a: None),
                          min_z=0.08, max_z=2.0)
    xyz = np.array([[-0.015], [0.04], [0.2], [1.9], [2.3]], dtype=np.float32)
    xyz = np.hstack([np.zeros((5, 2), dtype=np.float32), xyz])
    keep = mapper._in_height(xyz)
    assert keep.tolist() == [False, False, True, True, False]
