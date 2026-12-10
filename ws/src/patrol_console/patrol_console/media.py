"""相机与栅格缓存：把高频 ROS 消息收敛成可安全读取的快照。

所有回调都在 rclpy 执行器线程里跑，读取方在 HTTP/巡检线程里跑；
每类缓存各用一把锁，避免两个线程同时操作同一个对象。
"""
import threading
import time

import cv2
from cv_bridge import CvBridge
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import Image


class MediaCache:
    def __init__(self, node, image_topic, map_topic, costmap_topic, plan_topic,
                 jpeg_quality=70, map_frame='map'):
        self.image_topic = image_topic
        self.map_topic = map_topic
        self.costmap_topic = costmap_topic
        self.plan_topic = plan_topic
        self.jpeg_quality = int(jpeg_quality)
        self.map_frame = map_frame

        self._node = node
        self._bridge = CvBridge()

        self._jpeg = None
        self._jpeg_time = 0.0
        self._jpeg_lock = threading.Lock()
        self._last_encode = 0.0

        self._grid = None
        self._grid_seq = 0
        self._grid_lock = threading.Lock()
        self._grid_logged = False

        self._costmap = None
        self._costmap_seq = 0
        self._costmap_lock = threading.Lock()
        self._costmap_logged = False

        self._plan = None
        self._plan_seq = 0
        self._plan_lock = threading.Lock()
        self._plan_logged = False

        map_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(
            Image, image_topic, self._image_cb, qos_profile_sensor_data)
        node.create_subscription(
            OccupancyGrid, map_topic, self._map_cb, map_qos)
        # nav2 的 /global_costmap/costmap 实际是 nav_msgs/OccupancyGrid
        node.create_subscription(
            OccupancyGrid, costmap_topic, self._costmap_cb, map_qos)
        node.create_subscription(Path, plan_topic, self._plan_cb, 10)

    # ==================== 相机 ====================
    def _image_cb(self, msg):
        now = time.time()
        if now - self._last_encode < 0.1:
            return
        self._last_encode = now
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            ok, buffer = cv2.imencode(
                '.jpg', frame,
                [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        except Exception:  # noqa: BLE001
            # 回调里抛异常会杀掉执行器线程，坏帧直接丢
            return
        if not ok:
            return
        with self._jpeg_lock:
            self._jpeg = buffer.tobytes()
            self._jpeg_time = now

    def latest_jpeg(self):
        with self._jpeg_lock:
            return self._jpeg

    def camera_alive(self, max_age=2.0):
        return (self._jpeg is not None
                and time.time() - self._jpeg_time < max_age)

    # ==================== 实时地图 ====================
    def _map_cb(self, msg):
        info = msg.info
        data = msg.data
        try:
            if hasattr(data, 'tobytes'):
                payload = data.tobytes()
            else:
                payload = bytes((int(value) & 0xFF) for value in data)
        except Exception as exc:  # noqa: BLE001
            self._node.get_logger().warn(f'地图数据转换失败：{exc}')
            return
        with self._grid_lock:
            self._grid_seq += 1
            self._grid = {
                'seq': self._grid_seq,
                'width': int(info.width),
                'height': int(info.height),
                'resolution': float(info.resolution),
                'origin': [float(info.origin.position.x),
                           float(info.origin.position.y), 0.0],
                'data': payload,
                'stamp': time.time(),
            }
            first = not self._grid_logged
            self._grid_logged = True
        if first:
            self._node.get_logger().info(
                f'收到实时地图 {info.width}×{info.height}'
                f'（话题 {self.map_topic}）')

    def map_grid(self, max_age=None):
        with self._grid_lock:
            grid = dict(self._grid) if self._grid else None
        if grid is None:
            return None
        if max_age is not None and time.time() - grid['stamp'] > max_age:
            return None
        return grid

    def clear_map_cache(self):
        """丢掉缓存的最新 /map 栅格（模式/仿真重启时必须调用）。"""
        with self._grid_lock:
            self._grid = None
            self._grid_seq = 0
            self._grid_logged = False

    # ==================== 代价地图 / 全局路线 ====================
    def _costmap_cb(self, msg):
        info = msg.info
        try:
            # OccupancyGrid 的 data 是 int8：-1 表示未知，转成字节后正好是 255
            payload = bytes(msg.data)
        except Exception as exc:  # noqa: BLE001
            self._node.get_logger().warn(f'代价地图数据转换失败：{exc}')
            return
        width = int(info.width)
        height = int(info.height)
        if width <= 0 or height <= 0 or len(payload) != width * height:
            return
        with self._costmap_lock:
            self._costmap_seq += 1
            self._costmap = {
                'seq': self._costmap_seq,
                'width': width,
                'height': height,
                'resolution': float(info.resolution),
                'origin': [float(info.origin.position.x),
                           float(info.origin.position.y), 0.0],
                'data': payload,
                'stamp': time.time(),
            }
            first = not self._costmap_logged
            self._costmap_logged = True
        if first:
            self._node.get_logger().info(
                f'收到全局代价地图 {width}×{height}（话题 {self.costmap_topic}）')

    def costmap_grid(self, max_age=5.0):
        with self._costmap_lock:
            grid = dict(self._costmap) if self._costmap else None
        if grid is None:
            return None
        if max_age is not None and time.time() - grid['stamp'] > max_age:
            return None
        return grid

    def costmap_info(self, max_age=3.0):
        """只给前端元信息（不含栅格数据），用于判断该不该刷新叠加图。"""
        grid = self.costmap_grid(max_age=max_age)
        if grid is None:
            return None
        return {
            'seq': grid['seq'],
            'stamp': round(grid['stamp'], 2),
            'age': round(time.time() - grid['stamp'], 2),
            'width': grid['width'],
            'height': grid['height'],
            'resolution': grid['resolution'],
            'origin': grid['origin'],
        }

    def _plan_cb(self, msg):
        poses = list(msg.poses)
        if not poses:
            return
        frame = (msg.header.frame_id or 'map').lstrip('/')
        step = max(1, len(poses) // 300)
        points = [[round(float(item.pose.position.x), 2),
                   round(float(item.pose.position.y), 2)]
                  for item in poses[::step]]
        tail = poses[-1].pose.position
        last = [round(float(tail.x), 2), round(float(tail.y), 2)]
        if points[-1] != last:
            points.append(last)
        with self._plan_lock:
            self._plan_seq += 1
            self._plan = {
                'seq': self._plan_seq,
                'frame': frame,
                'points': points,
                'stamp': time.time(),
            }
            first = not self._plan_logged
            self._plan_logged = True
        if first:
            self._node.get_logger().info(
                f'收到全局规划路线（话题 {self.plan_topic}，{len(points)} 个点）')

    def plan_snapshot(self, max_age=10.0):
        """导航中 Nav2 会持续重规划，这里返回最新一条路线。"""
        with self._plan_lock:
            plan = dict(self._plan) if self._plan else None
            if plan is not None:
                plan['points'] = list(plan['points'])
        if plan is None:
            return None
        if plan.get('frame') not in ('', self.map_frame):
            # 路线不在 map 坐标系时不画，避免叠加到错误位置
            return None
        if max_age is not None and time.time() - plan['stamp'] > max_age:
            return None
        plan['age'] = round(time.time() - plan['stamp'], 2)
        return plan

    def clear_plan_cache(self):
        with self._plan_lock:
            self._plan = None
            self._plan_seq = 0
            self._plan_logged = False

    def clear_costmap_cache(self):
        with self._costmap_lock:
            self._costmap = None
            self._costmap_seq = 0
            self._costmap_logged = False
