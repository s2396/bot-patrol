"""ROS 网关：把界面需要的 ROS 能力收敛成普通方法。

重构后本文件只做“绑定与门面”：
  - 解析参数与 Robot Profile
  - 维护 TF / IMU / AMCL 活性这类轻量状态
  - 把相机、地图、导航、语音、进程编排委托给独立模块

界面线程只通过这里访问 ROS，所有回调都跑在 rclpy 执行器线程里，
共享状态用锁保护，避免两个线程直接操作同一个对象。
"""
import math
import os
import subprocess
import threading
import time
from collections import deque
from datetime import datetime

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

from .media import MediaCache
from .mapping3d import CloudMapper, decode_cloud
from .navigation import NavigationClient
from .process_manager import ProcessManager
from .profile import ProfileError, RobotProfile, load_profile
from .speech import SpeechClient

# 一键回原点需要直接改仿真里的模型位姿（Gazebo Classic 的 SetModelState）。
# 没装 gazebo_msgs 时整个控制台仍要能用，所以降级成"仅发布初始位姿"。
try:
    from gazebo_msgs.msg import ModelState
    from gazebo_msgs.srv import SetModelState
except Exception:  # noqa: BLE001
    ModelState = None
    SetModelState = None

# 分区限速：Humble 的 controller_server 订阅 speed_limit（speed_limit_topic
# 默认值），按 percentage 缩放输出速度；本机 velocity_smoother 1.1.20 不支持该消息。
try:
    from nav2_msgs.msg import SpeedLimit
except Exception:  # noqa: BLE001
    SpeedLimit = None

# 与 patrol_bringup/launch/nav2.launch.py 中的 planner 参数保持一致
PLANNERS = [
    {'id': 'navfn', 'name': 'NavFn（Dijkstra）',
     'desc': '栅格最短路，稳定但贴障碍、路径折线多'},
    {'id': 'navfn_astar', 'name': 'NavFn（A*）',
     'desc': '与 NavFn 同算法族，搜索更快、容差更小'},
    {'id': 'smac', 'name': 'Smac 2D（A* + 平滑）',
     'desc': '考虑运动学约束并做路径平滑，绕障更自然'},
    {'id': 'theta', 'name': 'Theta*（任意角度）',
     'desc': '任意角度折线，障碍密集时更短更灵活'},
]

# 档案缺失时的最小回退：保证控制台仍能启动并给出明确提示
FALLBACK = {
    'base_frame': 'base_footprint',
    'map_frame': 'map',
    'odom_frame': 'odom',
    'image_topic': '/camera_sensor/image_raw',
    'imu_topic': '/imu',
    'map_topic': '/map',
    'costmap_topic': '/global_costmap/costmap',
    'plan_topic': '/plan',
    'speech_service': '/speech_text',
    'cmd_vel_topic': '/cmd_vel',
    'navigate_action': '/navigate_to_pose',
    'initial_pose_topic': '/initialpose',
    'amcl_pose_topic': '/amcl_pose',
    'scan_topic': '/scan',
    'odom_topic': '/odom',
    'depth_points_topic': '/depth_camera/points',
    'depth_frame': 'depth_camera_optical_frame',
    'gazebo_launch': 'patrol_bringup/gazebo.launch.py',
    'nav2_launch': 'patrol_bringup/nav2.launch.py',
    'slam_launch': 'patrol_bringup/slam.launch.py',
    'description_package': 'fishbot_robot',
    'sim_model': 'fishbot',
}


class Gateway(Node):
    def __init__(self):
        super().__init__('console_gateway')

        # ---------- 机器人档案 ----------
        self.declare_parameter('robot', 'fishbot')
        self.declare_parameter('robot_profile', '')
        self.robot_id = self.get_parameter(
            'robot').get_parameter_value().string_value or 'fishbot'
        profile_path = self.get_parameter(
            'robot_profile').get_parameter_value().string_value
        self._profile_error = ''
        try:
            self.profile = load_profile(self.robot_id, profile_path)
        except ProfileError as exc:
            self.profile = RobotProfile({}, '')
            self._profile_error = str(exc)
            self.get_logger().error(f'机器人档案加载失败：{exc}')
        self.profile_errors = self.profile.validate()
        for item in self.profile_errors:
            self.get_logger().warn(f'机器人档案校验：{item}')
        if self.profile.path:
            self.get_logger().info(
                f'机器人档案：{self.profile.id} ← {self.profile.path}')
        else:
            self.get_logger().warn(
                '未发现机器人档案，回退到内置 fishbot 默认值')

        # ---------- 接口映射 ----------
        self.base_frame = self._str(
            'base_frame', self.profile.frame('base_frame'),
            FALLBACK['base_frame'])
        self.map_frame = self._str(
            'map_frame', self.profile.frame('map_frame'),
            FALLBACK['map_frame'])
        self.odom_frame = self._str(
            'odom_frame', self.profile.frame('odom_frame'),
            FALLBACK['odom_frame'])
        self.image_topic = self._str(
            'image_topic', self.profile.topic('camera'),
            FALLBACK['image_topic'])
        self.imu_topic = self._str(
            'imu_topic', self.profile.topic('imu'), FALLBACK['imu_topic'])
        self.map_topic = self._str(
            'map_topic', self.profile.topic('map'), FALLBACK['map_topic'])
        self.costmap_topic = self._str(
            'costmap_topic', self.profile.topic('costmap'),
            FALLBACK['costmap_topic'])
        self.plan_topic = self._str(
            'plan_topic', self.profile.topic('plan'), FALLBACK['plan_topic'])
        self.speech_service = self._str(
            'speech_service', self.profile.topic('speech_service'),
            FALLBACK['speech_service'])
        self.cmd_vel_topic = self._str(
            'cmd_vel_topic', self.profile.motion_command(),
            FALLBACK['cmd_vel_topic'])
        self.navigate_action = self._str(
            'navigate_action', self.profile.topic('navigate_to_pose'),
            FALLBACK['navigate_action'])
        self.initial_pose_topic = self._str(
            'initial_pose_topic', self.profile.topic('initial_pose'),
            FALLBACK['initial_pose_topic'])
        self.amcl_pose_topic = self._str(
            'amcl_pose_topic', self.profile.topic('amcl_pose'),
            FALLBACK['amcl_pose_topic'])
        # 3D 建图：深度点云为可选接口，缺失时退回 2D 激光
        self.scan_topic = self._str(
            'scan_topic', self.profile.topic('scan'), FALLBACK['scan_topic'])
        self.odom_topic = self._str(
            'odom_topic', self.profile.topic('odom'), FALLBACK['odom_topic'])
        self.cloud_topic = self._str(
            'depth_points_topic', self.profile.topic('depth_points'),
            FALLBACK['depth_points_topic'])
        self.cloud_frame = self._str(
            'depth_frame', self.profile.frame('depth_frame'),
            FALLBACK['depth_frame'])
        self.scan_frame = self._str(
            'scan_frame', self.profile.frame('scan_frame') or self.profile.frame('scan'), '')
        # 3D LiDAR + 6DoF IMU（GICP/LIO 建图）；可选，缺失时不影响 2D/深度建图
        self.lidar3d_topic = self._str(
            'lidar3d_topic', self.profile.topic('lidar3d'), '/lidar3d/points')
        self.lidar3d_frame = self._str(
            'lidar3d_frame', self.profile.frame('lidar3d_frame'), 'lidar3d_link')
        self.imu_frame = self._str(
            'imu_frame', self.profile.frame('imu_frame'), 'imu_link')
        self.declare_parameter('lio_enabled', True)
        self.lio_enabled = self.get_parameter(
            'lio_enabled').get_parameter_value().bool_value
        self.declare_parameter('lio_map_topic', '/lidar3d/map')
        self.lio_map_topic = self.get_parameter(
            'lio_map_topic').get_parameter_value().string_value or '/lidar3d/map'
        self.declare_parameter('lio_odom_topic', '/lidar3d/odom')
        self.lio_odom_topic = self.get_parameter(
            'lio_odom_topic').get_parameter_value().string_value or '/lidar3d/odom'
        self.declare_parameter('map3d_voxel', 0.03)
        self.map3d_voxel = self.get_parameter(
            'map3d_voxel').get_parameter_value().double_value
        self.declare_parameter('map3d_max_range', 4.0)
        self.map3d_max_range = self.get_parameter(
            'map3d_max_range').get_parameter_value().double_value
        self.declare_parameter('map3d_min_interval', 0.25)
        self.map3d_min_interval = self.get_parameter(
            'map3d_min_interval').get_parameter_value().double_value
        self.declare_parameter('map3d_max_voxels', 600000)
        self.map3d_max_voxels = self.get_parameter(
            'map3d_max_voxels').get_parameter_value().integer_value
        # 有效障碍物高度带（map 坐标系，米）：滤掉地面与天花板/超高杂点
        self.declare_parameter('map3d_min_z', 0.08)
        self.map3d_min_z = self.get_parameter(
            'map3d_min_z').get_parameter_value().double_value
        self.declare_parameter('map3d_max_z', 2.5)
        self.map3d_max_z = self.get_parameter(
            'map3d_max_z').get_parameter_value().double_value

        motion = self.profile.motion()
        self.holonomic = bool(motion.get('holonomic', False))
        self.max_linear = float(motion.get('max_linear') or 0.25)
        self.max_angular = float(motion.get('max_angular') or 1.0)

        # ---------- 数据目录 ----------
        data_root = os.path.expanduser(self._str(
            'data_root', '', '~/bot'))
        self.data_root = data_root
        self.routes_dir = self._path_param('routes_dir', data_root, 'routes')
        self.images_dir = self._path_param(
            'images_dir', data_root, 'patrol_images')
        self.map_save_dir = self._path_param(
            'map_save_dir', data_root, 'maps')
        self.launch_log_dir = self._path_param(
            'launch_log_dir', data_root, 'logs')
        self.maps3d_dir = self._path_param(
            'maps3d_dir', data_root, 'maps3d')

        # ---------- 机器人参数与资产 ----------
        self.nav2_params = self._resolve_param(
            'nav2_params_file', self.profile.nav2_params())
        self.slam_params = self._resolve_param(
            'slam_params_file', self.profile.slam_params())
        self.world = self._resolve_param('world', self.profile.world())
        self.model_path = self.profile.resolve(
            self.profile.get('sim.model_path')) or ''
        self.map_yaml = self._resolve_param(
            'map_yaml', self.profile.factory_map())
        if not self.map_yaml and not self.profile.package:
            # 仅在任何档案都未找到的回退模式下，才尝试内置 fishbot 出厂图；
            # 已加载档案但没声明 factory_map 的机器人（如 go2）保持无地图，
            # 避免拼出 <description_package>/map/fishbot_map.yaml 之类的无效路径。
            try:
                self.map_yaml = os.path.join(
                    get_package_share_directory(FALLBACK['description_package']),
                    'map', 'fishbot_map.yaml')
            except Exception:  # noqa: BLE001
                self.map_yaml = ''
        # 导航模式实际使用的地图（控制台「地图库」选中后会被替换）
        self.nav_map = self.map_yaml if os.path.isfile(self.map_yaml) else ''

        self.description_package = self._str(
            'description_package', self.profile.description_package,
            FALLBACK['description_package'])
        self.gazebo_launch = self._str(
            'gazebo_launch', self.profile.bringup('gazebo'),
            FALLBACK['gazebo_launch'])
        self.nav2_launch = self._str(
            'nav2_launch', self.profile.bringup('nav2'),
            FALLBACK['nav2_launch'])
        self.slam_launch = self._str(
            'slam_launch', self.profile.bringup('slam'),
            FALLBACK['slam_launch'])

        self.builtin_points_file = self._str(
            'builtin_points_file', '', '')
        if not self.builtin_points_file:
            try:
                self.builtin_points_file = os.path.join(
                    get_package_share_directory('patrol_missions'),
                    'config', 'patrol_points.yaml')
            except Exception:  # noqa: BLE001
                self.builtin_points_file = ''

        # ---------- 仿真复位 ----------
        sim = self.profile.sim()
        home = sim.get('home', {}) or {}
        self.declare_parameter(
            'sim_model', str(sim.get('model') or FALLBACK['sim_model']))
        self.sim_model = (
            self.get_parameter('sim_model').get_parameter_value().string_value
            or str(sim.get('model') or FALLBACK['sim_model']))
        self.declare_parameter('home_x', float(home.get('x', 0.0)))
        self.declare_parameter('home_y', float(home.get('y', 0.0)))
        self.declare_parameter('home_z', float(home.get('z', 0.005)))
        self.declare_parameter('home_yaw', float(home.get('yaw', 0.0)))
        self.home_pose = (
            self.get_parameter('home_x').get_parameter_value().double_value,
            self.get_parameter('home_y').get_parameter_value().double_value,
            self.get_parameter('home_z').get_parameter_value().double_value,
            self.get_parameter('home_yaw').get_parameter_value().double_value,
        )

        # ---------- 控制台参数 ----------
        self.declare_parameter('enable_speech', True)
        self.enable_speech = self.get_parameter(
            'enable_speech').get_parameter_value().bool_value
        self.declare_parameter('max_retries', 2)
        self.max_retries = max(
            1, self.get_parameter('max_retries').get_parameter_value()
            .integer_value)
        self.declare_parameter('nav_timeout', 180.0)
        self.nav_timeout = max(
            10.0, self.get_parameter('nav_timeout').get_parameter_value()
            .double_value)
        self.declare_parameter('stall_timeout', 25.0)
        self.stall_timeout = max(
            5.0, self.get_parameter('stall_timeout').get_parameter_value()
            .double_value)
        self.declare_parameter('planner', 'navfn')
        self.planner = self.get_parameter(
            'planner').get_parameter_value().string_value

        self.declare_parameter('speed_limit_enabled', True)
        self.speed_limit_enabled = (
            SpeedLimit is not None
            and self.get_parameter('speed_limit_enabled')
            .get_parameter_value().bool_value)
        self.declare_parameter('outdoor_speed_ratio', 0.6)
        self.outdoor_speed_ratio = self.get_parameter(
            'outdoor_speed_ratio').get_parameter_value().double_value
        self.declare_parameter('indoor_margin', 1.6)
        self.indoor_margin = self.get_parameter(
            'indoor_margin').get_parameter_value().double_value

        self.declare_parameter('web_dir', '')
        self.web_dir = os.path.expanduser(
            self.get_parameter('web_dir').get_parameter_value().string_value)
        if not self.web_dir:
            self.web_dir = os.path.join(
                get_package_share_directory('patrol_console'), 'web')
        self.declare_parameter('host', '127.0.0.1')
        self.host = self.get_parameter(
            'host').get_parameter_value().string_value
        self.declare_parameter('port', 8080)
        self.port = self.get_parameter(
            'port').get_parameter_value().integer_value

        # ---------- 共享状态 ----------
        self._lock = threading.Lock()
        self._proc_lock = threading.RLock()
        self._pose = None
        self._localized = False
        self._tilt = None
        self._amcl_count = 0
        self._amcl_time = 0.0
        self._lio_lock = threading.Lock()
        self._lio_state = {
            'pose': None,
            'quat': None,
            'stamp': 0.0,
            'frames': 0,
            'map_points': 0,
            'map_stamp': 0.0,
        }
        self._lio_origins = deque(maxlen=6000)

        # ---------- ROS 接口 ----------
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, self.initial_pose_topic, 10)
        self._cmd_vel_pub = self.create_publisher(
            Twist, self.cmd_vel_topic, 10)

        self._clear_global = self.create_client(
            Empty, '/global_costmap/clear_entirely_global_costmap')
        self._clear_local = self.create_client(
            Empty, '/local_costmap/clear_entirely_local_costmap')
        # 懒创建：仿真没起来时不必占用一个永远等不到的服务
        self._reset_world_client = None
        self._model_state_client = None

        self.create_subscription(
            PoseWithCovarianceStamped, self.amcl_pose_topic,
            self._amcl_pose_cb, 10)
        from sensor_msgs.msg import Imu
        from rclpy.qos import qos_profile_sensor_data
        self.create_subscription(
            Imu, self.imu_topic, self._imu_cb, qos_profile_sensor_data)
        self.create_timer(0.2, self._tf_timer_cb)

        # 分区限速：周期发 speed_limit（相对话题，跟随节点命名空间）
        self._speed_limit_state = None
        self._speed_limit_pub = None
        if self.speed_limit_enabled:
            self._speed_limit_pub = self.create_publisher(
                SpeedLimit, 'speed_limit', 10)
            self.create_timer(1.0, self._speed_limit_cb)
        elif SpeedLimit is None:
            self.get_logger().warn(
                'nav2_msgs/SpeedLimit 不可用，分区限速已关闭')

        # ---------- 子模块 ----------
        self.media = MediaCache(
            self, self.image_topic, self.map_topic, self.costmap_topic,
            self.plan_topic, map_frame=self.map_frame)
        # 3D LiDAR LIO 地图/位姿（独立 map3d 坐标系，来自 lidar3d_lio_node）
        self.lio_ready = False
        try:
            from nav_msgs.msg import Odometry
            from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                                   ReliabilityPolicy)
            from sensor_msgs.msg import PointCloud2
            lio_qos = QoSProfile(
                depth=1,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.create_subscription(
                PointCloud2, self.lio_map_topic, self._lio_map_cb, lio_qos)
            self.create_subscription(
                Odometry, self.lio_odom_topic, self._lio_odom_cb, 50)
            self.lio_ready = True
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'3D LIO 话题订阅不可用：{exc}')

        # TF 缓冲在仿真复位时会被整体重建，所以通过取值函数按需获取
        self.cloud = CloudMapper(
            self, self.cloud_topic, self.scan_topic, self.map_frame,
            lambda: self._tf_buffer,
            voxel=self.map3d_voxel, max_range=self.map3d_max_range,
            min_interval=self.map3d_min_interval, cloud_frame=self.cloud_frame,
            scan_frame=self.scan_frame, max_voxels=self.map3d_max_voxels,
            base_frame=self.base_frame, odom_topic=self.odom_topic,
            min_z=self.map3d_min_z, max_z=self.map3d_max_z,
            odom_frame=self.odom_frame)
        self.nav = NavigationClient(
            self, self._cmd_vel_pub, self.navigate_action, self.map_frame,
            pose_getter=self.pose_snapshot)
        self.speech = SpeechClient(
            self, self.speech_service, self.enable_speech)
        self.proc = ProcessManager(
            self, self.robot_id, self.launch_log_dir,
            {'gazebo': self.gazebo_launch,
             'navigation': self.nav2_launch,
             'mapping': self.slam_launch},
            stop_motion=self.nav.publish_zero)

        os.makedirs(self.map_save_dir, exist_ok=True)
        os.makedirs(self.maps3d_dir, exist_ok=True)
        os.makedirs(self.launch_log_dir, exist_ok=True)

        self.proc.warn_stale()

        self.get_logger().info(
            f'控制台网关已启动：机器人 {self.profile.id or self.robot_id}'
            f'（{self.profile.label or "未命名"}），相机 {self.image_topic}，'
            f'导航 {self.navigate_action}，地图保存目录 {self.map_save_dir}')

    # ==================== 参数助手 ====================
    def _has_param(self, name):
        try:
            self.get_parameter(name)
            return True
        except Exception:  # noqa: BLE001
            return False

    def _str(self, name, profile_value, fallback):
        """参数非空优先，其次档案，最后内置回退。"""
        self.declare_parameter(name, '')
        value = self.get_parameter(name).get_parameter_value().string_value
        return str(value or profile_value or fallback)

    def _resolve_param(self, name, profile_value):
        self.declare_parameter(name, '')
        value = self.get_parameter(name).get_parameter_value().string_value
        if value:
            return os.path.abspath(os.path.expanduser(value))
        return profile_value or ''

    def _path_param(self, name, data_root, default_name):
        self.declare_parameter(name, '')
        value = self.get_parameter(name).get_parameter_value().string_value
        if value:
            return os.path.abspath(os.path.expanduser(value))
        return os.path.abspath(os.path.join(data_root, default_name))

    # ==================== 状态快照 ====================
    def status(self):
        with self._lock:
            pose = list(self._pose) if self._pose else None
            localized = self._localized
        return {
            'stamp': round(time.time(), 3),
            'pose': pose,
            'localized': localized,
            'tilt': self._tilt_snapshot(),
            'nav': self.nav.snapshot(),
            'costmap': self.media.costmap_info(max_age=3.0),
            'plan': self.media.plan_snapshot(max_age=10.0),
            'nav_ready': self.nav.server_ready(),
            'camera': self.media.camera_alive(),
            'camera_topic': self.image_topic,
            'mode': self.proc.mode,
            'mode_running': self.proc.mode_running(),
            'sim_running': self.proc.sim_running(),
            'max_retries': self.max_retries,
            'nav_timeout': self.nav_timeout,
            'stall_timeout': self.stall_timeout,
            'planner': self.planner,
            'nav_map': self.nav_map,
            'robot': self.profile.summary(),
            'profile_error': self._profile_error,
            'profile_errors': list(self.profile_errors),
            'speech': self.speech.snapshot(),
            'map3d': self.cloud.info(),
            'lio': self.lio_snapshot(),
            'sim_world': self.world_snapshot(),
        }

    def pose_snapshot(self):
        with self._lock:
            return (list(self._pose) if self._pose else None, self._localized)

    def nav_snapshot(self):
        return self.nav.snapshot()

    def lio_snapshot(self):
        with self._lio_lock:
            state = dict(self._lio_state)
            origins = len(self._lio_origins)
        now = time.time()
        age = (now - state['stamp']) if state['stamp'] else None
        map_age = (now - state['map_stamp']) if state['map_stamp'] else None
        running = self.proc.aux_running('lidar3d_lio')
        return {
            'enabled': bool(self.lio_enabled),
            'ready': bool(self.lio_ready),
            'running': bool(running),
            'alive': bool(age is not None and age < 2.0),
            'age': round(age, 2) if age is not None else None,
            'map_age': round(map_age, 2) if map_age is not None else None,
            'frames': int(state['frames']),
            'map_points': int(state['map_points']),
            'pose': state['pose'],
            'quat': state['quat'],
            'origins': origins,
            'points_topic': self.lidar3d_topic,
            'imu_topic': self.imu_topic,
            'map_topic': self.lio_map_topic,
        }

    def lio_trajectory(self):
        """返回 LIO 位姿轨迹（含安装高度 z），供 TSDF 法线朝向参考。"""
        with self._lio_lock:
            return [list(item) for item in self._lio_origins]

    def _reset_lio_state(self):
        with self._lio_lock:
            self._lio_state.update({
                'pose': None, 'quat': None, 'stamp': 0.0, 'frames': 0,
                'map_points': 0, 'map_stamp': 0.0})
            self._lio_origins.clear()

    def _lio_odom_cb(self, msg):
        try:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            now = time.time()
            with self._lio_lock:
                self._lio_state.update({
                    'pose': [round(p.x, 3), round(p.y, 3), round(p.z, 3),
                             round(yaw, 3)],
                    'quat': [round(q.x, 5), round(q.y, 5),
                             round(q.z, 5), round(q.w, 5)],
                    'stamp': now,
                    'frames': int(self._lio_state['frames']) + 1,
                })
                if not self._lio_origins:
                    self._lio_origins.append((p.x, p.y, p.z))
                else:
                    lx, ly, lz = self._lio_origins[-1]
                    dist2 = ((p.x - lx) ** 2 + (p.y - ly) ** 2 +
                             (p.z - lz) ** 2)
                    if dist2 >= 0.08 ** 2:
                        self._lio_origins.append((p.x, p.y, p.z))
        except Exception:  # noqa: BLE001
            pass

    def _lio_map_cb(self, msg):
        try:
            decoded = decode_cloud(msg)
            if decoded is None:
                return
            xyz, colors = decoded
            xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
            finite = np.isfinite(xyz).all(axis=1)
            if not finite.any():
                return
            if not finite.all():
                xyz = xyz[finite]
                colors = colors[finite] if colors is not None else None
            points = self.cloud.ingest_external(
                xyz, colors, source='lidar3d')
            info = self.cloud.voxels.info()
            with self._lio_lock:
                self._lio_state['map_points'] = int(info.get('voxels', 0))
                self._lio_state['map_stamp'] = time.time()
                if self._lio_state['frames'] == 0:
                    # 尚未收到 odom 时也要让 map 可见
                    self._lio_state['stamp'] = time.time()
                _ = points
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'3D LIO 地图处理失败：{exc}')

    # ==================== 监控 ====================
    def process_snapshot(self):
        snap = self.proc.process_snapshot()
        snap.update({
            'nav_ready': self.nav.server_ready(),
            'camera_alive': self.media.camera_alive(),
        })
        return snap

    def topic_snapshot(self):
        try:
            items = self.get_topic_names_and_types()
        except Exception:  # noqa: BLE001
            return []
        topics = []
        for name, types in sorted(items):
            if name.startswith('/rosout'):
                continue
            topics.append({'name': name, 'types': list(types)})
        return topics

    def node_snapshot(self):
        try:
            names = self.get_node_names_and_namespaces()
        except Exception:  # noqa: BLE001
            return []
        nodes = []
        for name, namespace in sorted(names):
            full = (namespace.rstrip('/') + '/' + name).replace('//', '/')
            if full.startswith('/_'):
                continue
            nodes.append(full)
        return nodes

    def param_snapshot(self):
        """设置页只读展示的参数快照。"""
        return {
            'robot': self.profile.id or self.robot_id,
            'robot_label': self.profile.label,
            'profile_path': self.profile.path,
            'profile_error': self._profile_error,
            'profile_errors': list(self.profile_errors),
            'base_frame': self.base_frame,
            'map_frame': self.map_frame,
            'image_topic': self.image_topic,
            'cmd_vel_topic': self.cmd_vel_topic,
            'navigate_action': self.navigate_action,
            'speech_service': self.speech_service,
            'enable_speech': self.enable_speech,
            'max_retries': self.max_retries,
            'nav_timeout': self.nav_timeout,
            'stall_timeout': self.stall_timeout,
            'data_root': self.data_root,
            'map_yaml': self.map_yaml,
            'nav2_params': self.nav2_params,
            'slam_params': self.slam_params,
            'world': self.world,
            'map_save_dir': self.map_save_dir,
            'launch_log_dir': self.launch_log_dir,
            'routes_dir': self.routes_dir,
            'images_dir': self.images_dir,
            'maps3d_dir': self.maps3d_dir,
            'scan_topic': self.scan_topic,
            'depth_points_topic': self.cloud_topic,
            'lidar3d_topic': self.lidar3d_topic,
            'lidar3d_frame': self.lidar3d_frame,
            'imu_frame': self.imu_frame,
            'lio_enabled': self.lio_enabled,
            'lio_map_topic': self.lio_map_topic,
            'lio_odom_topic': self.lio_odom_topic,
            'depth_frame': self.cloud_frame,
            'map3d_voxel': self.map3d_voxel,
            'map3d_max_range': self.map3d_max_range,
            'map3d_min_z': self.map3d_min_z,
            'map3d_max_z': self.map3d_max_z,
            'gazebo_launch': self.gazebo_launch,
            'slam_launch': self.slam_launch,
            'nav2_launch': self.nav2_launch,
            'planner': self.planner,
            'nav_map': self.nav_map,
            'host': self.host,
            'port': self.port,
            'holonomic': self.holonomic,
            'max_linear': self.max_linear,
            'max_angular': self.max_angular,
        }

    # ==================== 规划器 ====================
    def planner_snapshot(self):
        return {'active': self.planner, 'options': list(PLANNERS)}

    def set_planner(self, name):
        name = str(name or '').strip().lower()
        if name not in {item['id'] for item in PLANNERS}:
            raise ValueError(f'未知规划器：{name or "(空)"}')
        self.planner = name
        self.get_logger().info(f'全局规划器切换为 {name}（下次启动导航生效）')
        return name

    def set_navigation_map(self, path):
        """设置导航模式启动时使用的地图（来自控制台「地图库」）。"""
        path = str(path or '').strip()
        if path and os.path.isfile(path):
            self.nav_map = os.path.abspath(path)
            self.get_logger().info(f'导航地图已设为 {self.nav_map}')
        elif not path:
            self.nav_map = ''
        return self.nav_map

    def clear_costmaps(self, timeout=2.0):
        """清空全局/本地代价地图，常用于重试前清掉残留障碍。"""
        cleared = []
        for label, client in (('global', self._clear_global),
                              ('local', self._clear_local)):
            if not client.wait_for_service(timeout_sec=0.5):
                continue
            event = threading.Event()
            future = client.call_async(Empty.Request())
            future.add_done_callback(lambda _f, ev=event: ev.set())
            if event.wait(timeout):
                cleared.append(label)
        if cleared:
            self.get_logger().info(f'已清除代价地图：{", ".join(cleared)}')
        return cleared

    def log_tail(self, name='', lines=200):
        """读取 launch 日志尾部；name 为空时返回可用的日志文件列表。"""
        try:
            names = sorted(
                item for item in os.listdir(self.launch_log_dir)
                if item.endswith('.log'))
        except OSError:
            names = []
        payload = {'files': names, 'name': '', 'content': ''}
        if not name:
            if names:
                name = names[-1]
            else:
                return payload
        safe = os.path.basename(str(name))
        path = os.path.join(self.launch_log_dir, safe)
        if not os.path.isfile(path):
            return payload
        try:
            with open(path, 'r', encoding='utf-8', errors='replace') as fp:
                content = fp.readlines()[-max(10, int(lines)):]
        except OSError:
            content = []
        payload.update({'name': safe, 'content': ''.join(content)})
        return payload

    # ==================== 中止 / 急停 / 遥控 ====================
    def _publish_zero(self, duration=0.6):
        self.nav.publish_zero(duration)

    def abort_navigation(self, zero_duration=0.8):
        return self.nav.abort_navigation(zero_duration)

    def estop(self):
        """急停：零速保持 + 取消导航目标。"""
        self.nav.abort_navigation(zero_duration=1.0)
        return True, '已急停：零速保持并取消导航目标'

    def teleop(self, linear=0.0, angular=0.0):
        """手动遥控：直接发布运动指令（建图时驱动机器人用）。"""
        try:
            linear = max(-self.max_linear, min(self.max_linear, float(linear)))
            angular = max(-self.max_angular, min(self.max_angular,
                                                 float(angular)))
        except (TypeError, ValueError):
            raise ValueError('非法的速度值')
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self._cmd_vel_pub.publish(msg)
        return linear, angular

    # ==================== 定位 ====================
    def _imu_cb(self, msg):
        """记录横滚/俯仰角：机器人被撞翻或骑上障碍时能第一时间发现。"""
        quat = msg.orientation
        norm = math.sqrt(quat.x ** 2 + quat.y ** 2 + quat.z ** 2 + quat.w ** 2)
        if norm < 1e-6:
            return
        x, y, z, w = quat.x / norm, quat.y / norm, quat.z / norm, quat.w / norm
        sin_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
        pitch = math.degrees(math.asin(sin_pitch))
        roll = math.degrees(math.atan2(
            2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
        with self._lock:
            self._tilt = {'roll': round(roll, 1), 'pitch': round(pitch, 1),
                          'stamp': time.time()}

    def _tilt_snapshot(self):
        with self._lock:
            tilt = dict(self._tilt) if self._tilt else None
        if not tilt:
            return {'roll': 0.0, 'pitch': 0.0, 'tilted': False, 'age': None}
        age = time.time() - tilt['stamp']
        return {
            'roll': tilt['roll'],
            'pitch': tilt['pitch'],
            'tilted': bool(age < 2.0 and max(abs(tilt['roll']),
                                             abs(tilt['pitch'])) > 20.0),
            'age': round(age, 2),
        }

    def _tf_timer_cb(self):
        transform = None
        localized = False
        for parent in (self.map_frame, 'odom'):
            try:
                transform = self._tf_buffer.lookup_transform(
                    parent, self.base_frame, Time())
                localized = parent == self.map_frame
                break
            except Exception:  # noqa: BLE001
                continue
        if transform is None:
            return
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z))
        with self._lock:
            self._pose = [round(translation.x, 3), round(translation.y, 3),
                          round(yaw, 3)]
            self._localized = localized

    # ==================== 分区限速 ====================
    def _speed_limit_cb(self):
        """跑出房间（或靠近门洞）就自动降速。

        回调里的异常会一路抛到 SingleThreadedExecutor.spin() 并把 spinner
        线程整条干掉，所以这里必须自己兜住。
        """
        try:
            pose, _localized = self.pose_snapshot()
            if pose is None or self._speed_limit_pub is None:
                return
            inside = (abs(pose[0]) <= self.indoor_margin
                      and abs(pose[1]) <= self.indoor_margin)
            ratio = 1.0 if inside else float(self.outdoor_speed_ratio)
            msg = SpeedLimit()
            # nav2_msgs/SpeedLimit 的字段随版本不同：
            #   旧版：float64 percentage
            #   新版：Header header + bool percentage + float64 speed_limit
            if hasattr(msg, 'speed_limit'):
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.percentage = True
                msg.speed_limit = float(ratio * 100.0)
            else:
                msg.percentage = float(ratio)
            self._speed_limit_pub.publish(msg)
            if ratio != self._speed_limit_state:
                self._speed_limit_state = ratio
                label = '室内 100%' if inside else f'室外 {ratio * 100:.0f}%'
                self.get_logger().info(
                    f'限速切换：{label}（位姿 {pose[0]:.2f}, {pose[1]:.2f}）')
        except Exception as exc:  # noqa: BLE001
            self._speed_limit_pub = None
            self.get_logger().warn(f'分区限速不可用，已关闭：{exc}')

    def set_initial_pose(self, x, y, yaw, tight=False):
        """发布初始位姿。tight=True 用很小的协方差（复位后位姿精确已知）。"""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        msg.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        covariance = [0.0] * 36
        if tight:
            covariance[0] = 0.01
            covariance[7] = 0.01
            covariance[35] = 0.0025
        else:
            covariance[0] = 0.25
            covariance[7] = 0.25
            covariance[35] = 0.0685
        msg.pose.covariance = covariance
        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self._initial_pose_pub.publish(msg)
            time.sleep(0.05)
        self.get_logger().info(
            f'发布初始位姿：({x:.2f}, {y:.2f}, {yaw:.2f})'
            f'{"（紧先验）" if tight else ""}')
        return True

    def _amcl_pose_cb(self, _msg):
        self._amcl_count += 1
        self._amcl_time = time.time()

    def localization_info(self):
        pose, localized = self.pose_snapshot()
        age = (time.time() - self._amcl_time) if self._amcl_time else None
        return {
            'localized': localized,
            'pose': pose,
            'amcl_msgs': self._amcl_count,
            'amcl_age': round(age, 2) if age is not None else None,
        }

    def map_bounds(self):
        """当前 /map 覆盖的世界坐标范围 (x0, y0, x1, y1)，没有就是 None。"""
        grid = self.media.map_grid()
        if not grid:
            return None
        res = grid['resolution']
        x0, y0 = grid['origin'][0], grid['origin'][1]
        return (x0, y0, x0 + grid['width'] * res, y0 + grid['height'] * res)

    def pose_in_map(self, pose, margin=0.5):
        """位姿是否落在地图范围内（留 margin 米余量）。"""
        bounds = self.map_bounds()
        if bounds is None or pose is None:
            return True
        x0, y0, x1, y1 = bounds
        return (x0 - margin <= pose[0] <= x1 + margin
                and y0 - margin <= pose[1] <= y1 + margin)

    def wait_for_localization(self, timeout=3.0):
        """出发前先确认 AMCL 已经真的在工作。"""
        start = self._amcl_count
        deadline = time.time() + timeout
        while time.time() < deadline and self._amcl_count == start:
            time.sleep(0.1)
        pose, localized = self.pose_snapshot()
        if not localized or pose is None:
            return False, '当前未定位：先「回到原点」或在地图上设置初始位姿'
        if not self.pose_in_map(pose):
            bounds = self.map_bounds()
            return False, (
                f'定位已跑飞：位姿 ({pose[0]:.2f}, {pose[1]:.2f}) 在地图范围外'
                f'（地图 x {bounds[0]:.2f}~{bounds[2]:.2f}，'
                f'y {bounds[1]:.2f}~{bounds[3]:.2f}），'
                f'先「回到原点」再开始巡检')
        if self._amcl_count == start:
            self.set_initial_pose(pose[0], pose[1], pose[2], tight=True)
            time.sleep(0.4)
            return True, f'定位静默，已按当前估计对齐（{pose[0]:.2f}, {pose[1]:.2f}）'
        return True, f'定位就绪（{pose[0]:.2f}, {pose[1]:.2f}, {pose[2]:.2f}）'

    # ==================== 导航 ====================
    def send_goal(self, x, y, yaw):
        return self.nav.send_goal(x, y, yaw)

    def cancel_goal(self):
        return self.nav.cancel_goal()

    def navigate_and_wait(self, x, y, yaw, stop_event=None, timeout=None,
                          stall_timeout=None, skip_event=None):
        return self.nav.navigate_and_wait(
            x, y, yaw, stop_event=stop_event, timeout=timeout,
            stall_timeout=stall_timeout, skip_event=skip_event)

    # ==================== 相机 / 地图 ====================
    def latest_jpeg(self):
        return self.media.latest_jpeg()

    def capture_image(self, tag, save_dir, index, quality=90):
        jpeg = self.media.latest_jpeg()
        if jpeg is None:
            return None
        os.makedirs(save_dir, exist_ok=True)
        safe_tag = str(tag).replace('/', '_')
        filename = f'{index:03d}_{safe_tag}_{datetime.now():%Y%m%d_%H%M%S}.jpg'
        path = os.path.join(save_dir, filename)
        with open(path, 'wb') as fp:
            fp.write(jpeg)
        return path

    def map_grid(self, max_age=None):
        return self.media.map_grid(max_age=max_age)

    def clear_map_cache(self):
        self.media.clear_map_cache()

    def costmap_grid(self, max_age=5.0):
        return self.media.costmap_grid(max_age=max_age)

    def costmap_info(self, max_age=3.0):
        return self.media.costmap_info(max_age=max_age)

    def plan_snapshot(self, max_age=10.0):
        return self.media.plan_snapshot(max_age=max_age)

    # ==================== 语音 ====================
    def speak(self, text, timeout=20.0):
        return self.speech.speak(text, timeout=timeout)

    # ==================== 地图保存 ====================
    def save_map(self, name):
        """把当前 /map 落成 yaml + pgm；同名地图先备份，失败可恢复。"""
        os.makedirs(self.map_save_dir, exist_ok=True)
        raw_name = str(name or '').strip()
        safe_name = ''.join(
            char for char in raw_name if char.isalnum() or char in '-_') or 'map'
        if raw_name and safe_name != raw_name:
            self.get_logger().warn(
                f'地图名 {raw_name!r} 含不支持的字符，按 {safe_name!r} 保存')
        base = os.path.join(self.map_save_dir, safe_name)
        yaml_path = base + '.yaml'
        pgm_path = base + '.pgm'

        if self.media.map_grid(max_age=10.0) is None:
            self.get_logger().warn(
                '保存地图时近 10 秒内没有收到 /map，map_saver 可能等不到数据')

        try:
            sim_time = bool(
                self.get_parameter('use_sim_time').get_parameter_value()
                .bool_value)
        except Exception:  # noqa: BLE001
            sim_time = False
        use_sim_time = 'true' if sim_time else 'false'
        command = [
            'ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base,
            '--ros-args', '-p', f'use_sim_time:={use_sim_time}',
        ]

        stamp = int(time.time() * 1000)
        backups = []
        for path in (yaml_path, pgm_path):
            if os.path.exists(path):
                bak = f'{path}.bak{stamp}'
                try:
                    os.replace(path, bak)
                    backups.append((path, bak))
                except OSError as exc:  # noqa: BLE001
                    self.get_logger().error(f'备份旧地图失败：{exc}')
                    self._restore_map_backups(backups)
                    return False, f'备份旧地图失败：{exc}', None

        last_error = ''
        saved = False
        for attempt in range(2):
            try:
                result = subprocess.run(
                    command, capture_output=True, text=True, timeout=45)
            except subprocess.TimeoutExpired:
                last_error = '保存地图超时（/map 可能没有在发布）'
                continue
            except Exception as exc:  # noqa: BLE001
                last_error = f'保存地图失败：{exc}'
                break
            if result.returncode == 0 \
                    and os.path.exists(yaml_path) and os.path.exists(pgm_path):
                saved = True
                break
            detail = (result.stderr or result.stdout or '').strip().splitlines()
            last_error = detail[-1] if detail else 'map_saver_cli 执行失败'
            self.get_logger().warn(
                f'保存地图失败（第 {attempt + 1} 次，{safe_name}）：{last_error}')
            time.sleep(1.0)

        if not saved:
            for path in (yaml_path, pgm_path):
                if os.path.exists(path):
                    os.remove(path)
            self._restore_map_backups(backups)
            self.get_logger().error(f'地图保存失败（{safe_name}）：{last_error}')
            return False, last_error or '保存地图失败', None

        # map_saver 默认写 free_thresh: 0.25，而未知区域像素是 205：
        # (255-205)/255 = 0.196 < 0.25 会被 nav2_map_server 当成 FREE，
        # 漏扫房间就悄悄变成可通行区域。写回 0.196 并补上归属标识。
        try:
            self._annotate_map_yaml(yaml_path)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'地图元数据修正失败（不影响图片）：{exc}')
        for _path, bak in backups:
            try:
                os.remove(bak)
            except OSError:
                pass
        self.get_logger().info(f'地图已保存：{yaml_path}')
        return True, '地图已保存', yaml_path

    def _annotate_map_yaml(self, yaml_path):
        with open(yaml_path, 'r', encoding='utf-8') as fp:
            meta = yaml.safe_load(fp) or {}
        meta['mode'] = 'trinary'
        meta['free_thresh'] = 0.196
        meta.setdefault('occupied_thresh', 0.65)
        meta['robot'] = self.profile.id or self.robot_id
        world = os.path.basename(self.world) if self.world else ''
        if world:
            meta['world'] = world
        tmp = f'{yaml_path}.tmp'
        with open(tmp, 'w', encoding='utf-8') as fp:
            yaml.safe_dump(meta, fp, sort_keys=False, allow_unicode=True)
        os.replace(tmp, yaml_path)

    @staticmethod
    def _restore_map_backups(backups):
        for path, bak in backups:
            if os.path.exists(bak):
                try:
                    os.replace(bak, path)
                except OSError:
                    pass

    # ==================== 建图/导航模式 ====================
    def start_mode(self, mode):
        if mode not in ('mapping', 'navigation'):
            raise ValueError(f'未知模式：{mode}')
        if mode == 'mapping':
            # 新一局建图必须从空图开始（2D 栅格与 3D 点云一并清掉）
            self.clear_map_cache()
            self.cloud.reset()
            self._reset_lio_state()
            extra = []
            if self.slam_params:
                extra.append(f'slam_params_file:={self.slam_params}')
        else:
            if not self.nav_map or not os.path.isfile(self.nav_map):
                return False, '尚未加载导航地图：请先到「地图库」加载一张与当前场地匹配的地图'
            self.clear_map_cache()
            extra = ['use_rviz:=false', f'planner:={self.planner}',
                     f'map:={self.nav_map}']
            if self.nav2_params:
                extra.append(f'params_file:={self.nav2_params}')
            if not self.proc.sim_running():
                self.get_logger().warn(
                    '仿真未运行，Nav2 可能无法获取 /scan 与 TF')
        ok, message = self.proc.start_mode(mode, extra)
        if ok and mode == 'mapping':
            lio_ok, lio_msg = self._start_lio()
            if lio_ok:
                message = f'{message}；{lio_msg}'
            else:
                self.get_logger().warn(f'3D LIO 启动失败：{lio_msg}')
        if ok and mode == 'navigation':
            message = f'{message}（{self.planner}）'
        return ok, message

    def _start_lio(self):
        if not self.lio_enabled or not self.lio_ready:
            return False, '3D LIO 未启用'
        try:
            sim_time = 'true' if self.get_parameter(
                'use_sim_time').get_parameter_value().bool_value else 'false'
        except Exception:  # noqa: BLE001
            sim_time = 'true'
        extra = [
            f'points_topic:={self.lidar3d_topic}',
            f'imu_topic:={self.imu_topic}',
            f'sensor_frame:={self.lidar3d_frame}',
            f'imu_frame:={self.imu_frame}',
            f'use_sim_time:={sim_time}',
        ]
        return self.proc.start_aux(
            'lidar3d_lio', 'patrol_console/lidar3d_lio.launch.py', extra,
            log_name='lio')

    def stop_mode(self):
        ok, message = self.proc.stop_mode()
        # 停止后必须丢缓存，否则页面会继续显示上一张图
        self.clear_map_cache()
        self.media.clear_costmap_cache()
        self.media.clear_plan_cache()
        return ok, message

    # ==================== 仿真 ====================
    def _worlds_dir(self):
        """仿真世界目录：优先取 patrol_bringup/world，退回当前世界所在目录。"""
        try:
            directory = os.path.join(
                get_package_share_directory('patrol_bringup'), 'world')
        except Exception:  # noqa: BLE001
            directory = os.path.dirname(self.world) if self.world else ''
        return directory if directory and os.path.isdir(directory) else ''

    def _world_registry(self):
        """读取 worlds.yaml 清单与目录下的 *.world，返回 (目录, 文件列表, 元信息)。"""
        directory = self._worlds_dir()
        if not directory:
            return '', [], {}
        meta_by_file = {}
        order = []
        registry = os.path.join(directory, 'worlds.yaml')
        if os.path.isfile(registry):
            try:
                with open(registry, 'r', encoding='utf-8') as fp:
                    data = yaml.safe_load(fp) or {}
                for item in data.get('worlds') or []:
                    if not isinstance(item, dict):
                        continue
                    file = os.path.basename(str(item.get('file') or '').strip())
                    if not file:
                        continue
                    meta_by_file[file] = item
                    order.append(file)
            except (OSError, yaml.YAMLError) as exc:
                self.get_logger().warn(f'仿真场景清单解析失败：{exc}')
        try:
            files = sorted(
                name for name in os.listdir(directory)
                if name.endswith('.world') and not name.startswith('.'))
        except OSError:
            files = []
        for name in files:
            if name not in order:
                order.append(name)
        files = [
            name for name in order
            if os.path.isfile(os.path.join(directory, name))
        ]
        return directory, files, meta_by_file

    def list_worlds(self):
        """可供控制台选择的仿真场景列表（供建图页选择器使用）。"""
        directory, files, meta_by_file = self._world_registry()
        if not directory:
            return []
        current = os.path.abspath(self.world or '')
        items = []
        for file in files:
            path = os.path.join(directory, file)
            meta = meta_by_file.get(file, {})
            items.append({
                'file': file,
                'name': str(meta.get('name') or os.path.splitext(file)[0]),
                'desc': str(meta.get('desc') or ''),
                'size': str(meta.get('size') or ''),
                'badges': list(meta.get('badges') or []),
                'active': os.path.abspath(path) == current,
            })
        return items

    def world_snapshot(self):
        """当前生效的仿真场景摘要（随 status 下发，供界面显示）。"""
        directory, _, meta_by_file = self._world_registry()
        file = os.path.basename(self.world) if self.world else ''
        meta = meta_by_file.get(file, {})
        return {
            'file': file,
            'name': str(meta.get('name') or (
                os.path.splitext(file)[0] if file else '')),
            'desc': str(meta.get('desc') or ''),
            'size': str(meta.get('size') or ''),
            'badges': list(meta.get('badges') or []),
            'path': self.world,
        }

    def resolve_world(self, name):
        """把场景文件名 / 场景名解析成 patrol_bringup/world 下的绝对路径。"""
        name = os.path.basename(str(name or '').strip())
        if not name:
            return self.world
        _, files, meta_by_file = self._world_registry()
        directory = self._worlds_dir()
        for file in files:
            meta = meta_by_file.get(file, {})
            names = {
                file,
                os.path.splitext(file)[0],
                str(meta.get('name') or ''),
            }
            if name in names:
                return os.path.join(directory, file)
        raise ValueError(f'未知仿真场景：{name}')

    def start_simulation(self, gui=True, world=''):
        if self.proc.sim_running():
            return False, '仿真已在运行：请先停止仿真再切换场景'
        if world:
            try:
                path = self.resolve_world(world)
            except ValueError as exc:
                return False, str(exc)
            if path and path != self.world:
                self.world = path
                self.get_logger().info(f'仿真场景切换为 {path}')
        extra = [f'gui:={"true" if gui else "false"}', 'use_rviz:=false']
        if self.world:
            extra.append(f'world:={self.world}')
        if self.model_path:
            extra.append(f'model:={self.model_path}')
        ok, message = self.proc.start_simulation(extra)
        if ok:
            self.reset_tf_buffer()
        return ok, message

    def stop_simulation(self):
        ok, message = self.proc.stop_simulation()
        self.clear_map_cache()
        return ok, message

    # ==================== 一键回原点 ====================
    def _call_service(self, client, request, timeout=3.0):
        """同步调用服务：只等回包，不依赖 service_is_ready。"""
        event = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _f, ev=event: ev.set())
        if not event.wait(timeout):
            return None
        try:
            return future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'服务调用失败：{exc}')
            return None

    def _reset_gazebo_world(self, timeout=3.0):
        """/reset_world 由 libgazebo_ros_init 提供，比 SetModelState 可靠。"""
        if self._reset_world_client is None:
            self._reset_world_client = self.create_client(
                Empty, '/reset_world')
        if self._call_service(self._reset_world_client, Empty.Request(),
                              timeout) is None:
            return False, '/reset_world 无响应'
        return True, '已把机器人移回初始位姿'

    def _set_model_pose(self, timeout=3.0):
        """精确把模型摆到 home 位姿（需要世界里额外加载了 SetModelState）。"""
        if SetModelState is None or ModelState is None:
            return False, '缺少 gazebo_msgs，无法精确设置模型位姿'
        if self._model_state_client is None:
            self._model_state_client = self.create_client(
                SetModelState, '/gazebo/set_model_state')
        x, y, z, yaw = self.home_pose
        state = ModelState()
        state.model_name = self.sim_model
        state.reference_frame = 'world'
        state.pose.position.x = float(x)
        state.pose.position.y = float(y)
        state.pose.position.z = float(z)
        state.pose.orientation.z = math.sin(float(yaw) / 2.0)
        state.pose.orientation.w = math.cos(float(yaw) / 2.0)
        state.twist = Twist()
        request = SetModelState.Request()
        request.model_state = state
        result = self._call_service(self._model_state_client, request, timeout)
        if result is None:
            return False, '/gazebo/set_model_state 无响应'
        if not result.success:
            return False, f'复位被 Gazebo 拒绝：{result.status_message}'
        return True, '已把机器人移回原点'

    def _move_model_home(self, timeout=3.0):
        ok, message = self._reset_gazebo_world(timeout)
        if ok:
            return True, message
        return self._set_model_pose(timeout)

    def reset_tf_buffer(self):
        """丢掉 TF 缓存，重建监听（仿真时间倒退后旧数据会全部被拒收）。"""
        with self._lock:
            listener, self._tf_listener = self._tf_listener, None
            if listener is not None:
                for attr in ('tf_sub', 'tf_static_sub'):
                    sub = getattr(listener, attr, None)
                    if sub is not None:
                        try:
                            self.destroy_subscription(sub)
                        except Exception:  # noqa: BLE001
                            pass
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)

    def reset_to_home(self):
        """强制复位：停速度 → 瞬移回原点 → 重置定位估计 → 清代价地图。"""
        if not self.proc.sim_running() and self.pose_snapshot()[0] is None:
            return False, '仿真未运行：先启动仿真再复位'
        if self.nav.active():
            self.cancel_goal()
        for _ in range(3):
            self._cmd_vel_pub.publish(Twist())
            time.sleep(0.05)
        ok, message = self._move_model_home()
        if not ok:
            return False, message
        # reset_world 会把仿真时间拨回 0，旧 TF 立刻变成「未来数据」
        self.reset_tf_buffer()
        time.sleep(0.4)
        self.set_initial_pose(
            self.home_pose[0], self.home_pose[1], self.home_pose[3],
            tight=True)
        # AMCL 用「当时的 odom」换算 map→odom，等 odom 刷新后再补发一次
        time.sleep(0.6)
        self.set_initial_pose(
            self.home_pose[0], self.home_pose[1], self.home_pose[3],
            tight=True)
        self.clear_costmaps()
        x, y, _z, yaw = self.home_pose
        return True, f'{message}，定位估计已重置为（{x:.2f}, {y:.2f}, {yaw:.2f}）'

    def restart_mapping(self):
        """建图已经画花了：停 slam → 复位回原点 → 重新开始建图。"""
        with self._proc_lock:
            self.stop_mode()
            ok, message = self.reset_to_home()
            if not ok:
                return False, message
            started, start_message = self.start_mode('mapping')
            if not started:
                return False, start_message
            return True, f'{message}；{start_message}'
