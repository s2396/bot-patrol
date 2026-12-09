"""ROS 网关：把界面需要的 ROS 能力收敛成普通方法。

界面线程只通过这里访问 ROS，所有回调都跑在 rclpy 执行器线程里，
共享状态用锁保护，避免两个线程直接操作同一个对象。
"""
import math
import os
import signal
import subprocess
import threading
import time
from datetime import datetime

import cv2
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import Image, Imu
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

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

# 与 fishbot_description/launch/nav2.launch.py 中的 planner 参数保持一致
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

try:
    from fishbot_patrol.srv import SpeechText
except Exception:  # noqa: BLE001
    SpeechText = None

NAV_RESULT = {
    GoalStatus.STATUS_SUCCEEDED: 'succeeded',
    GoalStatus.STATUS_CANCELED: 'canceled',
    GoalStatus.STATUS_ABORTED: 'aborted',
}


class Gateway(Node):
    def __init__(self):
        super().__init__('console_gateway')

        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('image_topic', '/camera_sensor/image_raw')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('speech_service', '/speech_text')
        self.declare_parameter('enable_speech', True)
        # IMU：用于判断机器人是否被撞翻/倾斜（倾斜后 2D 激光平面不再水平，
        # 建图必然漂移并冒出黑点，界面要能直接提示）
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('max_retries', 2)
        # 单个巡检点的导航总时限，以及“原地不动”多久判定卡住（秒）
        self.declare_parameter('nav_timeout', 180.0)
        self.declare_parameter('stall_timeout', 25.0)
        self.declare_parameter('map_save_dir', '~/chapt6/maps')
        self.declare_parameter('launch_log_dir', '~/chapt6/logs')
        # 写法：'包名/launch文件'，只写文件名时用 description_package
        self.declare_parameter('nav2_launch', 'fishbot_description/nav2.launch.py')
        self.declare_parameter('slam_launch', 'patrol_console/slam.launch.py')
        self.declare_parameter(
            'gazebo_launch', 'fishbot_description/gazebo.launch.py')
        self.declare_parameter('description_package', 'fishbot_description')
        # 全局规划器：navfn / navfn_astar / smac / theta，启动导航时传给 launch
        self.declare_parameter('planner', 'navfn')
        # 一键回原点：要搬动的 Gazebo 模型名，以及"原点"在世界坐标系下的位姿。
        # 必须与 gazebo.launch.py 的 spawn 位姿、AMCL 的 initial_pose 保持一致，
        # 否则复位后仍会认为机器人在别处。
        self.declare_parameter('sim_model', 'fishbot')
        self.declare_parameter('home_x', 0.0)
        self.declare_parameter('home_y', 0.0)
        self.declare_parameter('home_z', 0.005)
        self.declare_parameter('home_yaw', 0.0)
        # 分区限速：室内 margin 之外（屋外、门洞附近）按比例降速。
        # 屋外只剩墙面特征，AMCL 横向会漂，全速跟路径容易贴死在墙上。
        self.declare_parameter('speed_limit_enabled', True)
        self.declare_parameter('outdoor_speed_ratio', 0.6)
        self.declare_parameter('indoor_margin', 1.6)
        # 以下为控制台资源路径与服务端口
        self.declare_parameter('costmap_topic', '/global_costmap/costmap')
        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('builtin_points_file', '')
        self.declare_parameter('routes_dir', '~/chapt6/routes')
        self.declare_parameter('images_dir', '~/chapt6/patrol_images')
        self.declare_parameter('web_dir', '')
        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('port', 8080)

        self.base_frame = self.get_parameter(
            'base_frame').get_parameter_value().string_value
        self.image_topic = self.get_parameter(
            'image_topic').get_parameter_value().string_value
        self.map_topic = self.get_parameter(
            'map_topic').get_parameter_value().string_value
        self.costmap_topic = self.get_parameter(
            'costmap_topic').get_parameter_value().string_value
        self.plan_topic = self.get_parameter(
            'plan_topic').get_parameter_value().string_value
        self.imu_topic = self.get_parameter(
            'imu_topic').get_parameter_value().string_value
        self.speech_service = self.get_parameter(
            'speech_service').get_parameter_value().string_value
        self.enable_speech = self.get_parameter(
            'enable_speech').get_parameter_value().bool_value
        self.max_retries = max(
            1, self.get_parameter('max_retries').get_parameter_value().integer_value)
        self.nav_timeout = max(
            10.0, self.get_parameter('nav_timeout').get_parameter_value().double_value)
        self.stall_timeout = max(
            5.0, self.get_parameter('stall_timeout').get_parameter_value().double_value)
        self.map_save_dir = os.path.expanduser(
            self.get_parameter('map_save_dir').get_parameter_value().string_value)
        self.launch_log_dir = os.path.expanduser(
            self.get_parameter('launch_log_dir').get_parameter_value().string_value)
        self.nav2_launch = self.get_parameter(
            'nav2_launch').get_parameter_value().string_value
        self.slam_launch = self.get_parameter(
            'slam_launch').get_parameter_value().string_value
        self.gazebo_launch = self.get_parameter(
            'gazebo_launch').get_parameter_value().string_value
        self.description_package = self.get_parameter(
            'description_package').get_parameter_value().string_value
        self.planner = self.get_parameter(
            'planner').get_parameter_value().string_value
        self.sim_model = self.get_parameter(
            'sim_model').get_parameter_value().string_value
        self.home_pose = (
            self.get_parameter('home_x').get_parameter_value().double_value,
            self.get_parameter('home_y').get_parameter_value().double_value,
            self.get_parameter('home_z').get_parameter_value().double_value,
            self.get_parameter('home_yaw').get_parameter_value().double_value,
        )
        self.speed_limit_enabled = (
            SpeedLimit is not None
            and self.get_parameter('speed_limit_enabled').get_parameter_value().bool_value)
        self.outdoor_speed_ratio = self.get_parameter(
            'outdoor_speed_ratio').get_parameter_value().double_value
        self.indoor_margin = self.get_parameter(
            'indoor_margin').get_parameter_value().double_value

        self.map_yaml = os.path.expanduser(
            self.get_parameter('map_yaml').get_parameter_value().string_value)
        if not self.map_yaml:
            self.map_yaml = os.path.join(
                get_package_share_directory(self.description_package),
                'map', 'fishbot_map.yaml')
        # 导航模式实际使用的地图（控制台「地图库」选中后会被替换）
        self.nav_map = self.map_yaml if os.path.isfile(self.map_yaml) else ''
        self.builtin_points_file = os.path.expanduser(
            self.get_parameter('builtin_points_file').get_parameter_value().string_value)
        if not self.builtin_points_file:
            self.builtin_points_file = os.path.join(
                get_package_share_directory('fishbot_patrol'),
                'config', 'patrol_points.yaml')
        self.routes_dir = os.path.expanduser(
            self.get_parameter('routes_dir').get_parameter_value().string_value)
        self.images_dir = os.path.expanduser(
            self.get_parameter('images_dir').get_parameter_value().string_value)
        self.web_dir = os.path.expanduser(
            self.get_parameter('web_dir').get_parameter_value().string_value)
        if not self.web_dir:
            self.web_dir = os.path.join(
                get_package_share_directory('patrol_console'), 'web')
        self.host = self.get_parameter('host').get_parameter_value().string_value
        self.port = self.get_parameter('port').get_parameter_value().integer_value

        self._lock = threading.Lock()
        # 拉起/停止子进程（仿真、建图、Nav2）必须串行：HTTP 是多线程的，
        # 两个并发启动请求会各自 lauch 一套 Nav2，同名节点互相打架。
        self._proc_lock = threading.RLock()
        self._pose = None
        self._localized = False
        self._tilt = None

        self._nav = {
            'active': False,
            'state': 'idle',
            'distance': None,
            'goal': None,
            'updated': 0.0,
        }
        self._goal_handle = None
        self._goal_event = None
        self._goal_result = None
        self._goal_future = None
        self._cancel_pending = False

        self._jpeg = None
        self._jpeg_time = 0.0
        self._jpeg_lock = threading.Lock()
        self._last_encode = 0.0
        self._bridge = CvBridge()

        # /map 实时栅格（建图时由 slam_toolbox 发布）
        self._grid = None
        self._grid_seq = 0
        self._grid_lock = threading.Lock()
        self._grid_logged = False

        # 全局代价地图（nav2_costmap_2d 发布 0~100 的栅格，255 表示未知）
        self._costmap = None
        self._costmap_seq = 0
        self._costmap_lock = threading.Lock()
        self._costmap_logged = False

        # 全局规划路线（nav2 每次重规划都会发布 /plan，可用于实时显示）
        self._plan = None
        self._plan_seq = 0
        self._plan_lock = threading.Lock()
        self._plan_logged = False

        self._mode = 'idle'
        self._mode_proc = None
        self._sim_proc = None
        self._mode_started = None
        self._sim_started = None
        self._last_log = ''

        # ---------- ROS 接口 ----------
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self._cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._clear_global = self.create_client(
            Empty, '/global_costmap/clear_entirely_global_costmap')
        self._clear_local = self.create_client(
            Empty, '/local_costmap/clear_entirely_local_costmap')
        # 懒创建：仿真没起来时不必占用一个永远等不到的服务
        self._reset_world_client = None
        self._model_state_client = None
        # AMCL 是否真的在输出位姿（静止时 AMCL 不更新，只能靠计数判断活性）
        self._amcl_count = 0
        self._amcl_time = 0.0

        self.create_subscription(
            Image, self.image_topic, self._image_cb, qos_profile_sensor_data)
        map_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid, self.map_topic, self._map_cb, map_qos)
        # nav2 的 /global_costmap/costmap 实际是 nav_msgs/OccupancyGrid
        # （nav2_msgs/Costmap 在 /global_costmap/costmap_raw 上），
        # 订阅类型必须和发布者一致，否则一帧都收不到。
        # 发布者用 TRANSIENT_LOCAL，这里同样设置，进来就能立刻拿到最后一帧。
        self.create_subscription(
            OccupancyGrid, self.costmap_topic, self._costmap_cb, map_qos)
        self.create_subscription(
            Path, self.plan_topic, self._plan_cb, 10)
        self.create_subscription(
            Imu, self.imu_topic, self._imu_cb, qos_profile_sensor_data)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._amcl_pose_cb, 10)
        self.create_timer(0.2, self._tf_timer_cb)
        # 分区限速：周期发 speed_limit（相对话题，跟随节点命名空间），
        # controller_server 收到后按 percentage 缩放输出的线/角速度
        self._speed_limit_state = None
        self._speed_limit_pub = None
        if self.speed_limit_enabled:
            self._speed_limit_pub = self.create_publisher(
                SpeedLimit, 'speed_limit', 10)
            self.create_timer(1.0, self._speed_limit_cb)
        elif SpeedLimit is None:
            self.get_logger().warn(
                'nav2_msgs/SpeedLimit 不可用，分区限速已关闭')

        self._speech_client = None
        self._speech_error = ''
        if SpeechText is not None and self.enable_speech:
            self._speech_client = self.create_client(SpeechText, self.speech_service)
        elif SpeechText is None:
            self._speech_error = '无法导入 fishbot_patrol/srv/SpeechText'
            self.get_logger().warn(self._speech_error)

        os.makedirs(self.map_save_dir, exist_ok=True)
        os.makedirs(self.launch_log_dir, exist_ok=True)

        self._warn_stale_launches()

        self.get_logger().info(
            f'控制台网关已启动：相机 {self.image_topic}，导航 /navigate_to_pose，'
            f'地图保存目录 {self.map_save_dir}')

    def _warn_stale_launches(self):
        """开机就看一眼有没有上一轮留下的仿真/Nav2/建图进程。"""
        for pattern, label in (('gazebo.launch.py', '仿真'),
                               ('nav2.launch.py', '导航'),
                               ('slam.launch.py', '建图')):
            stale = self.find_stale_launches(pattern)
            if not stale:
                continue
            pids = ', '.join(str(pid) for pid, _ in stale)
            self.get_logger().warn(
                f'检测到不是本次控制台拉起的{label}进程（PID {pids}）：'
                f'再启动同类模式时会先自动清理，避免两套同时跑')

    # ==================== 状态快照 ====================
    def status(self):
        with self._lock:
            nav = dict(self._nav)
            pose = list(self._pose) if self._pose else None
            localized = self._localized
        proc = self._mode_proc
        camera_age = time.time() - self._jpeg_time
        return {
            'stamp': round(time.time(), 3),
            'pose': pose,
            'localized': localized,
            'tilt': self._tilt_snapshot(),
            'nav': nav,
            'costmap': self.costmap_info(max_age=3.0),
            'plan': self.plan_snapshot(max_age=10.0),
            'nav_ready': self._nav_client.server_is_ready(),
            'camera': self._jpeg is not None and camera_age < 2.0,
            'camera_topic': self.image_topic,
            'mode': self._mode,
            'mode_running': bool(proc is not None and proc.poll() is None),
            'sim_running': bool(self._sim_proc is not None
                                and self._sim_proc.poll() is None),
            'max_retries': self.max_retries,
            'nav_timeout': self.nav_timeout,
            'stall_timeout': self.stall_timeout,
            'planner': self.planner,
            'nav_map': self.nav_map,
            'speech': {
                'enabled': bool(self.enable_speech),
                'service': self.speech_service,
                'ready': bool(self._speech_client is not None
                              and self._speech_client.service_is_ready()),
                'error': self._speech_error,
            },
        }

    def pose_snapshot(self):
        with self._lock:
            return (list(self._pose) if self._pose else None, self._localized)

    def nav_snapshot(self):
        with self._lock:
            return dict(self._nav)

    # ==================== 监控 ====================
    def process_snapshot(self):
        """控制台自己拉起的进程组状态（仿真 / 建图 / 导航）。"""
        now = time.time()

        def _describe(proc, started, kind):
            if proc is None:
                return {'name': kind, 'running': False, 'pid': None,
                        'uptime': 0.0, 'returncode': None}
            return {
                'name': kind,
                'running': proc.poll() is None,
                'pid': proc.pid,
                'uptime': round(now - started, 1) if started else 0.0,
                'returncode': proc.poll(),
            }

        mode = self._mode
        return {
            'simulation': _describe(self._sim_proc, self._sim_started, 'simulation'),
            'mode': _describe(self._mode_proc, self._mode_started, mode or 'mode'),
            'mode_name': mode,
            'nav_ready': self._nav_client.server_is_ready(),
            'camera_alive': (self._jpeg is not None
                             and now - self._jpeg_time < 2.0),
        }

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
            'base_frame': self.base_frame,
            'image_topic': self.image_topic,
            'speech_service': self.speech_service,
            'enable_speech': self.enable_speech,
            'max_retries': self.max_retries,
            'nav_timeout': self.nav_timeout,
            'stall_timeout': self.stall_timeout,
            'map_yaml': self.map_yaml,
            'map_save_dir': self.map_save_dir,
            'launch_log_dir': self.launch_log_dir,
            'routes_dir': self.routes_dir,
            'images_dir': self.images_dir,
            'gazebo_launch': self.gazebo_launch,
            'slam_launch': self.slam_launch,
            'nav2_launch': self.nav2_launch,
            'planner': self.planner,
            'nav_map': self.nav_map,
            'host': self.host,
            'port': self.port,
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

    # ==================== 中止 / 急停 ====================
    def _publish_zero(self, duration=0.6):
        msg = Twist()
        end = time.time() + max(0.0, float(duration))
        while time.time() < end:
            self._cmd_vel_pub.publish(msg)
            time.sleep(0.05)

    def abort_navigation(self, zero_duration=0.8):
        """立即中止当前导航：取消目标、零速兜底，并唤醒等待线程。

        与 cancel_goal 的区别是：这里先把内部状态标记为 canceled 并 set 事件，
        巡检线程不会再多等 Nav2 的取消响应（原来最多要等 8 秒）。
        """
        with self._lock:
            handle = self._goal_handle
            event = self._goal_event
            active = self._nav['active']
            self._goal_handle = None
            self._goal_future = None
            self._cancel_pending = False
            self._goal_result = 'canceled'
            self._nav.update(active=False, state='canceled', distance=None,
                             updated=time.time())

        canceled = False
        if handle is not None:
            try:
                done = threading.Event()
                future = handle.cancel_goal_async()
                future.add_done_callback(lambda _f: done.set())
                canceled = done.wait(1.5)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'取消导航目标失败：{exc}')

        self._publish_zero(zero_duration)
        if event is not None:
            event.set()
        if active or handle is not None:
            reason = '已收到' if canceled else '超时，已零速兜底'
            self.get_logger().warn(f'已中止导航（Nav2 取消响应：{reason}）')
        return canceled

    def estop(self):
        """急停：零速保持 + 取消导航目标。"""
        self.abort_navigation(zero_duration=1.0)
        return True, '已急停：零速保持并取消导航目标'

    def teleop(self, linear=0.0, angular=0.0):
        """手动遥控：直接发布 /cmd_vel（建图时驱动机器人用）。"""
        try:
            linear = max(-0.25, min(0.25, float(linear)))
            angular = max(-1.0, min(1.0, float(angular)))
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
        for parent in ('map', 'odom'):
            try:
                transform = self._tf_buffer.lookup_transform(
                    parent, self.base_frame, Time())
                localized = parent == 'map'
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

        屋外能看到的几乎只剩一面墙，AMCL 的横向估计会漂，按原速跟路径
        很容易贴死在墙皮上；这里把 indoor_margin 之外统一压到
        outdoor_speed_ratio（相对 max_velocity 的百分比）。

        这里是执行器里的定时器回调，任何异常都会一路抛到
        SingleThreadedExecutor.spin()，把 spinner 线程整条干掉；
        那之后 TF/图像/服务回包全停，界面看起来还活着，但一巡检就报
        “任务未启动：当前未定位”。所以这里必须自己兜住异常。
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
            #       percentage=true 时 speed_limit 是“最高速度的百分比”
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
            # 发布不了就直接关掉这个功能，别每秒重复失败
            self._speed_limit_pub = None
            self.get_logger().warn(f'分区限速不可用，已关闭：{exc}')

    def set_initial_pose(self, x, y, yaw, tight=False):
        """发布初始位姿。

        tight=True 时用很小的协方差：复位后机器人位姿是精确已知的（仿真里
        就在原点），大协方差等于给 AMCL 留了 ±0.5 m / ±15° 的搜索空间，
        起步时容易收敛到带偏的假设上，表现为一动就跑偏。
        """
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        msg.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        covariance = [0.0] * 36
        if tight:
            # 0.1 m / 0.1 m / 约 3°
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
        with self._grid_lock:
            grid = self._grid
        if not grid:
            return None
        res = grid['resolution']
        x0, y0 = grid['origin'][0], grid['origin'][1]
        return (x0, y0, x0 + grid['width'] * res, y0 + grid['height'] * res)

    def pose_in_map(self, pose, margin=0.5):
        """位姿是否落在地图范围内（留 margin 米余量）。

        AMCL 跑飞时位姿会跑到地图外面，这时候 Nav2 的代价地图直接失效
        （日志里一路 "Robot is out of bounds"），目标还会被判成"已到达"，
        所以巡检开始前必须拦住。
        """
        bounds = self.map_bounds()
        if bounds is None or pose is None:
            return True
        x0, y0, x1, y1 = bounds
        return (x0 - margin <= pose[0] <= x1 + margin
                and y0 - margin <= pose[1] <= y1 + margin)

    def wait_for_localization(self, timeout=3.0):
        """出发前先确认 AMCL 已经真的在工作。

        静止时 AMCL 按 update_min_d/a 阈值根本不更新，等不到新消息不代表坏；
        这时就用当前估计补发一次紧先验，让粒子云和当前位姿对齐，再开始跑。
        """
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
    def _make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        # 时间戳必须留空（0）：Nav2 收到目标后还要排队几秒才开始处理，
        # 若写成发送时刻，等它去查 base_link->map 时那一帧早被 TF 缓存淘汰，
        # 会报 "Extrapolation into the past" 并直接拒掉目标。0 表示"取最新变换"。
        pose.header.stamp = Time().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        return pose

    def send_goal(self, x, y, yaw):
        if not self._nav_client.server_is_ready():
            return False, 'Nav2 未就绪（/navigate_to_pose 无响应）'
        with self._lock:
            if self._nav['active']:
                return False, '已有导航任务进行中'
            self._nav = {
                'active': True,
                'state': 'pending',
                'distance': None,
                'goal': [round(float(x), 2), round(float(y), 2), round(float(yaw), 2)],
                'updated': time.time(),
            }
            self._goal_event = threading.Event()
            self._goal_result = None
            self._goal_handle = None
            # 先置空，避免上一次目标的迟到回调被误当成新目标
            self._goal_future = None
            self._cancel_pending = False

        goal = NavigateToPose.Goal()
        goal.pose = self._make_pose(x, y, yaw)
        future = self._nav_client.send_goal_async(
            goal, feedback_callback=self._feedback_cb)
        with self._lock:
            self._goal_future = future
        future.add_done_callback(self._goal_response_cb)
        self.get_logger().info(
            f'发送导航目标：({x:.2f}, {y:.2f}, {yaw:.2f})')
        return True, '目标已发送'

    def _feedback_cb(self, feedback_msg):
        distance = getattr(feedback_msg.feedback, 'distance_remaining', None)
        with self._lock:
            if self._nav['active']:
                self._nav['distance'] = (
                    round(float(distance), 2) if distance is not None else None)
                self._nav['updated'] = time.time()

    def _goal_response_cb(self, future):
        with self._lock:
            stale = future is not self._goal_future
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'发送目标失败：{exc}')
            goal_handle = None

        if stale:
            # 这个目标已经被放弃（超时/取消），只把它取消掉，不参与状态机
            if goal_handle is not None and goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return

        if goal_handle is None or not goal_handle.accepted:
            with self._lock:
                self._nav.update(active=False, state='rejected',
                                 updated=time.time())
                self._goal_result = 'rejected'
                event = self._goal_event
            if event is not None:
                event.set()
            return

        self._goal_handle = goal_handle
        with self._lock:
            self._nav.update(state='navigating', updated=time.time())
        goal_handle.get_result_async().add_done_callback(
            lambda done, handle=goal_handle: self._result_cb(done, handle))
        # 目标还在“发送中”时用户就点了取消：这里补一刀
        if self._cancel_pending:
            self._cancel_pending = False
            goal_handle.cancel_goal_async()

    def _result_cb(self, future, goal_handle=None):
        try:
            status = future.result().status
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'获取导航结果失败：{exc}')
            status = GoalStatus.STATUS_ABORTED
        result = NAV_RESULT.get(status, 'unknown')
        with self._lock:
            if goal_handle is not None and goal_handle is not self._goal_handle:
                # 过期目标的结果，不能污染当前状态
                fresh = False
            else:
                fresh = True
                self._goal_result = result
                self._nav.update(active=False, state=result, distance=None,
                                 updated=time.time())
            event = self._goal_event
        if not fresh:
            self.get_logger().info(f'忽略过期导航结果：{result}')
            return
        self.get_logger().info(f'导航结束：{result}')
        if event is not None:
            event.set()

    def cancel_goal(self):
        with self._lock:
            active = self._nav['active']
            handle = self._goal_handle
        if not active and handle is None:
            return False
        # 直接走 abort_navigation：取消 + 零速兜底，避免只发 cancel 但底盘仍在动
        self.abort_navigation(zero_duration=0.4)
        return True

    def navigate_and_wait(self, x, y, yaw, stop_event=None, timeout=None,
                          stall_timeout=None, skip_event=None):
        """发送目标并阻塞等待结果，供巡检线程使用。

        timeout       单个目标的总时限，超时则取消并返回 'timeout'
        stall_timeout 剩余距离长时间不再变小则取消并返回 'stalled'
        skip_event    置位时取消当前目标并返回 'canceled'（用于跳过当前点）
        """
        ok, message = self.send_goal(x, y, yaw)
        if not ok:
            self.get_logger().warn(message)
            return 'rejected'
        with self._lock:
            event = self._goal_event
        start = time.time()
        last_distance = None
        last_progress = start
        while not event.wait(0.1):
            if (stop_event is not None and stop_event.is_set()) or \
                    (skip_event is not None and skip_event.is_set()):
                # 立即中止并零速兜底，不再等 Nav2 的取消响应
                self.abort_navigation(zero_duration=0.3)
                return 'canceled'
            now = time.time()
            if self._goal_handle is None and now - start > 10.0:
                # 目标发出去了但 Nav2 一直不给响应（常见于上一目标刚被取消）
                self.get_logger().warn('导航目标 10s 内没有响应，放弃并重试')
                with self._lock:
                    self._goal_result = 'timeout'
                    self._nav.update(active=False, state='timeout',
                                     distance=None, updated=now)
                    self._cancel_pending = True
                return 'timeout'
            if timeout is not None and now - start > timeout:
                self.get_logger().warn(f'导航超过 {timeout:.0f}s 未完成，取消重试')
                self.cancel_goal()
                event.wait(8.0)
                return 'timeout'
            # 出发初期（原地转向/让行）剩余距离本来就变化很小，先给 10s 热身
            if stall_timeout is not None and now - start > 10.0:
                distance = self.nav_snapshot().get('distance')
                if distance is None:
                    # 还没有反馈：只在整体超时里兜底
                    last_progress = now
                elif last_distance is None or abs(distance - last_distance) > 0.1:
                    last_distance = distance
                    last_progress = now
                elif now - last_progress > stall_timeout:
                    self.get_logger().warn(
                        f'导航 {stall_timeout:.0f}s 没有进展（剩余 {distance:.2f} m），取消重试')
                    self.cancel_goal()
                    event.wait(8.0)
                    return 'stalled'
            if not rclpy.ok():
                return 'canceled'
        with self._lock:
            result = self._goal_result or 'unknown'
        if result == 'succeeded':
            # Nav2 说到了不一定真到了：TF/定位坏掉时 goal checker 会拿错位姿
            # 直接判成功（本次故障里 P1 距原点 3.16 m 却 2.5s 就"到达"）。
            # 用当前位姿兜一道距离校验，差得离谱就按失败处理。
            pose, localized = self.pose_snapshot()
            if localized and pose is not None:
                remain = math.hypot(pose[0] - float(x), pose[1] - float(y))
                if remain > 0.6:
                    self.get_logger().warn(
                        f'导航报成功但离目标还差 {remain:.2f} m，按未到达处理')
                    return 'not_reached'
        return result

    # ==================== 相机 ====================
    def _image_cb(self, msg):
        now = time.time()
        if now - self._last_encode < 0.1:
            return
        self._last_encode = now
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            ok, buffer = cv2.imencode(
                '.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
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
            self.get_logger().warn(f'地图数据转换失败：{exc}')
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
            self.get_logger().info(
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
        """丢掉缓存的最新 /map 栅格。

        模式或仿真重启时必须调用：否则页面会继续把上一张（可能满是黑点的）
        地图当作"实时图"显示，看起来就像在新一局里接着旧图建。
        """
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
            self.get_logger().warn(f'代价地图数据转换失败：{exc}')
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
            self.get_logger().info(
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
            self.get_logger().info(
                f'收到全局规划路线（话题 {self.plan_topic}，{len(points)} 个点）')

    def plan_snapshot(self, max_age=10.0):
        """导航中 Nav2 会持续重规划，这里返回最新一条路线。"""
        with self._plan_lock:
            plan = dict(self._plan) if self._plan else None
            if plan is not None:
                plan['points'] = list(plan['points'])
        if plan is None:
            return None
        if plan.get('frame') not in ('', 'map'):
            # 路线不在 map 坐标系时不画，避免叠加到错误位置
            return None
        if max_age is not None and time.time() - plan['stamp'] > max_age:
            return None
        plan['age'] = round(time.time() - plan['stamp'], 2)
        return plan

    def capture_image(self, tag, save_dir, index, quality=90):
        with self._jpeg_lock:
            jpeg = self._jpeg
        if jpeg is None:
            return None
        os.makedirs(save_dir, exist_ok=True)
        safe_tag = str(tag).replace('/', '_')
        filename = f'{index:03d}_{safe_tag}_{datetime.now():%Y%m%d_%H%M%S}.jpg'
        path = os.path.join(save_dir, filename)
        with open(path, 'wb') as fp:
            fp.write(jpeg)
        return path

    # ==================== 语音 ====================
    def speak(self, text, timeout=20.0):
        """调用 /speech_text 播报，返回 (成功, 说明)。任何情况都不抛异常。"""
        text = str(text or '').strip()
        if not text:
            return False, '播报文本为空'
        if not self.enable_speech:
            return False, '语音播报已关闭（enable_speech=false）'
        if self._speech_client is None:
            self._speech_error = '未找到 fishbot_patrol 语音服务接口'
            return False, self._speech_error
        if not self._speech_client.wait_for_service(timeout_sec=0.5):
            self._speech_error = (
                f'语音服务不可用：{self.speech_service}'
                '（请确认 speech_text_server 已启动）')
            return False, self._speech_error

        request = SpeechText.Request()
        request.text = text
        event = threading.Event()
        state = {'ok': False, 'message': ''}

        def _done(future):
            try:
                response = future.result()
                state['ok'] = bool(response.success)
                state['message'] = str(getattr(response, 'message', '') or '')
            except Exception as exc:  # noqa: BLE001
                state['ok'] = False
                state['message'] = f'播报调用失败：{exc}'
            finally:
                event.set()

        try:
            self._speech_client.call_async(request).add_done_callback(_done)
        except Exception as exc:  # noqa: BLE001
            self._speech_error = f'播报请求发送失败：{exc}'
            return False, self._speech_error

        if not event.wait(timeout):
            self._speech_error = f'播报超时（{timeout:.0f}s）'
            self.get_logger().warn(self._speech_error)
            return False, self._speech_error

        if state['ok']:
            self._speech_error = ''
            return True, state['message'] or '播报完成'
        self._speech_error = state['message'] or '语音合成失败'
        self.get_logger().warn(f'播报失败：{self._speech_error}')
        return False, self._speech_error

    # ==================== 地图保存 ====================
    def save_map(self, name):
        """把当前 /map 落成 yaml + pgm。

        同名地图先挪成 .bak 再让 map_saver 直接写正式文件名（这样 yaml 里的
        image 字段才对）：保存成功才删备份，失败就恢复——原来一上来就删旧
        文件，map_saver 一失败（/map 没发布、超时）用户的地图就没了。
        失败原因同时写日志，便于排查。
        """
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

        if self.map_grid(max_age=10.0) is None:
            self.get_logger().warn(
                '保存地图时近 10 秒内没有收到 /map，map_saver 可能等不到数据')

        try:
            sim_time = bool(
                self.get_parameter('use_sim_time').get_parameter_value().bool_value)
        except Exception:  # noqa: BLE001
            sim_time = False
        use_sim_time = 'true' if sim_time else 'false'
        command = [
            'ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base,
            '--ros-args', '-p', f'use_sim_time:={use_sim_time}',
        ]

        # 先把同名文件挪走，失败还能恢复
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
            # 第一次失败常见于 /map 还没到，稍等再试一次
            time.sleep(1.0)

        if not saved:
            # 删掉可能只写了一半的新文件，再把旧图放回去
            for path in (yaml_path, pgm_path):
                if os.path.exists(path):
                    os.remove(path)
            self._restore_map_backups(backups)
            self.get_logger().error(f'地图保存失败（{safe_name}）：{last_error}')
            return False, last_error or '保存地图失败', None

        for _path, bak in backups:
            try:
                os.remove(bak)
            except OSError:
                pass
        self.get_logger().info(f'地图已保存：{yaml_path}')
        return True, '地图已保存', yaml_path

    @staticmethod
    def _restore_map_backups(backups):
        for path, bak in backups:
            if os.path.exists(bak):
                try:
                    os.replace(bak, path)
                except OSError:
                    pass

    # ==================== 建图/导航模式 ====================
    def _launch_command(self, spec, extra_args=()):
        """把 '包名/launch文件' 展开成 ros2 launch 命令。"""
        package, _, launch_file = str(spec).rpartition('/')
        if not launch_file:
            package, launch_file = self.description_package, str(spec)
        return ['ros2', 'launch', package, launch_file, *extra_args]

    def _spawn(self, spec, extra_args, log_name):
        log_path = os.path.join(self.launch_log_dir, f'{log_name}.log')
        log_file = open(log_path, 'a', encoding='utf-8')
        log_file.write(
            f'\n===== {datetime.now():%Y-%m-%d %H:%M:%S} 启动 {log_name} =====\n')
        log_file.flush()
        command = self._launch_command(spec, extra_args)
        self.get_logger().info(f'执行：{" ".join(command)}（日志 {log_path}）')
        proc = subprocess.Popen(
            command, stdout=log_file, stderr=subprocess.STDOUT,
            preexec_fn=os.setsid, env=os.environ.copy())
        return proc, log_path

    @staticmethod
    def _terminate(proc, timeout=15.0):
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass

    def kill_leftover_slam(self):
        """清掉不属于本次控制的 slam_toolbox 进程。

        只要还有一个旧的 slam 节点活着，它就会继续往它自己那张旧图上叠新扫描，
        界面看到的就是"新一局还在坏图上建图"。这里只针对 slam 节点，不碰别的进程。
        """
        pattern = '[a]sync_slam_toolbox_node'
        try:
            subprocess.run(['pkill', '-INT', '-f', pattern],
                           check=False, timeout=5)
            time.sleep(1.5)
            alive = subprocess.run(['pgrep', '-f', pattern],
                                   capture_output=True, text=True, timeout=5)
            if alive.stdout.strip():
                subprocess.run(['pkill', '-KILL', '-f', pattern],
                               check=False, timeout=5)
                self.get_logger().warn('清理了残留的 slam_toolbox 进程')
            return True
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'清理残留 slam 进程失败：{exc}')
            return False

    # ---------- 残留 launch 进程 ----------
    def _own_launch_pids(self):
        pids = set()
        for proc in (self._mode_proc, self._sim_proc):
            if proc is not None and proc.poll() is None:
                pids.add(proc.pid)
        return pids

    def find_stale_launches(self, pattern):
        """列出 cmdline 里带 pattern、但不是本次控制台拉起的 launch 进程。"""
        try:
            result = subprocess.run(
                ['pgrep', '-af', pattern],
                capture_output=True, text=True, timeout=5)
        except (OSError, subprocess.SubprocessError):
            return []
        own = self._own_launch_pids()
        found = []
        for line in result.stdout.splitlines():
            pid_text, _, command = line.partition(' ')
            try:
                pid = int(pid_text)
            except ValueError:
                continue
            if pid == os.getpid() or pid in own:
                continue
            found.append((pid, command.strip()))
        return found

    @staticmethod
    def _process_tree(root_pid):
        """按 /proc 的 ppid 关系收集整棵子进程树（含 root 自身）。"""
        parents = {}
        for entry in os.listdir('/proc'):
            if not entry.isdigit():
                continue
            try:
                with open(f'/proc/{entry}/stat', 'rb') as fp:
                    # comm 里可能有空格和括号，只能从最后一个 ')' 之后切
                    fields = fp.read().rsplit(b')', 1)[1].split()
                parents[int(entry)] = int(fields[1])
            except (OSError, IndexError, ValueError):
                continue
        tree = [root_pid]
        changed = True
        while changed:
            changed = False
            for pid, ppid in parents.items():
                if ppid in tree and pid not in tree:
                    tree.append(pid)
                    changed = True
        return tree

    def kill_stale_launches(self, pattern, label, timeout=15.0):
        """清掉孤儿 launch 进程及其整棵子树（gazebo/nav2/建图）。

        launch 进程是 setsid 起的，控制台被强杀后它们不会退出，
        再启动一套就会话题冲突。这里只动 root_pid 的子孙，不会碰别的终端。
        """
        stale = self.find_stale_launches(pattern)
        if not stale:
            return 0
        pids = []
        for pid, command in stale:
            self.get_logger().warn(f'清理残留{label}进程 {pid}：{command}')
            pids.extend(self._process_tree(pid))
        for pid in pids:
            try:
                os.kill(pid, signal.SIGINT)
            except (ProcessLookupError, PermissionError):
                pass
        deadline = time.time() + timeout
        while time.time() < deadline:
            if all(not os.path.exists(f'/proc/{pid}') for pid in pids):
                break
            time.sleep(0.3)
        left = [pid for pid in pids if os.path.exists(f'/proc/{pid}')]
        for pid in left:
            try:
                os.kill(pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass
        self.get_logger().warn(
            f'已清理 {len(stale)} 个残留{label}进程（{len(pids)} 个进程，'
            f'强杀 {len(left)} 个）')
        return len(stale)

    def start_mode(self, mode):
        if mode not in ('mapping', 'navigation'):
            raise ValueError(f'未知模式：{mode}')
        # 启动过程要清理残留进程，可能阻塞十几秒；期间用户再点一次会从
        # 另一个 HTTP 线程进来，不加锁就会各拉一套 Nav2（两套 AMCL 抢发
        # map->odom，巡检必然失败）。这里串行化，并且同模式已在跑时直接返回。
        with self._proc_lock:
            proc = self._mode_proc
            if mode == self._mode and proc is not None and proc.poll() is None:
                self.get_logger().info(f'{mode} 模式已在运行，忽略重复启动请求')
                return True, f'{mode} 模式已在运行'
            self.stop_mode()
            # 新一局建图必须从空图开始
            self.clear_map_cache()
            if mode == 'mapping':
                self.kill_leftover_slam()
                self.kill_stale_launches('slam.launch.py', '建图')
            else:
                # 上一次控制台被强杀时，老 Nav2 会以孤儿进程继续活着：
                # 两套 Nav2 同名同话题，action 目标会被两边同时执行（机器人自己走）、
                # 两个 AMCL 抢发 map->odom（位姿乱跳）、lifecycle 还会撞上
                # “map_server 当前已是 active”而放弃整条 bringup。
                self.kill_stale_launches('nav2.launch.py', '导航')

            spec = self.slam_launch if mode == 'mapping' else self.nav2_launch
            if mode == 'navigation':
                extra_args = ['use_rviz:=false', f'planner:={self.planner}']
                if self.nav_map and os.path.isfile(self.nav_map):
                    extra_args.append(f'map:={self.nav_map}')
                if not self._sim_running():
                    self.get_logger().warn('仿真未运行，Nav2 可能无法获取 /scan 与 TF')
            else:
                extra_args = []
            proc, log_path = self._spawn(spec, extra_args, mode)
            with self._lock:
                self._mode = mode
                self._mode_proc = proc
                self._mode_started = time.time()
                self._last_log = mode
            self.get_logger().info(
                f'已启动 {mode} 模式（规划器 {self.planner}），日志：{log_path}')
            return True, (f'{mode} 模式启动中（{self.planner}）'
                          if mode == 'navigation' else f'{mode} 模式启动中')

    def stop_mode(self):
        with self._proc_lock:
            proc = self._mode_proc
            mode = self._mode
            if proc is None:
                self.clear_map_cache()
                return True, '当前没有由控制台启动的导航/建图进程'
            # 先刹一脚：nav2 被杀掉时底盘会一直保持最后一条速度指令，
            # 机器人会带着速度继续"溜车"（支撑轮零摩擦，能滑出去好几米）
            for _ in range(5):
                try:
                    self._cmd_vel_pub.publish(Twist())
                except Exception:  # noqa: BLE001
                    break
                time.sleep(0.04)
            self._terminate(proc)
            with self._lock:
                self._mode = 'idle'
                self._mode_proc = None
                self._mode_started = None
            # 停止后必须丢缓存，否则页面会一直显示停止前的那张图
            self.clear_map_cache()
            # 代价地图与全局路线也一起丢掉，避免 Nav2 停了画面还留着旧数据
            with self._costmap_lock:
                self._costmap = None
                self._costmap_seq = 0
                self._costmap_logged = False
            with self._plan_lock:
                self._plan = None
                self._plan_seq = 0
                self._plan_logged = False
            # 兜底：把不是本次控制台拉起的同类 launch 一并清掉。
            # 上次控制台被强杀时它们会以孤儿进程活着，只杀自己记录的那一个
            # 会留下一套同名节点继续抢话题。
            if mode == 'navigation':
                self.kill_stale_launches('nav2.launch.py', '导航')
            elif mode == 'mapping':
                self.kill_stale_launches('slam.launch.py', '建图')
            self.get_logger().info('已停止模式进程')
            return True, '已停止'

    # ==================== 仿真（Gazebo） ====================
    def _sim_running(self):
        proc = self._sim_proc
        return proc is not None and proc.poll() is None

    def reset_tf_buffer(self):
        """丢掉 TF 缓存，重建监听。

        仿真重启/重置后仿真时间会倒退回 0，缓存里那些「未来」的变换会让
        新数据全部被当成 TF_OLD_DATA 拒收，界面位姿就卡在最后一帧不动，
        localized 也跟着失真。重建缓存是最省事也最可靠的解法。
        """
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

    def start_simulation(self, gui=True):
        with self._proc_lock:
            if self._sim_running():
                return False, '仿真已在运行'
            # 老 gzserver 活着就会有第二个机器人：重复的 /odom、/scan、/tf，
            # 位姿跟着两个模型一起跳
            self.kill_stale_launches('gazebo.launch.py', '仿真')
            extra_args = [f'gui:={"true" if gui else "false"}', 'use_rviz:=false']
            proc, log_path = self._spawn(
                self.gazebo_launch, extra_args, 'simulation')
            with self._lock:
                self._sim_proc = proc
                self._sim_started = time.time()
                self._last_log = 'simulation'
            self.reset_tf_buffer()
            self.get_logger().info(f'仿真启动中，日志：{log_path}')
            return True, '仿真启动中（Gazebo 加载约需 10~20 秒）'

    def stop_simulation(self):
        with self._proc_lock:
            proc = self._sim_proc
            if proc is None:
                self.clear_map_cache()
                return True, '当前没有由控制台启动的仿真进程'
            self._terminate(proc)
            with self._lock:
                self._sim_proc = None
                self._sim_started = None
            # 机器人没了就不会再有 /map 更新，缓存留着只会骗人
            self.clear_map_cache()
            self.get_logger().info('已停止仿真')
            return True, '仿真已停止'

    # ==================== 一键回原点 ====================
    def _call_service(self, client, request, timeout=3.0):
        """同步调用服务：只等回包，不依赖 service_is_ready。

        Gazebo 的服务在 graph 里能看到，但 rclpy 的 wait_for_service 会判成
        不可用（图里有历史残留条目），所以只能靠"有没有回包"来判断死活。
        """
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
        """让 Gazebo 把世界恢复到初始状态，机器人随之回到 spawn 点。

        /reset_world 由 libgazebo_ros_init 提供，而 init 插件一定存在（/clock 靠它），
        所以它比 SetModelState 可靠得多。
        """
        if self._reset_world_client is None:
            self._reset_world_client = self.create_client(
                Empty, '/reset_world')
        if self._call_service(self._reset_world_client, Empty.Request(),
                              timeout) is None:
            return False, '/reset_world 无响应'
        return True, '已把机器人移回初始位姿'

    def _set_model_pose(self, timeout=3.0):
        """精确把模型摆到 home 位姿（需要世界里额外加载了 SetModelState 服务）。"""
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
        """把机器人送回原点：先 reset_world，不行再试 SetModelState。"""
        ok, message = self._reset_gazebo_world(timeout)
        if ok:
            return True, message
        return self._set_model_pose(timeout)

    def reset_to_home(self):
        """强制复位：停速度 → 瞬移回原点 → 重置定位估计 → 清代价地图。

        导航回原点依赖"定位是准的"，定位一偏目标点就跟着偏；这里直接把仿真
        里的真实位姿和定位估计一起改成同一个已知值，偏差多大都能拉回来。
        """
        # 仿真也可能是用户在别的终端自己起的，这时 _sim_running() 为 False，
        # 但只要还能看到机器人位姿就说明 Gazebo 活着，服务存在性检查会兜底
        if not self._sim_running() and self.pose_snapshot()[0] is None:
            return False, '仿真未运行：先启动仿真再复位'
        if self.nav_snapshot().get('active'):
            self.cancel_goal()
        # 瞬移前先归零速度，否则传送完成瞬间底盘还带着旧指令
        for _ in range(3):
            self._cmd_vel_pub.publish(Twist())
            time.sleep(0.05)
        ok, message = self._move_model_home()
        if not ok:
            return False, message
        # reset_world 会把仿真时间也拨回 0，旧 TF 数据立刻变成「未来数据」，
        # 不清缓存的话传送后的 base_footprint 根本进不来
        self.reset_tf_buffer()
        # 传送后 base_footprint 会跳变，等新位姿进入 TF 再重置定位，
        # 时序反了 AMCL 会拿旧位姿算出错误的 map→odom 偏移
        time.sleep(0.4)
        # 复位后的位姿是精确已知的，给紧先验，别让 AMCL 再去 ±0.5 m 里猜
        self.set_initial_pose(
            self.home_pose[0], self.home_pose[1], self.home_pose[3],
            tight=True)
        # AMCL 收到 /initialpose 时是拿「当时的 odom 位姿」换算 map→odom 的：
        # 传送瞬间 odom 可能还是复位前的值，算出来的偏移会一直挂在定位上
        # （表现为回完原点界面位姿偏半米，而且越走越偏）。等 odom 刷新后
        # 再补发一次，这一次一定用的是复位后的 odom。
        time.sleep(0.6)
        self.set_initial_pose(
            self.home_pose[0], self.home_pose[1], self.home_pose[3],
            tight=True)
        self.clear_costmaps()
        x, y, _z, yaw = self.home_pose
        return True, f'{message}，定位估计已重置为（{x:.2f}, {y:.2f}, {yaw:.2f}）'

    def restart_mapping(self):
        """建图已经画花了：停 slam → 复位回原点 → 重新开始建图。

        顺序不能反：slam 还活着时瞬移，扫描跳变会被当成运动，直接又画一道黑线。
        """
        with self._proc_lock:
            self.stop_mode()
            ok, message = self.reset_to_home()
            if not ok:
                return False, message
            started, start_message = self.start_mode('mapping')
            if not started:
                return False, start_message
            return True, f'{message}；{start_message}'
