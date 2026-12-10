#!/usr/bin/env python3
# 7.5.2 巡检控制节点
#
# 架构中处于中心位置：
#   输入 1：Topic /camera_sensor/image_raw  —— 相机节点发布，用于记录巡检现场图像（7.5.4）
#   输入 2：Param  nav2 导航点配置文件       —— 巡检点的坐标、朝向、播报内容
#   输出 1：Service /speech_text            —— 调用语音播放服务节点播报（7.5.3）
#   输出 2：Action  /navigate_to_pose       —— 交给 Nav2 导航系统执行导航
#
# 导航部分直接使用 rclpy 的 ActionClient，并且始终在同一个执行器里 spin：
# nav2_simple_commander 内部会再起一个全局执行器，与节点自己的执行器并发 spin 时
# 连续发送多个目标会出现 goal/result 响应错位（表现为第二个点乱跑或提前停止）。
import math
import os
import re
import time
from datetime import datetime

import cv2
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener

from patrol_interfaces.srv import SpeechText

DEFAULT_WAIT_TIME = 2.0
STATUS_TEXT = {
    GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
    GoalStatus.STATUS_EXECUTING: 'EXECUTING',
    GoalStatus.STATUS_CANCELING: 'CANCELING',
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}


class PatrolNode(Node):
    def __init__(self):
        super().__init__('patrol_node')

        # ---------- 参数 ----------
        self.declare_parameter('patrol_points_file', '')
        self.declare_parameter('image_topic', '/camera_sensor/image_raw')
        # 默认放在项目根目录下，方便查看；可用参数 image_save_dir 覆盖
        self.declare_parameter('image_save_dir', '~/bot/patrol_images')
        self.declare_parameter('speech_service', '/speech_text')
        self.declare_parameter('enable_speech', True)
        self.declare_parameter('max_retries', 2)
        self.declare_parameter('set_initial_pose', False)
        self.declare_parameter('initial_pose_x', 0.0)
        self.declare_parameter('initial_pose_y', 0.0)
        self.declare_parameter('initial_pose_yaw', 0.0)
        self.declare_parameter('localization_timeout', 30.0)

        self.points_file = self.get_parameter(
            'patrol_points_file').get_parameter_value().string_value
        self.image_topic = self.get_parameter(
            'image_topic').get_parameter_value().string_value
        self.save_dir = os.path.expanduser(
            self.get_parameter('image_save_dir').get_parameter_value().string_value)
        self.speech_service = self.get_parameter(
            'speech_service').get_parameter_value().string_value
        self.enable_speech = self.get_parameter(
            'enable_speech').get_parameter_value().bool_value
        self.max_retries = max(
            1, self.get_parameter('max_retries').get_parameter_value().integer_value)
        self.set_initial_pose = self.get_parameter(
            'set_initial_pose').get_parameter_value().bool_value
        self.initial_pose_x = self.get_parameter(
            'initial_pose_x').get_parameter_value().double_value
        self.initial_pose_y = self.get_parameter(
            'initial_pose_y').get_parameter_value().double_value
        self.initial_pose_yaw = self.get_parameter(
            'initial_pose_yaw').get_parameter_value().double_value
        self.localization_timeout = self.get_parameter(
            'localization_timeout').get_parameter_value().double_value

        os.makedirs(self.save_dir, exist_ok=True)

        # 所有回调都在这个执行器里处理，保证不会有两个执行器并发 spin。
        # 必须用成员变量持有强引用：Node.executor 只保存 weakref，临时对象会被回收
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)

        # ---------- 图像订阅（7.5.4 订阅图像并记录） ----------
        self.bridge = CvBridge()
        self.latest_image = None
        self.received_frames = 0
        # 照片编号接着目录中已有文件继续，本次运行新增张数用 saved_count 统计
        self.saved_frames = self._scan_existing_index()
        self.saved_count = 0
        # 相机属于传感器数据，使用 SensorDataQoS 保证与 Gazebo 相机插件兼容
        self.image_sub = self.create_subscription(
            Image, self.image_topic, self.image_callback, qos_profile_sensor_data)

        # ---------- 语音播报服务客户端 ----------
        self.speech_client = self.create_client(SpeechText, self.speech_service)

        # ---------- 导航（Action: /navigate_to_pose） ----------
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.last_feedback = None

        # ---------- 定位 ----------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)

        self.loop = False
        self.wait_time = DEFAULT_WAIT_TIME
        self.points = []

        self.get_logger().info(
            f'巡检控制节点已启动：图像 {self.image_topic}，语音 {self.speech_service}，'
            f'图像保存目录 {self.save_dir}')

    # ==================== 配置 ====================
    def load_points(self):
        """读取导航点配置文件（Param 输入），并做基本校验。"""
        path = self.points_file
        if not path:
            path = os.path.join(
                get_package_share_directory('patrol_missions'),
                'config', 'patrol_points.yaml')
        path = os.path.expanduser(path)
        if not os.path.exists(path):
            raise FileNotFoundError(f'导航点配置文件不存在：{path}')

        with open(path, 'r', encoding='utf-8') as fp:
            data = yaml.safe_load(fp) or {}

        self.loop = bool(data.get('loop', False))
        self.wait_time = float(data.get('wait_time', DEFAULT_WAIT_TIME))

        points = data.get('patrol_points') or []
        if not points:
            raise ValueError(f'导航点配置文件中没有 patrol_points：{path}')

        valid_points = []
        for index, point in enumerate(points, start=1):
            if 'x' not in point or 'y' not in point:
                self.get_logger().warn(f'第 {index} 个巡检点缺少 x/y 字段，已跳过')
                continue
            valid_points.append({
                'name': str(point.get('name', f'巡检点{index}')),
                'x': float(point['x']),
                'y': float(point['y']),
                'yaw': float(point.get('yaw', 0.0)),
                'wait_time': float(point.get('wait_time', self.wait_time)),
                'speech': str(point.get('speech', '')),
            })

        self.get_logger().info(
            f'从 {path} 读取到 {len(valid_points)} 个巡检点，循环巡检：{self.loop}')
        for index, point in enumerate(valid_points, start=1):
            self.get_logger().info(
                f'  {index}. {point["name"]}: ({point["x"]:.2f}, '
                f'{point["y"]:.2f}, yaw {point["yaw"]:.2f})')
        return valid_points

    # ==================== 图像 ====================
    def image_callback(self, msg):
        self.latest_image = msg
        self.received_frames += 1

    def _scan_existing_index(self):
        """读取保存目录里已有照片的最大编号，避免序号重复。"""
        max_index = 0
        try:
            for name in os.listdir(self.save_dir):
                match = re.match(r'^(\d+)_', name)
                if match:
                    max_index = max(max_index, int(match.group(1)))
        except OSError:
            pass
        return max_index

    def record_image(self, tag):
        """把最近一帧图像保存到磁盘，返回文件路径（失败返回 None）。"""
        if self.latest_image is None:
            self.get_logger().warn(f'[{tag}] 还没收到图像（{self.image_topic}），跳过记录')
            return None
        try:
            cv_image = self.bridge.imgmsg_to_cv2(
                self.latest_image, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[{tag}] 图像格式转换失败：{exc}')
            return None

        self.saved_frames += 1
        self.saved_count += 1
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        filename = f'{self.saved_frames:03d}_{tag}_{stamp}.jpg'
        filepath = os.path.join(self.save_dir, filename)
        if not cv2.imwrite(filepath, cv_image):
            self.get_logger().error(f'[{tag}] 图像写入失败：{filepath}')
            return None
        self.get_logger().info(f'[{tag}] 已记录巡检图像：{filepath}')
        return filepath

    # ==================== 执行器辅助 ====================
    def spin_until(self, future, timeout=None):
        """在唯一执行器里 spin，直到 future 完成或超时。"""
        start = time.time()
        while not future.done():
            if not rclpy.ok():
                return False
            self._executor.spin_once(timeout_sec=0.1)
            if timeout is not None and time.time() - start > timeout:
                return False
        return True

    # ==================== 语音 ====================
    def speak(self, text, timeout=20.0):
        """调用 /speech_text 服务播报文本，失败只记录日志，不中断巡检。"""
        if not self.enable_speech or not text:
            return True
        if not self.speech_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn(
                f'语音服务 {self.speech_service} 不可用，跳过播报：{text}')
            return False

        request = SpeechText.Request()
        request.text = text
        future = self.speech_client.call_async(request)
        if not self.spin_until(future, timeout=timeout):
            self.get_logger().warn(f'等待语音服务响应超时：{text}')
            return False
        response = future.result()
        if response is None or not response.success:
            message = response.message if response is not None else '无响应'
            self.get_logger().warn(f'语音播报失败（{message}）：{text}')
            return False
        return True

    # ==================== 定位 ====================
    def publish_initial_pose(self):
        """可选：由巡检节点直接给 AMCL 发初始位姿。"""
        if not self.set_initial_pose:
            return
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = self.initial_pose_x
        msg.pose.pose.position.y = self.initial_pose_y
        msg.pose.pose.orientation.z = math.sin(self.initial_pose_yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.initial_pose_yaw / 2.0)
        covariance = [0.0] * 36
        covariance[0] = 0.25
        covariance[7] = 0.25
        covariance[35] = 0.0685
        msg.pose.covariance = covariance
        for _ in range(5):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.initial_pose_pub.publish(msg)
            self._executor.spin_once(timeout_sec=0.1)
            time.sleep(0.2)
        self.get_logger().info(
            f'已发布初始位姿：({self.initial_pose_x:.2f}, '
            f'{self.initial_pose_y:.2f}, {self.initial_pose_yaw:.2f})')

    def wait_for_localization(self):
        """等待 map -> base_footprint 的 TF，确保 AMCL 已开始工作。"""
        deadline = time.time() + self.localization_timeout
        while time.time() < deadline and rclpy.ok():
            self._executor.spin_once(timeout_sec=0.2)
            try:
                self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
            except Exception:  # noqa: BLE001
                continue
            self.get_logger().info('定位就绪：已收到 map -> base_footprint')
            return True
        self.get_logger().warn(
            '等待定位超时，机器人当前没有 map 坐标系位姿，'
            '请在 RViz 用 2D Pose Estimate 给出初始位姿')
        return False

    # ==================== 导航 ====================
    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def on_nav_feedback(self, feedback_msg):
        self.last_feedback = feedback_msg.feedback

    def goto(self, point):
        """发送 NavigateToPose 目标并等待结果，成功返回 True。"""
        self.get_logger().info(
            f'前往 {point["name"]}：x={point["x"]:.2f}, y={point["y"]:.2f}, '
            f'yaw={point["yaw"]:.2f}')
        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose(point['x'], point['y'], point['yaw'])

        self.last_feedback = None
        send_future = self.nav_client.send_goal_async(
            goal, feedback_callback=self.on_nav_feedback)
        if not self.spin_until(send_future, timeout=10.0):
            self.get_logger().error('发送导航目标超时：Nav2 未响应')
            return False
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('导航目标被 Nav2 拒绝（可能上一目标尚未结束）')
            return False

        result_future = goal_handle.get_result_async()
        last_log = time.time()
        while not result_future.done():
            if not rclpy.ok():
                goal_handle.cancel_goal_async()
                return False
            self._executor.spin_once(timeout_sec=0.1)
            if time.time() - last_log > 3.0:
                if self.last_feedback is not None:
                    distance = getattr(
                        self.last_feedback, 'distance_remaining', float('nan'))
                    self.get_logger().info(f'导航中…… 剩余 {distance:.2f} m')
                last_log = time.time()

        status = result_future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            return True
        self.get_logger().error(
            f'前往 {point["name"]} 失败：{STATUS_TEXT.get(status, status)}')
        return False

    # ==================== 主流程 ====================
    def run(self):
        self.points = self.load_points()

        self.get_logger().info('等待 Nav2 的 /navigate_to_pose 动作服务器……')
        if not self.nav_client.wait_for_server(timeout_sec=60.0):
            raise RuntimeError(
                '60 秒内没有等到 /navigate_to_pose，请确认 Nav2 已启动并处于 active 状态')
        self.get_logger().info('Nav2 已就绪')

        self.publish_initial_pose()
        self.wait_for_localization()

        try:
            self.speak(f'巡检任务开始，共{len(self.points)}个巡检点')

            cycle = 0
            while rclpy.ok():
                cycle += 1
                self.get_logger().info(f'===== 第 {cycle} 轮巡检开始 =====')

                for index, point in enumerate(self.points, start=1):
                    if not rclpy.ok():
                        break
                    self.get_logger().info(
                        f'--- 巡检点 {index}/{len(self.points)}：{point["name"]} ---')

                    reached = False
                    for attempt in range(1, self.max_retries + 1):
                        if not rclpy.ok():
                            break
                        if self.goto(point):
                            reached = True
                            break
                        if attempt < self.max_retries:
                            self.get_logger().warn(
                                f'{point["name"]} 第 {attempt} 次导航失败，2 秒后重试')
                            time.sleep(2.0)

                    if reached:
                        self.get_logger().info(f'{point["name"]} 到达成功，开始记录')
                        if point['speech']:
                            self.speak(point['speech'])
                        self.record_image(point['name'])
                        if point['wait_time'] > 0.0:
                            time.sleep(point['wait_time'])
                    elif rclpy.ok():
                        self.get_logger().error(
                            f'{point["name"]} 连续 {self.max_retries} 次导航失败，跳过该点')
                        self.speak(f'前往{point["name"]}失败，跳过该巡检点')

                if not self.loop:
                    break

            self.speak('巡检任务结束')
            self.get_logger().info(
                f'巡检结束：收到 {self.received_frames} 帧图像，本次记录 {self.saved_count} 张，'
                f'目录 {self.save_dir}')
        finally:
            try:
                self._executor.remove_node(self)
            except Exception:  # noqa: BLE001
                pass


def main(args=None):
    rclpy.init(args=args)
    node = PatrolNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
