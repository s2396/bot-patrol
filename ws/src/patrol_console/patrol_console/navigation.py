"""Nav2 目标生命周期：发送、取消、超时/卡死判定与结果复核。"""
import math
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.time import Time

NAV_RESULT = {
    GoalStatus.STATUS_SUCCEEDED: 'succeeded',
    GoalStatus.STATUS_CANCELED: 'canceled',
    GoalStatus.STATUS_ABORTED: 'aborted',
}


class NavigationClient:
    def __init__(self, node, cmd_vel_pub, action_name, map_frame,
                 pose_getter=None, zero_duration=0.6):
        self._node = node
        self._cmd_vel_pub = cmd_vel_pub
        self.action_name = action_name
        self.map_frame = map_frame
        self._pose_getter = pose_getter
        self._zero_duration = float(zero_duration)

        self._client = ActionClient(node, NavigateToPose, action_name)
        self._lock = threading.Lock()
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

    # ==================== 查询 ====================
    def server_ready(self):
        return self._client.server_is_ready()

    def snapshot(self):
        with self._lock:
            return dict(self._nav)

    def active(self):
        with self._lock:
            return bool(self._nav['active'])

    # ==================== 目标 ====================
    def _make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        # 时间戳留空（0）：Nav2 收到目标后还要排队几秒才开始处理，
        # 若写成发送时刻，等它去查 TF 时那一帧早被缓存淘汰。
        pose.header.stamp = Time().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        return pose

    def send_goal(self, x, y, yaw):
        if not self.server_ready():
            return False, f'Nav2 未就绪（{self.action_name} 无响应）'
        with self._lock:
            if self._nav['active']:
                return False, '已有导航任务进行中'
            self._nav = {
                'active': True,
                'state': 'pending',
                'distance': None,
                'goal': [round(float(x), 2), round(float(y), 2),
                         round(float(yaw), 2)],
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
        future = self._client.send_goal_async(
            goal, feedback_callback=self._feedback_cb)
        with self._lock:
            self._goal_future = future
        future.add_done_callback(self._goal_response_cb)
        self._node.get_logger().info(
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
            self._node.get_logger().error(f'发送目标失败：{exc}')
            goal_handle = None

        if stale:
            # 这个目标已经被放弃（超时/取消），只把它取消掉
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
            self._node.get_logger().error(f'获取导航结果失败：{exc}')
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
            self._node.get_logger().info(f'忽略过期导航结果：{result}')
            return
        self._node.get_logger().info(f'导航结束：{result}')
        if event is not None:
            event.set()

    # ==================== 中止 / 取消 ====================
    def publish_zero(self, duration=None):
        msg = Twist()
        end = time.time() + max(0.0, float(
            self._zero_duration if duration is None else duration))
        while time.time() < end:
            self._cmd_vel_pub.publish(msg)
            time.sleep(0.05)

    def abort_navigation(self, zero_duration=0.8):
        """立即中止：取消目标、零速兜底，并唤醒等待线程。"""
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
                self._node.get_logger().warn(f'取消导航目标失败：{exc}')

        self.publish_zero(zero_duration)
        if event is not None:
            event.set()
        if active or handle is not None:
            reason = '已收到' if canceled else '超时，已零速兜底'
            self._node.get_logger().warn(
                f'已中止导航（Nav2 取消响应：{reason}）')
        return canceled

    def cancel_goal(self):
        with self._lock:
            active = self._nav['active']
            handle = self._goal_handle
        if not active and handle is None:
            return False
        self.abort_navigation(zero_duration=0.4)
        return True

    # ==================== 阻塞等待 ====================
    def navigate_and_wait(self, x, y, yaw, stop_event=None, timeout=None,
                          stall_timeout=None, skip_event=None):
        """发送目标并阻塞等待结果，供巡检线程使用。

        timeout       单个目标的总时限，超时则取消并返回 'timeout'
        stall_timeout 剩余距离长时间不再变小则取消并返回 'stalled'
        skip_event    置位时取消当前目标并返回 'canceled'
        """
        ok, message = self.send_goal(x, y, yaw)
        if not ok:
            self._node.get_logger().warn(message)
            return 'rejected'
        with self._lock:
            event = self._goal_event
        start = time.time()
        last_distance = None
        last_progress = start
        while not event.wait(0.1):
            if (stop_event is not None and stop_event.is_set()) or \
                    (skip_event is not None and skip_event.is_set()):
                self.abort_navigation(zero_duration=0.3)
                return 'canceled'
            now = time.time()
            if self._goal_handle is None and now - start > 10.0:
                self._node.get_logger().warn(
                    '导航目标 10s 内没有响应，放弃并重试')
                with self._lock:
                    self._goal_result = 'timeout'
                    self._nav.update(active=False, state='timeout',
                                     distance=None, updated=now)
                    self._cancel_pending = True
                return 'timeout'
            if timeout is not None and now - start > timeout:
                self._node.get_logger().warn(
                    f'导航超过 {timeout:.0f}s 未完成，取消重试')
                self.cancel_goal()
                event.wait(8.0)
                return 'timeout'
            if stall_timeout is not None and now - start > 10.0:
                distance = self.snapshot().get('distance')
                if distance is None:
                    last_progress = now
                elif last_distance is None or abs(distance - last_distance) > 0.1:
                    last_distance = distance
                    last_progress = now
                elif now - last_progress > stall_timeout:
                    self._node.get_logger().warn(
                        f'导航 {stall_timeout:.0f}s 没有进展'
                        f'（剩余 {distance:.2f} m），取消重试')
                    self.cancel_goal()
                    event.wait(8.0)
                    return 'stalled'
        with self._lock:
            result = self._goal_result or 'unknown'
        if result == 'succeeded' and self._pose_getter is not None:
            # Nav2 说到了不一定真到了：TF/定位坏掉时会拿错位姿判成功
            pose, localized = self._pose_getter()
            if localized and pose is not None:
                remain = math.hypot(pose[0] - float(x), pose[1] - float(y))
                if remain > 0.6:
                    self._node.get_logger().warn(
                        f'导航报成功但离目标还差 {remain:.2f} m，按未到达处理')
                    return 'not_reached'
        return result
