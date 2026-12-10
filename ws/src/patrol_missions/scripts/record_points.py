#!/usr/bin/env python3
# 可视化录制巡检点
#
# 把巡检点追加进导航点配置文件，支持三种方式：
#   1) RViz “2D Goal Pose”（/goal_pose）：可拖出朝向，记录 x/y/yaw，推荐
#   2) RViz “Publish Point”（/clicked_point）：只有坐标，yaw 用参数 clicked_point_yaw
#   3) 服务 /patrol/add_here：把机器人当前位置记为巡检点（TF: map->base_footprint），
#      不依赖任何 RViz 点击工具，最稳
#   - 已录制点位以箭头 Marker 发布到 /patrol_points_markers
#   - 撤销最后一个点：ros2 service call /patrol/undo std_srvs/srv/Trigger
import math
import os
import shutil

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

HEADER = [
    '# 巡检系统的导航点配置文件（Param 输入），由 record_points.py 更新',
    '# 坐标系 map，单位：米 / 弧度；可用 RViz 的 2D Goal Pose 点击追加巡检点',
]


def quat_to_yaw(orientation):
    """四元数转偏航角（弧度）。"""
    return math.atan2(
        2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z))


class PointRecorder(Node):
    def __init__(self):
        super().__init__('record_points')

        self.declare_parameter('points_file', '')
        self.declare_parameter('speech_suffix', '巡检正常')
        self.declare_parameter('clicked_point_yaw', 0.0)
        self.declare_parameter('base_frame', 'base_footprint')

        self.points_file = os.path.expanduser(
            self.get_parameter('points_file').get_parameter_value().string_value)
        if not self.points_file:
            self.points_file = os.path.join(
                get_package_share_directory('patrol_missions'),
                'config', 'patrol_points.yaml')
        self.speech_suffix = self.get_parameter(
            'speech_suffix').get_parameter_value().string_value
        self.clicked_point_yaw = self.get_parameter(
            'clicked_point_yaw').get_parameter_value().double_value
        self.base_frame = self.get_parameter(
            'base_frame').get_parameter_value().string_value

        self.data = self._load()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.create_subscription(
            PointStamped, '/clicked_point', self.on_clicked_point, 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/patrol_points_markers', 10)
        self.create_timer(0.5, self.publish_markers)
        self.create_service(Trigger, '/patrol/undo', self.on_undo)
        self.create_service(Trigger, '/patrol/add_here', self.on_add_here)

        self.get_logger().info(
            f'可视化录点中，写入文件：{self.points_file}（当前 '
            f'{len(self.data["patrol_points"])} 个点）')
        self.get_logger().info(
            'RViz 选 “2D Goal Pose”（带朝向）或 “Publish Point”（yaw 取参数 '
            f'clicked_point_yaw={self.clicked_point_yaw}）点击地图即可添加')
        self.get_logger().info(
            '记录机器人当前位置：ros2 service call /patrol/add_here std_srvs/srv/Trigger')
        self.get_logger().info(
            '撤销最后一个点：ros2 service call /patrol/undo std_srvs/srv/Trigger')

    # ==================== 文件读写 ====================
    def _load(self):
        raw = {}
        if os.path.exists(self.points_file):
            with open(self.points_file, 'r', encoding='utf-8') as fp:
                raw = yaml.safe_load(fp) or {}
        if not isinstance(raw.get('patrol_points', []), list):
            raise ValueError(f'{self.points_file} 中的 patrol_points 不是列表')

        # 固定 top 字段顺序，其余自定义字段原样保留
        data = {
            'loop': raw.get('loop', False),
            'wait_time': raw.get('wait_time', 2.0),
            'patrol_points': raw.get('patrol_points') or [],
        }
        for key, value in raw.items():
            if key not in data:
                data[key] = value
        return data

    def _backup_once(self):
        """首次覆盖非本工具生成的文件时留一份 .bak，避免手写内容丢失。"""
        if not os.path.exists(self.points_file):
            return
        with open(self.points_file, 'r', encoding='utf-8') as fp:
            first_line = fp.readline()
        if '由 record_points.py 更新' in first_line:
            return
        backup = self.points_file + '.bak'
        if not os.path.exists(backup):
            shutil.copyfile(self.points_file, backup)
            self.get_logger().info(f'已备份原配置文件到 {backup}')

    def _save(self):
        self._backup_once()
        directory = os.path.dirname(self.points_file)
        if directory:
            os.makedirs(directory, exist_ok=True)
        text = yaml.safe_dump(
            self.data, allow_unicode=True, sort_keys=False,
            default_flow_style=False)
        with open(self.points_file, 'w', encoding='utf-8') as fp:
            fp.write('\n'.join(HEADER) + '\n' + text)

    # ==================== 录点 / 撤销 ====================
    def _append_point(self, x, y, yaw, source):
        index = len(self.data['patrol_points']) + 1
        name = f'P{index}'
        point = {
            'name': name,
            'x': round(float(x), 2),
            'y': round(float(y), 2),
            'yaw': round(float(yaw), 2),
            'speech': f'已到达{name}，{self.speech_suffix}',
        }
        self.data['patrol_points'].append(point)
        self._save()
        self.get_logger().info(
            f'已记录 {name}（{source}）：x={point["x"]}, y={point["y"]}, '
            f'yaw={point["yaw"]}')
        return point

    def on_goal(self, msg):
        """RViz 的 2D Goal Pose：带朝向。"""
        self._append_point(
            msg.pose.position.x, msg.pose.position.y,
            quat_to_yaw(msg.pose.orientation), '2D Goal Pose')

    def on_clicked_point(self, msg):
        """RViz 的 Publish Point：只有坐标，朝向取参数 clicked_point_yaw。"""
        self._append_point(
            msg.point.x, msg.point.y, self.clicked_point_yaw, 'Publish Point')

    def on_add_here(self, request, response):
        """服务调用：把机器人当前位置（map->base_frame）记为巡检点。"""
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', self.base_frame, Time())
        except Exception as exc:  # noqa: BLE001
            response.success = False
            response.message = (
                f'查询 {self.base_frame} 在 map 下的位姿失败：{exc}')
            self.get_logger().warn(response.message)
            return response

        translation = transform.transform.translation
        yaw = quat_to_yaw(transform.transform.rotation)
        point = self._append_point(
            translation.x, translation.y, yaw, '当前位置')
        response.success = True
        response.message = (
            f'已记录 {point["name"]}：x={point["x"]}, y={point["y"]}, '
            f'yaw={point["yaw"]}')
        return response

    def on_undo(self, request, response):
        points = self.data['patrol_points']
        if points:
            removed = points.pop()
            self._save()
            response.success = True
            response.message = f'已撤销 {removed.get("name", "")}'
            self.get_logger().info(response.message)
        else:
            response.success = False
            response.message = '没有可撤销的巡检点'
        return response

    # ==================== 可视化 ====================
    def publish_markers(self):
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        for index, point in enumerate(self.data['patrol_points'], start=1):
            yaw = float(point.get('yaw', 0.0))
            arrow = Marker()
            arrow.header.frame_id = 'map'
            arrow.header.stamp = self.get_clock().now().to_msg()
            arrow.ns = 'patrol_points'
            arrow.id = index
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = float(point.get('x', 0.0))
            arrow.pose.position.y = float(point.get('y', 0.0))
            arrow.pose.position.z = 0.05
            arrow.pose.orientation.z = math.sin(yaw / 2.0)
            arrow.pose.orientation.w = math.cos(yaw / 2.0)
            arrow.scale.x = 0.45
            arrow.scale.y = 0.07
            arrow.scale.z = 0.1
            arrow.color.r = 1.0
            arrow.color.g = 0.55
            arrow.color.b = 0.0
            arrow.color.a = 1.0
            markers.markers.append(arrow)

            label = Marker()
            label.header = arrow.header
            label.ns = 'patrol_labels'
            label.id = index
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = arrow.pose.position.x
            label.pose.position.y = arrow.pose.position.y
            label.pose.position.z = 0.4
            label.pose.orientation.w = 1.0
            label.scale.z = 0.25
            label.color.r = 1.0
            label.color.g = 1.0
            label.color.b = 1.0
            label.color.a = 1.0
            label.text = f'{index}.{point.get("name", "")}'
            markers.markers.append(label)

        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = PointRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
