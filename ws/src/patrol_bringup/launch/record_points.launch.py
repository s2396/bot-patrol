# 可视化录制巡检路线：RViz 里点 2D Goal Pose，点位自动写入导航点配置文件
#   ros2 launch patrol_bringup record_points.launch.py \
#     points_file:=$HOME/bot/ws/src/patrol_missions/config/patrol_points.yaml
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('patrol_missions')
    default_points = os.path.join(pkg_share, 'config', 'patrol_points.yaml')

    points_file = LaunchConfiguration('points_file')
    speech_suffix = LaunchConfiguration('speech_suffix')
    clicked_point_yaw = LaunchConfiguration('clicked_point_yaw')
    base_frame = LaunchConfiguration('base_frame')
    use_sim_time = LaunchConfiguration('use_sim_time')

    record_points = Node(
        package='patrol_missions',
        executable='record_points.py',
        parameters=[{
            'points_file': points_file,
            'speech_suffix': speech_suffix,
            'clicked_point_yaw': clicked_point_yaw,
            'base_frame': base_frame,
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='fishbot',
                              description='机器人 id（用于进程归属）'),
        DeclareLaunchArgument('points_file', default_value=default_points,
                              description='要写入的导航点配置文件'),
        DeclareLaunchArgument('speech_suffix', default_value='巡检正常',
                              description='每个巡检点默认播报内容的后缀'),
        DeclareLaunchArgument('clicked_point_yaw', default_value='0.0',
                              description='使用 Publish Point 录点时的默认朝向'),
        DeclareLaunchArgument('base_frame', default_value='base_footprint',
                              description='add_here 服务记录位姿所用的机器人基坐标系'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='使用 Gazebo 仿真时间'),
        record_points,
    ])
