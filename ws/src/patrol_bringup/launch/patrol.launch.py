# 巡检任务启动：语音播放服务节点 + 巡检控制节点
# 使用前先启动仿真与导航：
#   ros2 launch patrol_bringup robot.launch.py nav:=true
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('patrol_missions')

    default_params = os.path.join(pkg_share, 'config', 'patrol_params.yaml')
    default_points = os.path.join(pkg_share, 'config', 'patrol_points.yaml')
    default_save_dir = os.path.expanduser('~/bot/patrol_images')

    params_file = LaunchConfiguration('params_file')
    points_file = LaunchConfiguration('points_file')
    image_save_dir = LaunchConfiguration('image_save_dir')
    image_topic = LaunchConfiguration('image_topic')
    speech_service = LaunchConfiguration('speech_service')
    use_sim_time = LaunchConfiguration('use_sim_time')
    speech_enabled = LaunchConfiguration('speech_enabled')

    speech_text_server = Node(
        package='patrol_missions',
        executable='speech_text_server.py',
        name='speech_text_server',
        parameters=[params_file, {
            'service_name': speech_service,
            'use_sim_time': use_sim_time,
        }],
        condition=IfCondition(speech_enabled),
        output='screen',
    )

    # 不指定 name，保持节点内部名称 patrol_node
    patrol_node = Node(
        package='patrol_missions',
        executable='patrol_node.py',
        parameters=[params_file, {
            'patrol_points_file': points_file,
            'image_save_dir': image_save_dir,
            'image_topic': image_topic,
            'speech_service': speech_service,
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='fishbot',
                              description='机器人 id（用于进程归属）'),
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='巡检系统节点参数文件'),
        DeclareLaunchArgument('points_file', default_value=default_points,
                              description='导航点配置文件'),
        DeclareLaunchArgument('image_save_dir', default_value=default_save_dir,
                              description='巡检图像保存目录'),
        DeclareLaunchArgument('image_topic', default_value='/camera_sensor/image_raw',
                              description='相机图像话题（默认取档案接口映射）'),
        DeclareLaunchArgument('speech_service', default_value='/speech_text',
                              description='语音播报服务名（默认取档案接口映射）'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='使用 Gazebo 仿真时间'),
        DeclareLaunchArgument('speech_enabled', default_value='true',
                              description='是否启动语音播放服务节点'),
        speech_text_server,
        patrol_node,
    ])
