# 7.5 巡检系统启动：语音播放服务节点 + 巡检控制节点
# 使用前先启动仿真与导航：
#   ros2 launch fishbot_description gazebo.launch.py
#   ros2 launch fishbot_description nav2.launch.py
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('fishbot_patrol')

    default_params = os.path.join(pkg_share, 'config', 'patrol_params.yaml')
    default_points = os.path.join(pkg_share, 'config', 'patrol_points.yaml')
    # 巡检图像放在项目根目录下（与 chapt6_ws 同级），方便查看
    default_save_dir = os.path.expanduser('~/chapt6/patrol_images')

    params_file = LaunchConfiguration('params_file')
    points_file = LaunchConfiguration('points_file')
    image_save_dir = LaunchConfiguration('image_save_dir')
    use_sim_time = LaunchConfiguration('use_sim_time')
    speech_enabled = LaunchConfiguration('speech_enabled')

    speech_text_server = Node(
        package='fishbot_patrol',
        executable='speech_text_server.py',
        name='speech_text_server',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        condition=IfCondition(speech_enabled),
        output='screen',
    )

    # 不指定 name，保持节点内部名称 patrol_node：
    # 否则 launch 的 __node 重映射会把同进程内的 BasicNavigator 也改名，造成节点重名
    patrol_node = Node(
        package='fishbot_patrol',
        executable='patrol_node.py',
        parameters=[params_file, {
            'patrol_points_file': points_file,
            'image_save_dir': image_save_dir,
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='巡检系统节点参数文件'),
        DeclareLaunchArgument('points_file', default_value=default_points,
                              description='导航点配置文件'),
        DeclareLaunchArgument('image_save_dir', default_value=default_save_dir,
                              description='巡检图像保存目录'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='使用 Gazebo 仿真时间'),
        DeclareLaunchArgument('speech_enabled', default_value='true',
                              description='是否启动语音播放服务节点'),
        speech_text_server,
        patrol_node,
    ])
