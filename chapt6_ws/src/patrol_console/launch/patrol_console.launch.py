"""启动巡检 Web 控制台。

    ros2 launch patrol_console patrol_console.launch.py
    ros2 launch patrol_console patrol_console.launch.py port:=9090 use_sim_time:=false

控制台本身不启动仿真/Nav2，需要时用页面上的“建图/导航”按钮，
或另开终端启动 gazebo.launch.py。

默认同时启动 fishbot_patrol 的语音播放服务（/speech_text），
不需要时加 speech_enabled:=false。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('patrol_console')
    default_params = os.path.join(pkg_share, 'config', 'console_params.yaml')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    host = LaunchConfiguration('host')
    port = LaunchConfiguration('port')
    speech_enabled = LaunchConfiguration('speech_enabled')

    console = Node(
        package='patrol_console',
        executable='console_server.py',
        name='console_gateway',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'host': host,
                'port': port,
            },
        ],
    )

    # 语音播放服务：收到 /speech_text 后调用 espeak-ng / spd-say 朗读
    speech_server = Node(
        package='fishbot_patrol',
        executable='speech_text_server.py',
        name='speech_text_server',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(speech_enabled),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='控制台参数文件'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='使用 Gazebo 仿真时间'),
        DeclareLaunchArgument('host', default_value='0.0.0.0',
                              description='HTTP 监听地址'),
        DeclareLaunchArgument('port', default_value='8080',
                              description='HTTP 监听端口'),
        DeclareLaunchArgument('speech_enabled', default_value='true',
                              description='同时启动 /speech_text 语音播放服务'),
        speech_server,
        console,
    ])
