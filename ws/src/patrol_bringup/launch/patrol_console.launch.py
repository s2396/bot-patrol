"""启动巡检 Web 控制台。

    ros2 launch patrol_bringup patrol_console.launch.py robot:=fishbot
    ros2 launch patrol_bringup patrol_console.launch.py port:=9090 use_sim_time:=false

控制台本身不启动仿真/Nav2，需要时用页面上的「建图/导航」按钮，
或 ros2 launch patrol_bringup robot.launch.py nav:=true。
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
    robot = LaunchConfiguration('robot')
    robot_profile = LaunchConfiguration('robot_profile')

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
                'robot': robot,
                'robot_profile': robot_profile,
            },
        ],
    )

    # 语音播放服务按行调用 espeak-ng / spd-say
    speech_server = Node(
        package='patrol_missions',
        executable='speech_text_server.py',
        name='speech_text_server',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(speech_enabled),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='fishbot',
                              description='机器人 id（决定加载哪份 Robot Profile）'),
        DeclareLaunchArgument('robot_profile', default_value='',
                              description='显式指定档案路径，留空按 robot 自动发现'),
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
