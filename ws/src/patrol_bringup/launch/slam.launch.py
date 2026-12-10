"""建图模式：启动 slam_toolbox 在线异步建图。

默认参数在 patrol_bringup/config/slam_params.yaml；机器人档案可用
params.slam 覆盖，统一入口会显式传入。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    slam_toolbox_share = get_package_share_directory('slam_toolbox')
    bringup_share = get_package_share_directory('patrol_bringup')
    default_params = os.path.join(
        bringup_share, 'config', 'slam_params.yaml')

    slam_params_file = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    online_async = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_share, 'launch',
                         'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='fishbot',
                              description='机器人 id（用于进程归属）'),
        DeclareLaunchArgument('slam_params_file', default_value=default_params,
                              description='slam_toolbox 参数文件'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='使用 Gazebo 仿真时间'),
        online_async,
    ])
