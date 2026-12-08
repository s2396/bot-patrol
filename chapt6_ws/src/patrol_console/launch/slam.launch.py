"""建图模式：启动 slam_toolbox 在线异步建图。

由控制台页面的“建图”按钮通过 ros2 launch 调用：
    ros2 launch patrol_console slam.launch.py
    ros2 launch patrol_console slam.launch.py slam_params_file:=/path/to.yaml

建图完成后在页面上“保存地图”，控制台会调用 map_saver_cli 落地 yaml/pgm。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    slam_toolbox_share = get_package_share_directory('slam_toolbox')
    # 用本包调好的参数（传感器量程 8m、雷达 10Hz、抗噪阈值），
    # 而不是 slam_toolbox 给真实 10~15Hz 雷达准备的出厂默认值
    console_share = get_package_share_directory('patrol_console')
    default_params = os.path.join(console_share, 'config', 'slam_params.yaml')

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
        DeclareLaunchArgument('slam_params_file', default_value=default_params,
                              description='slam_toolbox 参数文件'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='使用 Gazebo 仿真时间'),
        online_async,
    ])
