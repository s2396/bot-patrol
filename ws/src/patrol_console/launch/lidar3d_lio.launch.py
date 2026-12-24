"""3D LiDAR + 6DoF IMU 的 GICP/LIO 节点启动文件（由建图模式伴随启动）。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='go2'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('points_topic', default_value='/lidar3d/points'),
        DeclareLaunchArgument('imu_topic', default_value='/imu'),
        DeclareLaunchArgument('sensor_frame', default_value='lidar3d_link'),
        DeclareLaunchArgument('imu_frame', default_value='imu_link'),
        DeclareLaunchArgument('odom_topic', default_value='/lidar3d/odom'),
        DeclareLaunchArgument('map_topic', default_value='/lidar3d/map'),
        Node(
            package='patrol_console',
            executable='lidar3d_lio_node',
            name='lidar3d_lio',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'points_topic': LaunchConfiguration('points_topic'),
                'imu_topic': LaunchConfiguration('imu_topic'),
                'odom_topic': LaunchConfiguration('odom_topic'),
                'map_topic': LaunchConfiguration('map_topic'),
                'sensor_frame': LaunchConfiguration('sensor_frame'),
                'imu_frame': LaunchConfiguration('imu_frame'),
            }],
        ),
    ])
