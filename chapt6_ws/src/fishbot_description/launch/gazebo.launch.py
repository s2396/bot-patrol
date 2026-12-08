# 6.4.1 ~ 6.4.4
# 启动 Gazebo 世界 -> 加载机器人模型 -> 差速插件接收 /cmd_vel 控制
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('fishbot_description')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    default_model = os.path.join(pkg_share, 'urdf', 'fishbot.urdf.xacro')
    default_world = os.path.join(pkg_share, 'world', 'fishbot_world.world')
    default_rviz = os.path.join(pkg_share, 'rviz', 'fishbot_gazebo.rviz')

    model = LaunchConfiguration('model')
    world = LaunchConfiguration('world')
    rviz_config = LaunchConfiguration('rviz_config')
    use_rviz = LaunchConfiguration('use_rviz')
    gui = LaunchConfiguration('gui')

    robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)

    # 启动 Gazebo 服务端（加载世界）与客户端（图形界面）
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world, 'verbose': 'true'}.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gzclient.launch.py')),
        condition=IfCondition(gui),
    )

    # 发布 robot_description 与 TF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    # 把 robot_description 描述的模型生成到 Gazebo 中
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        # 生成高度贴近地面：原来 0.02 会让机器人下落 2cm 再稳定，
        # 落地抖动期间采到的扫描会在原点糊成一团黑点
        arguments=['-topic', 'robot_description', '-entity', 'fishbot', '-z', '0.005'],
        output='screen',
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
        additional_env={'XDG_CURRENT_DESKTOP': 'QT', 'QT_QPA_PLATFORMTHEME': ''},
        output='screen',
    )

    return LaunchDescription([
        # 部分 GNOME/Wayland 环境下 Qt 程序（gzclient、rviz2）会因 gtk 主题插件崩溃
        SetEnvironmentVariable('XDG_CURRENT_DESKTOP', 'QT'),
        SetEnvironmentVariable('QT_QPA_PLATFORMTHEME', ''),
        DeclareLaunchArgument('model', default_value=default_model,
                              description='机器人模型文件（xacro/urdf）'),
        DeclareLaunchArgument('world', default_value=default_world,
                              description='Gazebo 世界文件'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz,
                              description='RViz 配置文件'),
        DeclareLaunchArgument('use_rviz', default_value='false',
                              description='是否同时启动 RViz'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='是否启动 Gazebo 图形界面'),
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_entity,
        rviz2,
    ])
