# 在 RViz 中显示机器人（只做模型可视化）
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('fishbot_robot')

    default_model = os.path.join(pkg_share, 'urdf', 'fishbot.urdf.xacro')
    default_rviz = os.path.join(pkg_share, 'rviz', 'fishbot_display.rviz')

    model = LaunchConfiguration('model')
    rviz_config = LaunchConfiguration('rviz_config')
    use_gui = LaunchConfiguration('use_gui')

    # xacro -> URDF 字符串，作为 robot_description 参数
    robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        output='screen',
    )

    # 部分 GNOME/Wayland 环境下 Qt 程序会因 gtk 主题插件崩溃
    qt_env = {'XDG_CURRENT_DESKTOP': 'QT', 'QT_QPA_PLATFORMTHEME': ''}

    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        condition=IfCondition(use_gui),
        additional_env=qt_env,
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        condition=UnlessCondition(use_gui),
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        additional_env=qt_env,
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='fishbot',
                              description='机器人 id（用于进程归属）'),
        DeclareLaunchArgument('model', default_value=default_model,
                              description='机器人模型文件（xacro/urdf）'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz,
                              description='RViz 配置文件'),
        DeclareLaunchArgument('use_gui', default_value='true',
                              description='是否使用带滑块的 joint_state_publisher_gui'),
        robot_state_publisher,
        joint_state_publisher_gui,
        joint_state_publisher,
        rviz2,
    ])
