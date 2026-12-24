# 平台仿真启动：Gazebo 世界 -> 加载机器人模型 -> 差速插件接收运动指令
# 机器人包不提供 launch，模型/世界都通过参数注入。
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
    bringup_share = get_package_share_directory('patrol_bringup')
    robot_share = get_package_share_directory('fishbot_robot')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    default_model = os.path.join(robot_share, 'urdf', 'fishbot.urdf.xacro')
    default_world = os.path.join(bringup_share, 'world', 'fishbot_world.world')
    default_rviz = os.path.join(robot_share, 'rviz', 'fishbot_gazebo.rviz')

    robot = LaunchConfiguration('robot')
    model = LaunchConfiguration('model')
    world = LaunchConfiguration('world')
    rviz_config = LaunchConfiguration('rviz_config')
    use_rviz = LaunchConfiguration('use_rviz')
    gui = LaunchConfiguration('gui')

    robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)

    world_assets = os.path.join(bringup_share, 'world', 'assets')
    resource_path = ':'.join(p for p in (
        world_assets,
        os.environ.get('GAZEBO_RESOURCE_PATH', ''),
        '/usr/share/gazebo-11',
    ) if p)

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

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        # 生成高度贴近地面：0.02 会让机器人下落 2cm 再稳定，落地抖动会糊出黑点
        arguments=['-topic', 'robot_description', '-entity', robot, '-z', '0.005'],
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
        # 部分 GNOME/Wayland 环境下 Qt 程序会因 gtk 主题插件崩溃
        SetEnvironmentVariable('XDG_CURRENT_DESKTOP', 'QT'),
        SetEnvironmentVariable('QT_QPA_PLATFORMTHEME', ''),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', resource_path),
        DeclareLaunchArgument('robot', default_value='fishbot',
                              description='机器人 id（用于进程归属与模型实体名）'),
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
