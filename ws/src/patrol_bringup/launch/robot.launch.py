"""平台唯一启动入口：按 Robot Profile 组装一次 Bringup。

    # 仿真 + 建图（无导航）
    ros2 launch patrol_bringup robot.launch.py slam:=true

    # 仿真 + 导航
    ros2 launch patrol_bringup robot.launch.py nav:=true

    # 真机（跳过 Gazebo）：world:=none
    ros2 launch patrol_bringup robot.launch.py world:=none robot:=go2 nav:=true

    # 仿真 + 导航 + 巡检
    ros2 launch patrol_bringup robot.launch.py nav:=true missions:=true

机器人包不提供 launch；本文件只消费档案里的资产与参数引用。
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _load_profile(robot):
    package = robot if robot.endswith('_robot') else f'{robot}_robot'
    share = get_package_share_directory(package)
    path = os.path.join(share, 'config', 'robot_profile.yaml')
    if not os.path.isfile(path):
        raise RuntimeError(
            f'机器人 {robot} 没有档案：{path}（包 {package} 是否已编译？）')
    with open(path, 'r', encoding='utf-8') as fp:
        data = yaml.safe_load(fp) or {}
    return package, share, data


def _resolve(ref, default_package=''):
    """把档案里的 {package, path} 解析成绝对路径。"""
    if not ref:
        return ''
    if isinstance(ref, str):
        package, path = default_package, ref
    else:
        package = str(ref.get('package') or default_package)
        path = str(ref.get('path') or '')
    if not path:
        return ''
    if os.path.isabs(path):
        return os.path.abspath(os.path.expanduser(path))
    if not package:
        return ''
    try:
        base = get_package_share_directory(package)
    except Exception:  # noqa: BLE001
        return ''
    return os.path.normpath(os.path.join(base, path))


def _include(name, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('patrol_bringup'), 'launch',
            f'{name}.launch.py')),
        launch_arguments=arguments.items(),
    )


def _flag(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in (
        'true', '1', 'yes', 'on')


def _setup(context, *args, **kwargs):
    robot = LaunchConfiguration('robot').perform(context).strip() or 'fishbot'
    package, share, profile = _load_profile(robot)
    bringup_share = get_package_share_directory('patrol_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')

    # ---------- 场地 ----------
    world_arg = LaunchConfiguration('world').perform(context).strip()
    if not world_arg:
        world = _resolve(profile.get('world'), 'patrol_bringup')
    elif world_arg == 'none':
        world = 'none'
    elif os.path.isabs(world_arg) or os.path.isfile(world_arg):
        world = world_arg
    else:
        name = world_arg if world_arg.endswith('.world') else f'{world_arg}.world'
        candidate = os.path.join(bringup_share, 'world', name)
        world = candidate if os.path.isfile(candidate) else world_arg

    # ---------- 模型 ----------
    model = LaunchConfiguration('model').perform(context).strip()
    if not model:
        model = _resolve(
            profile.get('sim.model_path'), package) or os.path.join(
                share, 'urdf', f'{robot}.urdf.xacro')

    # ---------- 机器人参数 ----------
    map_yaml = LaunchConfiguration('map').perform(context).strip() or _resolve(
        profile.get('factory_map'), package)
    nav2_params = _resolve(profile.get('params.nav2'), package)
    slam_params = _resolve(profile.get('params.slam'), 'patrol_bringup')

    actions = []
    if world != 'none':
        actions.append(_include('gazebo', {
            'robot': robot,
            'model': model,
            'world': world,
            'gui': LaunchConfiguration('gui'),
            'use_rviz': LaunchConfiguration('use_rviz'),
        }))

    if _flag(context, 'slam'):
        arguments = {
            'robot': robot,
            'use_sim_time': use_sim_time,
        }
        if slam_params:
            arguments['slam_params_file'] = slam_params
        actions.append(_include('slam', arguments))

    if _flag(context, 'nav'):
        arguments = {
            'robot': robot,
            'use_sim_time': use_sim_time,
            'use_rviz': LaunchConfiguration('use_rviz'),
            'planner': LaunchConfiguration('planner'),
        }
        if map_yaml:
            arguments['map'] = map_yaml
        if nav2_params:
            arguments['params_file'] = nav2_params
        actions.append(_include('nav2', arguments))

    if _flag(context, 'missions'):
        arguments = {
            'robot': robot,
            'use_sim_time': use_sim_time,
        }
        image_save_dir = LaunchConfiguration(
            'image_save_dir').perform(context).strip()
        if image_save_dir:
            arguments['image_save_dir'] = image_save_dir
        camera = profile.get('interfaces.camera')
        speech = profile.get('interfaces.speech_service')
        if camera:
            arguments['image_topic'] = camera
        if speech:
            arguments['speech_service'] = speech
        actions.append(_include('patrol', arguments))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='fishbot',
                              description='机器人 id（决定加载哪份 Robot Profile）'),
        DeclareLaunchArgument('world', default_value='',
                              description='场地名或 world 路径；none 表示真机（跳过 Gazebo）'),
        DeclareLaunchArgument('model', default_value='',
                              description='覆写模型文件（默认取档案 sim.model_path）'),
        DeclareLaunchArgument('map', default_value='',
                              description='覆写导航地图（默认取档案 factory_map）'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='是否启动 slam_toolbox 建图'),
        DeclareLaunchArgument('nav', default_value='false',
                              description='是否启动 Nav2 导航'),
        DeclareLaunchArgument('missions', default_value='false',
                              description='是否启动巡检任务与语音服务'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='是否启动 Gazebo 图形界面'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='使用仿真时间（真机设为 false）'),
        DeclareLaunchArgument('use_rviz', default_value='false',
                              description='是否启动 RViz'),
        DeclareLaunchArgument('planner', default_value='navfn',
                              description='全局规划器：navfn / navfn_astar / smac / theta'),
        DeclareLaunchArgument('image_save_dir', default_value='',
                              description='巡检照片目录（留空用 patrol 默认）'),
        OpaqueFunction(function=_setup),
    ])
