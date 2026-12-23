"""启动 Nav2（地图 + AMCL + 规划/控制）。

参数默认取自 fishbot_robot 的 share；统一入口 robot.launch.py 会按档案显式传入。
支持通过 planner 参数切换全局规划器：
    ros2 launch patrol_bringup nav2.launch.py planner:=navfn
    ros2 launch patrol_bringup nav2.launch.py planner:=smac use_rviz:=false
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 每种规划器只覆盖必要参数，其余（costmap、控制器、行为树）保持基准配置
PLANNERS = {
    'navfn': {
        'name': 'NavFn（Dijkstra）',
        'plugin': 'nav2_navfn_planner/NavfnPlanner',
        'params': {
            'tolerance': 0.5,
            'use_astar': False,
            'allow_unknown': True,
        },
    },
    'navfn_astar': {
        'name': 'NavFn（A*）',
        'plugin': 'nav2_navfn_planner/NavfnPlanner',
        'params': {
            'tolerance': 0.25,
            'use_astar': True,
            'allow_unknown': True,
        },
    },
    'smac': {
        'name': 'Smac 2D（A* + 平滑）',
        'plugin': 'nav2_smac_planner/SmacPlanner2D',
        'params': {
            'tolerance': 0.25,
            'downsample_costmap': True,
            'downsampling_factor': 2,
            'allow_unknown': True,
            'max_iterations': 1000000,
            'max_on_approach_iterations': 1000,
            'use_final_approach_orientation': False,
        },
    },
    'theta': {
        'name': 'Theta*（任意角度）',
        'plugin': 'nav2_theta_star_planner/ThetaStarPlanner',
        'params': {
            'how_many_corners': 8,
            'w_euc_cost': 1.0,
            'w_traversal_cost': 2.0,
            'allow_unknown': True,
            'use_final_approach_orientation': False,
        },
    },
}


def _planner_params_file(base_file, planner):
    """把基准参数复制一份，只替换 planner_server 的插件与参数。"""
    config = PLANNERS[planner]
    with open(base_file, 'r', encoding='utf-8') as fp:
        data = yaml.safe_load(fp) or {}
    server = data.setdefault('planner_server', {}).setdefault(
        'ros__parameters', {})
    plugins = server.get('planner_plugins') or ['GridBased']
    plugin_key = plugins[0]
    plugin_config = {'plugin': config['plugin']}
    plugin_config.update(config['params'])
    server[plugin_key] = plugin_config

    path = os.path.join(
        tempfile.gettempdir(), f'nav2_{planner}.yaml')
    with open(path, 'w', encoding='utf-8') as fp:
        yaml.safe_dump(data, fp, allow_unicode=True, sort_keys=False)
    return path


def _launch_setup(context, *args, **kwargs):
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    planner = LaunchConfiguration('planner').perform(context).strip().lower()
    if planner not in PLANNERS:
        planner = 'navfn'

    base_params = LaunchConfiguration('params_file').perform(context)
    params_file = _planner_params_file(base_params, planner)

    map_yaml = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            # 必须显式传 Python 布尔写法：robot.launch.py 顶层也声明了 slam
            # （默认小写 'false'），LaunchContext 同名参数不会被子 launch 默认值覆盖，
            # 导致 nav2_bringup 内部 eval("not false") 报 NameError
            'slam': 'False',
        }.items(),
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
        additional_env={'XDG_CURRENT_DESKTOP': 'QT', 'QT_QPA_PLATFORMTHEME': ''},
        output='screen',
    )

    return [bringup, rviz2]


def generate_launch_description():
    robot_share = get_package_share_directory('fishbot_robot')
    default_map = os.path.join(robot_share, 'map', 'fishbot_map.yaml')
    default_params = os.path.join(robot_share, 'params', 'nav2_params.yaml')
    default_rviz = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'rviz', 'nav2_default_view.rviz')

    planner_choices = ' / '.join(f'{key}={value["name"]}'
                                 for key, value in PLANNERS.items())

    return LaunchDescription([
        SetEnvironmentVariable('XDG_CURRENT_DESKTOP', 'QT'),
        SetEnvironmentVariable('QT_QPA_PLATFORMTHEME', ''),
        DeclareLaunchArgument('robot', default_value='fishbot',
                              description='机器人 id（用于进程归属）'),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='地图 yaml 文件'),
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Nav2 基准参数文件（机器人专属）'),
        DeclareLaunchArgument('planner', default_value='navfn',
                              description=f'全局规划器：{planner_choices}'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='使用 Gazebo 仿真时间'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='自动激活所有生命周期节点'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='是否同时启动 RViz'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz,
                              description='RViz 配置文件（默认 Nav2 官方配置）'),
        OpaqueFunction(function=_launch_setup),
    ])
