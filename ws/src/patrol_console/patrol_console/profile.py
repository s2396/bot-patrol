"""Robot Profile 的发现、加载与校验。

平台不保存机器人清单：档案由 ament 索引发现——包名以 `_robot` 结尾，
且 `share/<包名>/config/robot_profile.yaml` 存在即视为可接入机器狗。
换机器人 = 换一个包 + 换一份档案，平台代码不做分派。
"""
import os

import yaml

PROFILE_ENV = 'PATROL_ROBOT_PROFILE'
PROFILE_RELPATH = os.path.join('config', 'robot_profile.yaml')
SCHEMA_VERSION = 1

# 档案里必须存在的接口；tiers 只是给界面/校验用的分档
REQUIRED_INTERFACES = ('base_frame', 'map_frame', 'navigate_to_pose')
OPTIONAL_INTERFACES = ('odom', 'scan', 'imu', 'camera', 'camera_info',
                       'depth_points', 'map', 'costmap', 'plan', 'amcl_pose',
                       'initial_pose', 'speech_service')


class ProfileError(ValueError):
    """档案不存在或无法解析。"""


def _share(package):
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory(package)


def discover_profiles():
    """返回 {robot_id: profile_path}，按包名 <id>_robot 约定发现。"""
    try:
        from ament_index_python.packages import get_packages_with_prefixes
    except Exception:  # noqa: BLE001
        return {}
    found = {}
    for name in get_packages_with_prefixes():
        if not name.endswith('_robot'):
            continue
        try:
            path = os.path.join(_share(name), PROFILE_RELPATH)
        except Exception:  # noqa: BLE001
            continue
        if os.path.isfile(path):
            found[name[:-len('_robot')]] = path
    return found


def resolve_profile_path(robot='', profile_path=''):
    """把 robot id / 包名 / 显式路径 / 环境变量解析成档案绝对路径。

    找不到时返回空串（由调用方决定是否回退），不会抛异常。
    """
    if profile_path:
        path = os.path.abspath(os.path.expanduser(str(profile_path)))
        return path if os.path.isfile(path) else ''

    env = os.environ.get(PROFILE_ENV, '').strip()
    if not robot and env:
        path = os.path.abspath(os.path.expanduser(env))
        return path if os.path.isfile(path) else ''

    robot = str(robot or '').strip()
    profiles = discover_profiles()
    if robot:
        if robot in profiles:
            return profiles[robot]
        package = robot if robot.endswith('_robot') else f'{robot}_robot'
        try:
            path = os.path.join(_share(package), PROFILE_RELPATH)
        except Exception:  # noqa: BLE001
            return ''
        return path if os.path.isfile(path) else ''

    if env:
        path = os.path.abspath(os.path.expanduser(env))
        if os.path.isfile(path):
            return path
    if profiles:
        # 稳定顺序，避免同一个工作空间里出现随机机器人
        return profiles[sorted(profiles)[0]]
    return ''


class RobotProfile:
    """一份只读的机器人档案视图。"""

    def __init__(self, data=None, path=''):
        self.data = data if isinstance(data, dict) else {}
        self.path = path
        self.id = str(self.data.get('id') or '')
        self.label = str(self.data.get('label') or self.id)
        self.package = str(self.data.get('package') or '')
        self.description_package = str(
            self.data.get('description_package') or self.package)

    # ---------- 读取 ----------
    def get(self, dotted, default=None):
        node = self.data
        for key in str(dotted).split('.'):
            if not isinstance(node, dict) or key not in node:
                return default
            node = node[key]
        return node if node is not None else default

    def topic(self, key, default=''):
        return str(self.get(f'interfaces.{key}', default) or default)

    def frame(self, key, default=''):
        return str(self.get(f'interfaces.{key}', default) or default)

    def bringup(self, key, default=''):
        return str(self.get(f'bringup.{key}', default) or default)

    def motion(self):
        return self.get('motion', {}) or {}

    def motion_command(self, default='/cmd_vel'):
        return str(self.motion().get('command') or default)

    def sim(self):
        return self.get('sim', {}) or {}

    def sim_model(self, default=''):
        return str(self.sim().get('model') or default)

    # ---------- 路径解析 ----------
    def resolve(self, ref):
        """把 {package, path} 或相对路径解析成绝对路径；失败返回空串。"""
        if not ref:
            return ''
        if isinstance(ref, str):
            ref = {'package': self.package, 'path': ref}
        if not isinstance(ref, dict):
            return ''
        path = str(ref.get('path') or '')
        if not path:
            return ''
        if os.path.isabs(path):
            return os.path.abspath(os.path.expanduser(path))
        package = str(ref.get('package') or self.package)
        if not package:
            return ''
        try:
            base = _share(package)
        except Exception:  # noqa: BLE001
            return ''
        return os.path.normpath(os.path.join(base, path))

    def nav2_params(self):
        return self.resolve(self.get('params.nav2'))

    def slam_params(self):
        return self.resolve(self.get('params.slam'))

    def factory_map(self):
        return self.resolve(self.get('factory_map'))

    def world(self):
        return self.resolve(self.get('world'))

    # ---------- 校验 ----------
    def validate(self):
        """返回错误列表；空列表表示档案可用。"""
        errors = []
        if not self.data:
            return ['档案为空']
        schema = self.get('schema')
        if schema != SCHEMA_VERSION:
            errors.append(f'schema 应为 {SCHEMA_VERSION}，实际 {schema!r}')
        if not self.id:
            errors.append('缺少 id')
        if not self.package:
            errors.append('缺少 package')
        else:
            try:
                _share(self.package)
            except Exception:  # noqa: BLE001
                errors.append(f'package 未安装或不可索引：{self.package}')

        interfaces = self.get('interfaces', {}) or {}
        for key in REQUIRED_INTERFACES:
            if not interfaces.get(key):
                errors.append(f'缺少必需接口 interfaces.{key}')

        motion = self.motion()
        if not motion.get('command'):
            errors.append('缺少 motion.command')
        if motion.get('holonomic') is None:
            errors.append('缺少 motion.holonomic')
        for key in ('max_linear', 'max_angular'):
            value = motion.get(key)
            if value is None or float(value) <= 0:
                errors.append(f'motion.{key} 必须为正数')

        for key in ('gazebo', 'nav2', 'slam'):
            spec = self.bringup(key)
            if spec and '/' not in spec:
                errors.append(f'bringup.{key} 应为 "包名/launch文件"：{spec!r}')

        for name, ref in (('params.nav2', self.get('params.nav2')),
                          ('params.slam', self.get('params.slam')),
                          ('factory_map', self.get('factory_map')),
                          ('world', self.get('world'))):
            path = self.resolve(ref)
            if ref and path and not os.path.exists(path):
                # 允许未安装的机器人先通过校验，只提示
                errors.append(f'{name} 指向的文件不存在：{path}')
        return errors

    def summary(self):
        """给 /api/v1/status、设置页展示的只读快照。"""
        motion = self.motion()
        return {
            'id': self.id,
            'label': self.label,
            'package': self.package,
            'description_package': self.description_package,
            'profile_path': self.path,
            'motion': {
                'command': motion.get('command', ''),
                'reference_frame': motion.get('reference_frame', ''),
                'holonomic': bool(motion.get('holonomic', False)),
                'max_linear': motion.get('max_linear'),
                'max_angular': motion.get('max_angular'),
            },
            'interfaces': dict(self.get('interfaces', {}) or {}),
            'tiers': dict(self.get('tiers', {}) or {}),
        }


def load_profile(robot='', profile_path=''):
    """加载档案；显式指定的路径不存在时抛 ProfileError，否则返回空档案。"""
    path = resolve_profile_path(robot=robot, profile_path=profile_path)
    if not path:
        if profile_path:
            raise ProfileError(f'档案不存在：{profile_path}')
        return RobotProfile({}, '')
    try:
        with open(path, 'r', encoding='utf-8') as fp:
            data = yaml.safe_load(fp) or {}
    except (OSError, yaml.YAMLError) as exc:
        raise ProfileError(f'档案无法解析：{path}（{exc}）') from exc
    if not isinstance(data, dict):
        raise ProfileError(f'档案格式错误（应为 mapping）：{path}')
    return RobotProfile(data, path)
