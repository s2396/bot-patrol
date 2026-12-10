"""Robot Profile 加载/校验的最小回归测试."""
import os

import pytest

from patrol_console.profile import (
    ProfileError,
    RobotProfile,
    load_profile,
    resolve_profile_path,
)


def test_discover_fishbot_profile():
    path = resolve_profile_path(robot='fishbot')
    assert path, '未能通过 ament 索引发现 fishbot 档案'
    assert os.path.isfile(path)

    profile = load_profile('fishbot')
    assert profile.id == 'fishbot'
    assert profile.motion_command() == '/cmd_vel'
    assert profile.topic('camera')
    assert profile.frame('map_frame') == 'map'

    # 档案引用的文件都必须能在 share 下解析到
    assert profile.world() and os.path.isfile(profile.world())
    assert profile.nav2_params() and os.path.isfile(profile.nav2_params())
    assert profile.slam_params() and os.path.isfile(profile.slam_params())
    assert profile.factory_map() and os.path.isfile(profile.factory_map())
    assert profile.validate() == []


def test_explicit_missing_path():
    assert resolve_profile_path(profile_path='/no/such/profile.yaml') == ''
    with pytest.raises(ProfileError):
        load_profile(profile_path='/no/such/profile.yaml')


def test_empty_profile_is_invalid():
    profile = RobotProfile({})
    assert profile.validate() == ['档案为空']
    assert profile.motion_command() == '/cmd_vel'
