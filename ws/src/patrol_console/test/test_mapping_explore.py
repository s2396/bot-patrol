"""自动探索建图栅格算法离线回归测试（不依赖 ROS）."""
import math
import threading

import numpy as np

from patrol_console.mapping_explore import (
    CoverageExplorer,
    _bfs_reachable,
    frontier_mask,
    follow_path,
    plan_exploration,
)


def _grid(raw, resolution=0.1, origin=(0.0, 0.0)):
    return {
        'width': raw.shape[1],
        'height': raw.shape[0],
        'resolution': resolution,
        'origin': [origin[0], origin[1], 0.0],
        'data': raw.astype(np.int8).tobytes(),
    }


def test_frontier_mask_only_free_touching_unknown():
    raw = np.full((9, 9), -1, dtype=np.int8)
    raw[2:7, 2:7] = 0
    raw[4, 4] = 100
    mask = frontier_mask(raw)
    assert mask[2, 2] and mask[2, 6]
    assert not mask[4, 4]       # 障碍不是前沿
    assert not mask[0, 0]       # 未知不是前沿
    assert not mask[4, 4 - 1]   # 内部自由格不接触未知


def test_plan_finds_reachable_frontier_and_valid_path():
    raw = np.full((60, 60), -1, dtype=np.int8)
    raw[10:50, 10:50] = 0
    # 中间一道墙只在上面留门洞
    raw[10:45, 28:30] = 100
    grid = _grid(raw, resolution=0.1)
    pose = (1.5, 1.5, 0.0)  # 在 15,15 格附近
    plan = plan_exploration(grid, pose, {'robot_radius': 0.2})
    assert plan['status'] == 'target'
    assert plan['path']
    assert plan['frontier_cells'] > 0
    # 路径终点必须朝着前沿，且整条路径都在已探索自由区域
    tx, ty = plan['path'][-1]
    ix, iy = int(tx / 0.1), int(ty / 0.1)
    assert raw[iy, ix] == 0
    for x, y in plan['path']:
        i, j = int(x / 0.1), int(y / 0.1)
        assert raw[j, i] == 0


def test_plan_does_not_cross_unknown_or_closed_obstacles():
    raw = np.full((40, 40), -1, dtype=np.int8)
    raw[5:35, 5:35] = 0
    # 未知带把自由空间切成两半，只有未知相连，不能穿过去
    raw[5:35, 18:22] = -1
    grid = _grid(raw, resolution=0.1)
    plan = plan_exploration(grid, (1.0, 1.0, 0.0), {'robot_radius': 0.2})
    assert plan['status'] == 'target'
    # 目标必须在本侧（x < 1.8m）可达范围
    assert plan['target'][0] < 1.9
    for x, _y in plan['path']:
        assert x < 1.9


def test_plan_reports_no_frontier_on_fully_known_grid():
    raw = np.zeros((30, 30), dtype=np.int8)
    raw[0, :] = raw[-1, :] = raw[:, 0] = raw[:, -1] = 100
    grid = _grid(raw, resolution=0.1)
    plan = plan_exploration(grid, (1.5, 1.5, 0.0), {'robot_radius': 0.15})
    assert plan['frontier_cells'] == 0
    assert plan['status'] == 'no_frontier'


def test_plan_respects_blacklist():
    raw = np.full((40, 40), -1, dtype=np.int8)
    raw[10:30, 10:30] = 0
    grid = _grid(raw, resolution=0.1)
    first = plan_exploration(grid, (2.0, 2.0, 0.0), {'robot_radius': 0.2})
    assert first['status'] == 'target'
    block = [(*first['target'], 9e18)]
    second = plan_exploration(
        grid, (2.0, 2.0, 0.0), {'robot_radius': 0.2}, blacklist=block)
    if second['status'] == 'target':
        d = math.hypot(second['target'][0] - first['target'][0],
                       second['target'][1] - first['target'][1])
        assert d > 0.35


def test_follow_path_rotates_then_drives_and_slows_at_goal():
    path = [(i * 0.05, 0.0) for i in range(21)]  # 0 -> 1m
    v, w, end, _ = follow_path(path, (0.0, 0.0, math.pi / 2), max_speed=0.3)
    assert v == 0.0 and w < 0.0   # 朝相反方向：先原地转
    v, w, end, _ = follow_path(path, (0.0, 0.0, 0.0), max_speed=0.3)
    assert v > 0.0 and abs(w) < 0.05
    assert end > 0.5
    v_close, _, end_close, _ = follow_path(path, (0.95, 0.0, 0.0),
                                           max_speed=0.3)
    assert end_close < 0.1 and v_close < 0.3


def test_preferred_target_is_kept_while_still_frontier():
    raw = np.full((50, 50), -1, dtype=np.int8)
    raw[10:40, 10:40] = 0
    grid = _grid(raw, resolution=0.1)
    first = plan_exploration(grid, (2.5, 2.5, 0.0), {'robot_radius': 0.2})
    assert first['status'] == 'target'
    # 即使机器人离别的边界更近，也保持之前选中的前沿目标
    preferred = (1.05, 2.5)
    second = plan_exploration(grid, (3.5, 2.5, 0.0),
                              {'robot_radius': 0.2}, preferred=preferred)
    assert second['status'] == 'target'
    assert abs(second['target'][0] - preferred[0]) < 0.06
    assert abs(second['target'][1] - preferred[1]) < 0.06


def test_plan_rejects_degenerate_grid():
    for bad in (
        {'width': 0, 'height': 0, 'resolution': 0.1,
         'origin': [0, 0, 0], 'data': b''},
        {'width': 10, 'height': 10, 'resolution': 0.0,
         'origin': [0, 0, 0], 'data': b'\x00' * 100},
        {'width': 10, 'height': 10, 'resolution': 0.1,
         'origin': [0, 0, 0], 'data': b'\x00' * 50},
    ):
        assert plan_exploration(bad, (0.5, 0.5, 0.0))['status'] == 'invalid'


def test_bfs_reachable_keeps_parent_and_distance():
    allowed = np.ones((12, 12), dtype=bool)
    allowed[5, 5] = False
    allowed[:, 0] = False
    allowed[0, :] = False
    parent, dist = _bfs_reachable(allowed, 1 * 12 + 1, 12, 12)
    assert parent[1 * 12 + 1] == -1
    assert dist[1 * 12 + 1] == 0.0
    assert parent[5 * 12 + 5] == -2
    assert dist[0] == np.inf
    assert abs(dist[2 * 12 + 2] - math.sqrt(2.0)) < 1e-3
    assert np.isfinite(dist[11 * 12 + 11])


class _StubGateway:
    class _Proc:
        mode = 'mapping'

    def __init__(self):
        self.proc = self._Proc()
        self.max_linear = 0.3
        self.max_angular = 0.8

    def teleop(self, linear, angular):
        pass

    def map_grid(self, max_age=None):
        return None

    def pose_snapshot(self):
        return None, False


def test_start_concurrently_spawns_single_thread():
    explorer = CoverageExplorer(_StubGateway(), startup_timeout=100.0)
    barrier = threading.Barrier(4)
    results = []

    def worker():
        barrier.wait()
        results.append(explorer.start()[0])

    threads = [threading.Thread(target=worker) for _ in range(4)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert sum(results) == 1
    assert explorer.status()['running'] is True
    explorer.stop()
    assert explorer.status()['running'] is False
