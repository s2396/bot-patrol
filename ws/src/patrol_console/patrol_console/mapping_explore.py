"""自动探索建图：基于实时 /map 前沿（frontier）的覆盖式建图。

现有建图流程必须人工遥控走遍所有房间，漏走一个房间地图就会缺一块，
而且操作者很难判断「还有哪些地方没看到」。本模块在后台线程里读取
slam_toolbox 发布的 /map 与机器人位姿：

1. 找「已知自由格紧邻未知格」的前沿，按连通域聚成候选区域；
2. 在膨胀后的已知自由空间里做 BFS，只保留从当前位置可达的前沿；
3. 用 A* 同族的 BFS 路径 + 视线拉直生成路径，按纯追踪发布 /cmd_vel；
4. 地图更新后自动重新规划；目标长时间无进展会拉黑并换下一个前沿；
5. 连续一段时间没有任何可达前沿即判定探索完成。

纯栅格算法不依赖 ROS，可离线测试；ROS 接入只通过 Gateway 的
map_grid / pose_snapshot / teleop 三个线程安全接口。
"""
import math
import threading
import time
from collections import deque

import numpy as np

DEFAULTS = {
    'robot_radius': 0.26,       # 膨胀半径（米）：Go2 躯干宽约 0.3m，留安全余量
    'min_cluster': 5,           # 前沿连通域至少这么多格才值得去
    'lookahead': 0.28,          # 纯追踪前视距离（米）
    'max_speed': 0.30,          # 建图速度（米/秒），比遥控限速低以保证扫描重叠
    'max_angular': 0.85,        # 最大角速度（弧度/秒）
    'replan_interval': 1.0,     # 重新规划间隔（秒）
    'settle_seconds': 6.0,      # 无前沿持续多久判定完成（秒）
    'stall_seconds': 18.0,      # 目标无进展多久拉黑（秒）
    'startup_timeout': 25.0,    # 启动后多久拿不到 /map 判失败（秒）
    'max_duration': 900.0,      # 安全上限（秒）
    'blacklist_seconds': 60.0,  # 拉黑目标有效期（秒）
    'max_rounds': 500,          # 防死循环的目标轮数上限
}


# ==================== 纯栅格算法 ====================
def grid_array(grid):
    """OccupancyGrid dict（media.map_grid）→ int8 二维数组，行 0 = 地图南侧。"""
    width = int(grid['width'])
    height = int(grid['height'])
    raw = np.frombuffer(grid['data'], dtype=np.int8)
    if raw.size != width * height:
        raw = np.frombuffer(grid['data'], dtype=np.uint8).astype(np.int8)
    return raw.astype(np.int8, copy=False).reshape(height, width)


def _dilate(mask, radius):
    """方形膨胀（可分离实现）：radius 为格数，0 返回原掩码。"""
    out = mask.copy()
    radius = int(radius)
    if radius <= 0:
        return out
    # 先沿 y 后沿 x 做滑动窗口 OR，复杂度 O(radius * H * W)
    tmp = mask.copy()
    for step in range(1, radius + 1):
        tmp[step:, :] |= mask[:-step, :]
        tmp[:-step, :] |= mask[step:, :]
    out = tmp.copy()
    for step in range(1, radius + 1):
        out[:, step:] |= tmp[:, :-step]
        out[:, :-step] |= tmp[:, step:]
    return out


def frontier_mask(raw):
    """已知自由且 8 邻域内有未知格的栅格。"""
    free = raw == 0
    unknown = raw < 0
    if not free.any() or not unknown.any():
        return np.zeros_like(free, dtype=bool)
    near_unknown = _dilate(unknown, 1)
    return free & near_unknown


def _cell_to_world(ix, iy, origin_x, origin_y, resolution):
    return (origin_x + (float(ix) + 0.5) * resolution,
            origin_y + (float(iy) + 0.5) * resolution)


def _world_to_cell(x, y, origin_x, origin_y, resolution, width, height):
    ix = int(math.floor((float(x) - origin_x) / resolution))
    iy = int(math.floor((float(y) - origin_y) / resolution))
    if 0 <= ix < width and 0 <= iy < height:
        return ix, iy
    return None


def _bfs_reachable(allowed, start_idx, width, height):
    """从起点在 allowed 栅格上做 8 邻域 BFS。

    返回 (parent, distance) 两个扁平 int32/float32 数组；parent=-2 未访问，
    起点 parent=-1。distance 单位为米（对角 √2 格）。
    """
    n = width * height
    parent = np.full(n, -2, dtype=np.int32)
    dist = np.full(n, np.inf, dtype=np.float32)
    if not allowed.ravel()[start_idx]:
        return parent, dist
    # 加一圈 False 边框后展开成一维：邻域只需固定偏移，省掉每格 divmod
    # 和 8 次边界判断。331×265 栅格单次 BFS 从 ~0.55s 降到 ~0.015s。
    stride = width + 2
    padded = np.zeros((height + 2, stride), dtype=bool)
    padded[1:-1, 1:-1] = allowed
    flat = padded.ravel().tolist()
    par = [-2] * len(flat)
    d = [math.inf] * len(flat)
    sy, sx = divmod(start_idx, width)
    src = (sy + 1) * stride + (sx + 1)
    par[src] = -1
    d[src] = 0.0
    diag = math.sqrt(2.0)
    # 邻域顺序与原实现一致，保证 parent 树相同、路径可复现
    neighbors = tuple(zip(
        (-stride, stride, -1, 1,
         -stride - 1, -stride + 1, stride - 1, stride + 1),
        (1.0, 1.0, 1.0, 1.0, diag, diag, diag, diag)))
    queue = deque([src])
    while queue:
        idx = queue.popleft()
        base = d[idx]
        for off, cost in neighbors:
            nidx = idx + off
            if flat[nidx] and par[nidx] == -2:
                par[nidx] = idx
                d[nidx] = base + cost
                queue.append(nidx)
    par_arr = np.asarray(par, dtype=np.int32).reshape(height + 2, stride)
    parent[:] = par_arr[1:-1, 1:-1].ravel()
    valid = parent >= -1
    p = parent[valid]
    parent[valid] = np.where(
        p == -1, -1, (p // stride) * width + (p % stride) - width - 1)
    dist[:] = np.asarray(
        d, dtype=np.float32).reshape(height + 2, stride)[1:-1, 1:-1].ravel()
    return parent, dist


def _clusters(mask, width, height):
    """8 邻域连通域列表，每个元素是 [(y, x), ...]。"""
    seen = np.zeros_like(mask, dtype=bool)
    result = []
    ys, xs = np.nonzero(mask)
    for y0, x0 in zip(ys.tolist(), xs.tolist()):
        if seen[y0, x0]:
            continue
        stack = [(y0, x0)]
        seen[y0, x0] = True
        comp = []
        while stack:
            y, x = stack.pop()
            comp.append((y, x))
            for dy in (-1, 0, 1):
                ny = y + dy
                if ny < 0 or ny >= height:
                    continue
                for dx in (-1, 0, 1):
                    if dy == 0 and dx == 0:
                        continue
                    nx = x + dx
                    if nx < 0 or nx >= width:
                        continue
                    if mask[ny, nx] and not seen[ny, nx]:
                        seen[ny, nx] = True
                        stack.append((ny, nx))
        result.append(comp)
    return result


def _cell_path(parent, start_idx, target_idx, width):
    path = []
    idx = int(target_idx)
    guard = 0
    while idx != -1 and guard < parent.size + 2:
        path.append((idx % width, idx // width))
        if idx == start_idx:
            break
        idx = int(parent[idx])
        guard += 1
    path.reverse()
    return path


def _segment_clear(a, b, allowed, resolution):
    """两格中心连线上所有采样点都落在 allowed 内（用于路径拉直）。"""
    ax, ay = a
    bx, by = b
    dist = math.hypot(bx - ax, by - ay)
    steps = max(1, int(math.ceil(dist / max(resolution * 0.5, 1e-6))))
    if steps <= 1:
        return bool(allowed[ay, ax] and allowed[by, bx])
    xs = np.rint(np.linspace(ax, bx, steps + 1)).astype(np.int32)
    ys = np.rint(np.linspace(ay, by, steps + 1)).astype(np.int32)
    return bool(allowed[ys, xs].all())


def _smooth_path(path_cells, allowed, resolution):
    """视线拉直：在保证不穿过非 allowed 格的前提下尽量跳点。"""
    if len(path_cells) <= 2:
        return list(path_cells)
    # 先按 0.12m 抽稀，降低拉直计算量
    stride = max(1, int(round(0.12 / max(resolution, 1e-6))))
    coarse = path_cells[::stride]
    if coarse[-1] != path_cells[-1]:
        coarse.append(path_cells[-1])

    result = [coarse[0]]
    i = 0
    max_jump = max(8, int(round(3.0 / max(resolution, 1e-6))))
    while i < len(coarse) - 1:
        j = min(len(coarse) - 1, i + max_jump)
        while j > i + 1 and not _segment_clear(
                coarse[i], coarse[j], allowed, resolution):
            j -= 1
        result.append(coarse[j])
        i = j
    return result


def _densify(vertices, resolution):
    """把拉直后的折线按 0.05m 加密，供纯追踪按前视距离取点。"""
    if not vertices:
        return []
    step = 0.05
    dense = [vertices[0]]
    for ax, ay in zip(vertices, vertices[1:]):
        bx, by = ay
        ax, ay = ax
        dist = math.hypot(bx - ax, by - ay)
        count = max(1, int(math.ceil(dist / step)))
        for k in range(1, count + 1):
            t = k / count
            dense.append((ax + (bx - ax) * t, ay + (by - ay) * t))
    return dense


def _nearest_allowed(allowed, cx, cy, width, height, max_ring=8):
    """位姿所在格可能被自身/膨胀占用，向外找最近的可通行格。"""
    if 0 <= cx < width and 0 <= cy < height and allowed[cy, cx]:
        return cx, cy
    best = None
    best_d = None
    for r in range(1, max_ring + 1):
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if max(abs(dx), abs(dy)) != r:
                    continue
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < width and 0 <= ny < height and allowed[ny, nx]:
                    d = dx * dx + dy * dy
                    if best_d is None or d < best_d:
                        best_d = d
                        best = (nx, ny)
        if best is not None:
            return best
    return None


def plan_exploration(grid, pose, options=None, preferred=None, blacklist=()):
    """根据当前栅格、位姿与偏好目标计算下一段探索路径。

    返回 dict：status ∈ target / no_frontier / no_path / invalid；
    target 为 (x, y)，path 为 [[x, y], ...]（含起点，0.05m 密点）。
    """
    opts = dict(DEFAULTS)
    if options:
        opts.update(options)
    width = int(grid['width'])
    height = int(grid['height'])
    resolution = float(grid['resolution'])
    origin_x = float(grid['origin'][0])
    origin_y = float(grid['origin'][1])
    info = {
        'status': 'invalid',
        'target': None,
        'path': [],
        'frontier_cells': 0,
        'clusters': 0,
        'reachable_clusters': 0,
        'target_distance': None,
        'free_cells': 0,
        'occupied_cells': 0,
        'unknown_cells': 0,
        'total_cells': max(0, width) * max(0, height),
        'resolution': resolution,
        'width': width,
        'height': height,
    }
    # 非法分辨率/尺寸/数据长度直接返回 invalid，避免除零或 reshape 崩溃
    if width <= 0 or height <= 0 or resolution <= 0 \
            or len(grid['data']) != width * height:
        return info
    raw = grid_array(grid)
    free = raw == 0
    occupied = raw >= 50
    unknown = raw < 0
    radius_cells = max(1, int(math.ceil(float(opts['robot_radius']) / resolution)))
    # 只走已看见的自由空间；障碍按机器人半径膨胀。
    # 未知区域天然不在 free 里，不需要再膨胀（否则前沿格本身会被全部挡掉）。
    blocked = _dilate(occupied, radius_cells)
    allowed = free & ~blocked
    frontier = frontier_mask(raw)

    info.update({
        'frontier_cells': int(frontier.sum()),
        'clusters': 0,
        'reachable_clusters': 0,
        'target_distance': None,
        'free_cells': int(free.sum()),
        'occupied_cells': int(occupied.sum()),
        'unknown_cells': int(unknown.sum()),
        'total_cells': int(raw.size),
        'resolution': resolution,
        'width': width,
        'height': height,
    })
    if pose is None:
        return info
    x, y = float(pose[0]), float(pose[1])
    cell = _world_to_cell(x, y, origin_x, origin_y, resolution, width, height)
    if cell is None:
        return info
    start = _nearest_allowed(allowed, cell[0], cell[1], width, height)
    if start is None:
        info['status'] = 'no_path'
        return info
    start_idx = start[1] * width + start[0]
    parent, dist = _bfs_reachable(allowed, start_idx, width, height)

    now = time.monotonic()
    blocked_targets = []
    for item in blacklist or ():
        try:
            bx, by = float(item[0]), float(item[1])
            until = float(item[2]) if len(item) > 2 else now + 60.0
        except (TypeError, ValueError, IndexError):
            continue
        if until > now:
            blocked_targets.append((bx, by))

    def is_blacklisted(ix, iy):
        if not blocked_targets:
            return False
        wx, wy = _cell_to_world(ix, iy, origin_x, origin_y, resolution)
        for bx, by in blocked_targets:
            if (wx - bx) ** 2 + (wy - by) ** 2 < 0.35 ** 2:
                return True
        return False

    clusters = _clusters(frontier, width, height)
    info['clusters'] = len(clusters)
    min_cluster = int(opts['min_cluster'])

    preferred_cell = None
    if preferred is not None:
        pc = _world_to_cell(float(preferred[0]), float(preferred[1]),
                            origin_x, origin_y, resolution, width, height)
        if pc is not None:
            preferred_cell = pc

    candidates = []
    preferred_candidate = None
    for comp in clusters:
        if len(comp) < min_cluster:
            continue
        reachable_any = False
        best = None
        for cy, cx in comp:
            idx = cy * width + cx
            if not allowed[cy, cx] or dist[idx] == np.inf:
                continue
            reachable_any = True
            if is_blacklisted(cx, cy):
                continue
            item = (float(dist[idx]), cx, cy, len(comp))
            if preferred_cell is not None and (cx, cy) == preferred_cell:
                preferred_candidate = item
            if best is None or dist[idx] < best[0]:
                best = item
        if reachable_any:
            info['reachable_clusters'] += 1
        if best is not None:
            candidates.append(best)

    if not candidates:
        # 有前沿但全不可达/被拉黑，和真正没有前沿区分开
        info['status'] = 'no_frontier' if frontier.sum() == 0 or info['reachable_clusters'] == 0 else 'no_path'
        return info

    chosen = preferred_candidate
    if chosen is None:
        # 最近的可达前沿；连通域越大略微加权，优先探索大区域
        def score(item):
            d, cx, cy, size = item
            return d - min(size, 60) * 0.01
        chosen = min(candidates, key=score)

    _, tx, ty, _size = chosen
    target_idx = ty * width + tx
    raw_path = _cell_path(parent, start_idx, target_idx, width)
    if not raw_path:
        info['status'] = 'no_path'
        return info
    smooth = _smooth_path(raw_path, allowed, resolution)
    vertices = [_cell_to_world(ix, iy, origin_x, origin_y, resolution)
                for ix, iy in smooth]
    # 路径起点直接使用机器人当前精确位姿，避免第一段朝网格中心偏
    vertices[0] = (x, y)
    dense = _densify(vertices, resolution)
    target_xy = _cell_to_world(tx, ty, origin_x, origin_y, resolution)
    info.update({
        'status': 'target',
        'target': (round(target_xy[0], 3), round(target_xy[1], 3)),
        'path': dense,
        'target_distance': round(math.hypot(target_xy[0] - x,
                                            target_xy[1] - y), 3),
    })
    return info


def follow_path(path, pose, lookahead=0.28, max_speed=0.30, max_angular=0.85):
    """纯追踪：返回 (linear, angular, 距终点距离, 距当前目标点距离)。"""
    if not path or pose is None:
        return 0.0, 0.0, 0.0, 0.0
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    pts = np.asarray(path, dtype=np.float64).reshape(-1, 2)
    if pts.shape[0] == 1:
        return 0.0, 0.0, float(np.hypot(pts[0, 0] - x, pts[0, 1] - y)), 0.0
    d2 = (pts[:, 0] - x) ** 2 + (pts[:, 1] - y) ** 2
    idx = int(np.argmin(d2))
    # 沿路径向前找到前视距离处的点（不超过终点）
    target_idx = idx
    travelled = 0.0
    while target_idx < pts.shape[0] - 1 and travelled < lookahead:
        travelled += float(np.hypot(pts[target_idx + 1, 0] - pts[target_idx, 0],
                                    pts[target_idx + 1, 1] - pts[target_idx, 1]))
        target_idx += 1
    tx, ty = float(pts[target_idx, 0]), float(pts[target_idx, 1])
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    end_dist = float(np.hypot(pts[-1, 0] - x, pts[-1, 1] - y))
    if dist < 1e-4:
        return 0.0, 0.0, end_dist, dist
    err = math.atan2(dy, dx) - yaw
    err = (err + math.pi) % (2.0 * math.pi) - math.pi
    angular = max(-max_angular, min(max_angular, 1.6 * err))
    if abs(err) > 0.75:
        return 0.0, angular, end_dist, dist
    speed = max_speed * (0.35 + 0.65 * max(0.0, math.cos(err)))
    if end_dist < 0.35:
        speed = min(speed, max(0.04, 0.55 * end_dist))
    return float(speed), float(angular), end_dist, dist


# ==================== ROS 后台执行器 ====================
class CoverageExplorer:
    """在建图模式下自动走遍可达空间的探索线程。"""

    def __init__(self, gateway, **options):
        self.gateway = gateway
        self.options = dict(DEFAULTS)
        self.options.update({k: v for k, v in options.items() if v is not None})
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._generation = 0
        self._blacklist = []
        self._state = self._idle_state()

    @staticmethod
    def _idle_state():
        return {
            'running': False,
            'phase': 'idle',
            'message': '自动探索未启动',
            'target': None,
            'target_distance': None,
            'frontier_cells': 0,
            'clusters': 0,
            'reachable_clusters': 0,
            'known_ratio': None,
            'free_cells': 0,
            'occupied_cells': 0,
            'unknown_cells': 0,
            'targets_reached': 0,
            'replans': 0,
            'elapsed': 0.0,
            'started_at': None,
            'finished_at': None,
            'error': '',
        }

    def status(self):
        with self._lock:
            data = dict(self._state)
        if data.get('running') and data.get('started_at'):
            data['elapsed'] = round(time.time() - data['started_at'], 1)
        return data

    def _set(self, **fields):
        with self._lock:
            for key, value in fields.items():
                self._state[key] = value
            if self._state.get('running') and self._state.get('started_at'):
                self._state['elapsed'] = round(
                    time.time() - self._state['started_at'], 1)

    def start(self):
        # 状态检查、模式检查与线程创建必须在同一临界区，否则并发 POST
        # 会启动多个 _run 线程，同时向 /cmd_vel 发指令且旧线程无法停止。
        with self._lock:
            if self._state.get('running'):
                return False, '自动探索已在运行'
            mode = getattr(getattr(self.gateway, 'proc', None), 'mode', '')
            if mode != 'mapping':
                return False, '请先开始建图（slam_toolbox 运行后）再启动自动探索'
            prev_stop, prev_thread = self._stop, self._thread
            self._generation += 1
            generation = self._generation
            self._state = self._idle_state()
            self._state.update({
                'running': True,
                'phase': 'starting',
                'message': '自动探索启动中，等待 /map 与位姿…',
                'started_at': time.time(),
            })
            self._blacklist = []
            self._stop = threading.Event()
            stop = self._stop
            thread = threading.Thread(
                target=self._run, args=(stop, generation),
                name='coverage-explorer', daemon=True)
            self._thread = thread
        prev_stop.set()
        if prev_thread is not None and prev_thread is not threading.current_thread():
            prev_thread.join(timeout=3.0)
        thread.start()
        return True, '自动探索建图已启动'

    def stop(self, message='已停止自动探索', phase='stopped'):
        with self._lock:
            stop = self._stop
            thread = self._thread
            generation = self._generation
        stop.set()
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=3.0)
        self._zero()
        # 若 stop 期间已有新的 start，不能把新会话的状态改写为已停止
        with self._lock:
            stale = self._generation != generation
        if not stale:
            self._set(running=False, phase=phase, message=message,
                      finished_at=time.time())
        return True, message

    def _zero(self):
        try:
            self.gateway.teleop(0.0, 0.0)
        except Exception:  # noqa: BLE001
            pass

    # ---------- 主循环 ----------
    def _run(self, stop, generation):
        started = time.monotonic()
        options = self.options
        preferred = None
        next_plan = 0.0
        reached_at = None
        last_plan = None
        best_dist = None
        best_time = started
        no_frontier_since = None
        targets_reached = 0
        replans = 0
        message_override = ''

        try:
            while not stop.is_set():
                now = time.monotonic()
                if now - started > float(options['max_duration']):
                    message_override = '达到探索时长上限，自动停止（可检查地图后继续）'
                    break
                mode = getattr(getattr(self.gateway, 'proc', None), 'mode', '')
                if mode != 'mapping':
                    message_override = '建图模式已停止，自动探索随之结束'
                    break

                if now >= next_plan or last_plan is None:
                    grid = self.gateway.map_grid(max_age=1.5)
                    pose, _localized = self.gateway.pose_snapshot()
                    if grid is None or pose is None:
                        if now - started > float(options['startup_timeout']):
                            self._set(error='等待 /map 或位姿超时',
                                      phase='error',
                                      message='等待 /map 或位姿超时：请确认 slam_toolbox 与激光雷达正常')
                            stop.wait(0.5)
                            break
                        stop.wait(0.2)
                        continue

                    # 清理过期拉黑目标
                    self._blacklist = [
                        item for item in self._blacklist if item[2] > now]
                    plan = plan_exploration(
                        grid, pose, options, preferred=preferred,
                        blacklist=self._blacklist)
                    last_plan = plan
                    replans += 1
                    next_plan = now + float(options['replan_interval'])
                    known = plan['free_cells'] + plan['occupied_cells']
                    total = max(1, plan['total_cells'])
                    self._set(
                        phase='exploring', error='',
                        frontier_cells=plan['frontier_cells'],
                        clusters=plan['clusters'],
                        reachable_clusters=plan['reachable_clusters'],
                        known_ratio=round(known / total, 3),
                        free_cells=plan['free_cells'],
                        occupied_cells=plan['occupied_cells'],
                        unknown_cells=plan['unknown_cells'],
                        replans=replans,
                        targets_reached=targets_reached,
                        target=plan.get('target'),
                        target_distance=plan.get('target_distance'),
                    )
                    if plan['status'] == 'target':
                        no_frontier_since = None
                        target = plan['target']
                        if preferred is None or (
                                abs(target[0] - preferred[0]) > 0.25
                                or abs(target[1] - preferred[1]) > 0.25):
                            preferred = target
                            reached_at = None
                            best_dist = plan['target_distance']
                            best_time = now
                        self._set(message=(
                            f'前往前沿 ({target[0]:.2f}, {target[1]:.2f})，'
                            f'剩余 {plan["target_distance"]:.2f} m'))
                    else:
                        preferred = None
                        reached_at = None
                        self._zero()
                        if plan['status'] in ('no_frontier', 'no_path'):
                            if no_frontier_since is None:
                                no_frontier_since = now
                            remain = float(options['settle_seconds']) - (
                                now - no_frontier_since)
                            self._set(phase='settling',
                                      message=(
                                          '没有可达前沿，等待地图稳定后结束'
                                          f'（{max(0.0, remain):.1f} s）'))
                            if now - no_frontier_since >= float(
                                    options['settle_seconds']):
                                message_override = '探索完成：已覆盖所有可达区域'
                                break
                        else:
                            # invalid 状态不能沿用上一次的收敛计时，
                            # 否则位姿短暂丢失也会误报“探索完成”
                            no_frontier_since = None
                        stop.wait(0.25)
                        continue

                # 规划之间：按当前路径持续控制
                pose, _ = self.gateway.pose_snapshot()
                plan = last_plan
                if pose is None or plan is None or plan['status'] != 'target':
                    self._zero()
                    stop.wait(0.1)
                    continue
                target = plan['target']
                v, w, end_dist, _aim_dist = follow_path(
                    plan['path'], pose,
                    lookahead=float(options['lookahead']),
                    max_speed=min(float(options['max_speed']),
                                  float(getattr(self.gateway, 'max_linear', 0.3))),
                    max_angular=min(float(options['max_angular']),
                                    float(getattr(self.gateway, 'max_angular', 0.8))))
                try:
                    self.gateway.teleop(v, w)
                except Exception as exc:  # noqa: BLE001
                    self._set(error=str(exc), phase='error',
                              message=f'发布速度失败：{exc}')
                    break

                # 到点：原地等待地图刷新；若同一前沿仍在，稍后拉黑
                if end_dist <= 0.16:
                    self._zero()
                    if reached_at is None:
                        reached_at = now
                        targets_reached += 1
                        self._set(targets_reached=targets_reached)
                    if now - reached_at >= 1.5:
                        self._blacklist.append((
                            target[0], target[1],
                            now + float(options['blacklist_seconds'])))
                        preferred = None
                        last_plan = None
                        next_plan = 0.0
                        reached_at = None
                        stop.wait(0.15)
                        continue
                else:
                    # 进展监测：欧氏距离长时间不下降就换目标
                    cur_dist = float(math.hypot(target[0] - pose[0],
                                                target[1] - pose[1]))
                    if best_dist is None or cur_dist < float(best_dist) - 0.08:
                        best_dist = cur_dist
                        best_time = now
                    if now - best_time > float(options['stall_seconds']):
                        self._blacklist.append((
                            target[0], target[1],
                            now + float(options['blacklist_seconds'])))
                        preferred = None
                        last_plan = None
                        next_plan = 0.0
                        best_dist = None
                        best_time = now
                        self._set(message='目标长时间无进展，已标记并重新规划')
                        self._zero()
                        stop.wait(0.2)
                        continue
                stop.wait(0.1)
        except Exception as exc:  # noqa: BLE001
            self._set(error=str(exc), phase='error',
                      message=f'自动探索异常：{exc}')
            message_override = ''
        finally:
            self._zero()
            with self._lock:
                if self._generation != generation:
                    return
                phase = self._state.get('phase', '')
            if not message_override and self._state.get('error'):
                phase = 'error'
            elif not message_override and phase != 'error':
                message_override = '自动探索已结束'
            if message_override:
                self._set(running=False, phase=(
                    'error' if self._state.get('error') else 'done'),
                    message=message_override, finished_at=time.time())
            else:
                self._set(running=False, phase=phase, finished_at=time.time())
