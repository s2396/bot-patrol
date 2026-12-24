"""launch 子进程编排：仿真/建图/导航的启停与残留清理。

平台唯一持有一个 ProcessManager；HTTP 是多线程的，所有启停都串行化。
进程按 `robot:=<id>` 参数归属，清理时不依赖 launch 文件名。
"""
import os
import signal
import subprocess
import threading
import time
from datetime import datetime


class ProcessManager:
    def __init__(self, node, robot_id, launch_log_dir, specs,
                 stop_motion=None):
        self._node = node
        self.robot_id = str(robot_id or '')
        self.log_dir = os.path.abspath(os.path.expanduser(launch_log_dir))
        self.specs = dict(specs or {})
        self._stop_motion = stop_motion

        # 拉起/停止子进程必须串行，否则两个并发请求会各拉一套 Nav2
        self._lock = threading.RLock()
        self._mode = 'idle'
        self._mode_proc = None
        self._sim_proc = None
        self._mode_started = None
        self._sim_started = None
        self._aux = {}

    # ==================== 状态 ====================
    @property
    def mode(self):
        return self._mode

    def mode_running(self):
        proc = self._mode_proc
        return proc is not None and proc.poll() is None

    def sim_running(self):
        proc = self._sim_proc
        return proc is not None and proc.poll() is None

    def process_snapshot(self):
        now = time.time()

        def _describe(proc, started, kind):
            if proc is None:
                return {'name': kind, 'running': False, 'pid': None,
                        'uptime': 0.0, 'returncode': None}
            return {
                'name': kind,
                'running': proc.poll() is None,
                'pid': proc.pid,
                'uptime': round(now - started, 1) if started else 0.0,
                'returncode': proc.poll(),
            }

        mode = self._mode
        payload = {
            'simulation': _describe(self._sim_proc, self._sim_started,
                                    'simulation'),
            'mode': _describe(self._mode_proc, self._mode_started,
                              mode or 'mode'),
            'mode_name': mode,
        }
        for name, item in self._aux.items():
            payload[name] = _describe(item['proc'], item['started'], name)
        return payload

    # ==================== 启动 / 停止 ====================
    def start_mode(self, mode, extra_args=()):
        if mode not in ('mapping', 'navigation'):
            raise ValueError(f'未知模式：{mode}')
        with self._lock:
            proc = self._mode_proc
            if mode == self._mode and proc is not None and proc.poll() is None:
                self._node.get_logger().info(
                    f'{mode} 模式已在运行，忽略重复启动请求')
                return True, f'{mode} 模式已在运行'
            self.stop_mode()
            if mode == 'mapping':
                self.kill_leftover_slam()
                self.kill_stale_launches('slam.launch.py', '建图')
                self.kill_stale_launches('lidar3d_lio.launch.py', '3D LIO')
            else:
                self.kill_stale_launches('nav2.launch.py', '导航')

            spec = self.specs.get(mode, '')
            if not spec:
                return False, f'未配置 {mode} 的 launch 文件'
            proc, log_path = self._spawn(spec, list(extra_args), mode)
            with self._lock:
                self._mode = mode
                self._mode_proc = proc
                self._mode_started = time.time()
            self._node.get_logger().info(f'已启动 {mode} 模式，日志：{log_path}')
            return True, f'{mode} 模式启动中'

    def stop_mode(self):
        # 3D LIO 是建图模式的伴随进程，无论模式进程是否还在都先回收
        self.stop_aux('lidar3d_lio')
        with self._lock:
            proc = self._mode_proc
            mode = self._mode
            if proc is None:
                return True, '当前没有由控制台启动的导航/建图进程'
            # 先刹一脚：nav2 被杀时底盘会保持最后一条速度指令
            if self._stop_motion is not None:
                try:
                    self._stop_motion(0.2)
                except Exception:  # noqa: BLE001
                    pass
            self._terminate(proc)
            with self._lock:
                self._mode = 'idle'
                self._mode_proc = None
                self._mode_started = None
            if mode == 'navigation':
                self.kill_stale_launches('nav2.launch.py', '导航')
            elif mode == 'mapping':
                self.kill_stale_launches('slam.launch.py', '建图')
            self._node.get_logger().info('已停止模式进程')
            return True, '已停止'

    # ==================== 伴随进程（3D LIO 等） ====================
    def start_aux(self, name, spec='', extra_args=(), log_name=None):
        with self._lock:
            existing = self._aux.get(name)
            if existing is not None and existing['proc'].poll() is None:
                return True, f'{name} 已在运行'
            spec = spec or self.specs.get(name, '')
            if not spec:
                return False, f'未配置 {name} 的 launch 文件'
            proc, log_path = self._spawn(
                spec, list(extra_args), log_name or name)
            self._aux[name] = {
                'proc': proc, 'started': time.time(), 'log': log_path}
            self._node.get_logger().info(f'{name} 启动中，日志：{log_path}')
            return True, f'{name} 启动中'

    def aux_running(self, name):
        item = self._aux.get(name)
        return item is not None and item['proc'].poll() is None

    def stop_aux(self, name, timeout=8.0):
        with self._lock:
            item = self._aux.pop(name, None)
        if item is None:
            return True, f'{name} 未运行'
        self._terminate(item['proc'], timeout=timeout)
        self._node.get_logger().info(f'已停止伴随进程 {name}')
        return True, f'{name} 已停止'

    def stop_all_aux(self):
        for name in list(self._aux.keys()):
            self.stop_aux(name)

    def start_simulation(self, extra_args=()):
        with self._lock:
            if self.sim_running():
                return False, '仿真已在运行'
            self.kill_stale_launches('gazebo.launch.py', '仿真')
            spec = self.specs.get('gazebo', '')
            if not spec:
                return False, '未配置仿真的 launch 文件'
            proc, log_path = self._spawn(spec, list(extra_args), 'simulation')
            with self._lock:
                self._sim_proc = proc
                self._sim_started = time.time()
            self._node.get_logger().info(f'仿真启动中，日志：{log_path}')
            return True, '仿真启动中（Gazebo 加载约需 10~20 秒）'

    def stop_simulation(self):
        with self._lock:
            proc = self._sim_proc
            if proc is None:
                return True, '当前没有由控制台启动的仿真进程'
            self._terminate(proc)
            with self._lock:
                self._sim_proc = None
                self._sim_started = None
            self._node.get_logger().info('已停止仿真')
            return True, '仿真已停止'

    # ==================== 子进程 ====================
    def _launch_command(self, spec, extra_args=()):
        package, _, launch_file = str(spec).rpartition('/')
        if not launch_file:
            raise ValueError(f'launch 规格应为 "包名/launch文件"：{spec!r}')
        args = [f'robot:={self.robot_id}'] if self.robot_id else []
        for item in extra_args:
            if str(item).startswith('robot:='):
                args = [a for a in args if not a.startswith('robot:=')]
            args.append(str(item))
        return ['ros2', 'launch', package, launch_file, *args]

    def _spawn(self, spec, extra_args, log_name):
        os.makedirs(self.log_dir, exist_ok=True)
        log_path = os.path.join(self.log_dir, f'{log_name}.log')
        log_file = open(log_path, 'a', encoding='utf-8')
        log_file.write(
            f'\n===== {datetime.now():%Y-%m-%d %H:%M:%S} 启动 {log_name} =====\n')
        log_file.flush()
        command = self._launch_command(spec, extra_args)
        self._node.get_logger().info(
            f'执行：{" ".join(command)}（日志 {log_path}）')
        proc = subprocess.Popen(
            command, stdout=log_file, stderr=subprocess.STDOUT,
            preexec_fn=os.setsid, env=os.environ.copy())
        return proc, log_path

    @staticmethod
    def _terminate(proc, timeout=15.0):
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass

    # ==================== 残留进程 ====================
    def warn_stale(self):
        """开机就看一眼有没有上一轮留下的仿真/Nav2/建图进程。"""
        for pattern, label in (('gazebo.launch.py', '仿真'),
                               ('nav2.launch.py', '导航'),
                               ('slam.launch.py', '建图'),
                               ('lidar3d_lio.launch.py', '3D LIO')):
            stale = self.find_stale_launches(pattern)
            if not stale:
                continue
            pids = ', '.join(str(pid) for pid, _ in stale)
            self._node.get_logger().warn(
                f'检测到不是本次控制台拉起的{label}进程（PID {pids}）：'
                f'再启动同类模式时会先自动清理')

    def _own_launch_pids(self):
        pids = set()
        for proc in (self._mode_proc, self._sim_proc):
            if proc is not None and proc.poll() is None:
                pids.add(proc.pid)
        for item in self._aux.values():
            proc = item.get('proc')
            if proc is not None and proc.poll() is None:
                pids.add(proc.pid)
        return pids

    def find_stale_launches(self, pattern):
        """列出 cmdline 带 pattern、属于本机器人、但不是本次拉起的 launch 进程。"""
        try:
            result = subprocess.run(
                ['pgrep', '-af', pattern],
                capture_output=True, text=True, timeout=5)
        except (OSError, subprocess.SubprocessError):
            return []
        own = self._own_launch_pids()
        found = []
        for line in result.stdout.splitlines():
            pid_text, _, command = line.partition(' ')
            try:
                pid = int(pid_text)
            except ValueError:
                continue
            if pid == os.getpid() or pid in own:
                continue
            if self.robot_id and f'robot:={self.robot_id}' not in command:
                continue
            found.append((pid, command.strip()))
        return found

    @staticmethod
    def _process_tree(root_pid):
        """按 /proc 的 ppid 关系收集整棵子进程树（含 root 自身）。"""
        parents = {}
        for entry in os.listdir('/proc'):
            if not entry.isdigit():
                continue
            try:
                with open(f'/proc/{entry}/stat', 'rb') as fp:
                    fields = fp.read().rsplit(b')', 1)[1].split()
                parents[int(entry)] = int(fields[1])
            except (OSError, IndexError, ValueError):
                continue
        tree = [root_pid]
        changed = True
        while changed:
            changed = False
            for pid, ppid in parents.items():
                if ppid in tree and pid not in tree:
                    tree.append(pid)
                    changed = True
        return tree

    def kill_stale_launches(self, pattern, label, timeout=15.0):
        """清掉孤儿 launch 进程及其整棵子树。"""
        stale = self.find_stale_launches(pattern)
        if not stale:
            return 0
        pids = []
        for pid, command in stale:
            self._node.get_logger().warn(f'清理残留{label}进程 {pid}：{command}')
            pids.extend(self._process_tree(pid))
        for pid in pids:
            try:
                os.kill(pid, signal.SIGINT)
            except (ProcessLookupError, PermissionError):
                pass
        deadline = time.time() + timeout
        while time.time() < deadline:
            if all(not os.path.exists(f'/proc/{pid}') for pid in pids):
                break
            time.sleep(0.3)
        left = [pid for pid in pids if os.path.exists(f'/proc/{pid}')]
        for pid in left:
            try:
                os.kill(pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass
        self._node.get_logger().warn(
            f'已清理 {len(stale)} 个残留{label}进程'
            f'（{len(pids)} 个进程，强杀 {len(left)} 个）')
        return len(stale)

    def kill_leftover_slam(self):
        """清掉不属于本次控制的 slam_toolbox 进程。"""
        pattern = '[a]sync_slam_toolbox_node'
        try:
            subprocess.run(['pkill', '-INT', '-f', pattern],
                           check=False, timeout=5)
            time.sleep(1.5)
            alive = subprocess.run(['pgrep', '-f', pattern],
                                   capture_output=True, text=True, timeout=5)
            if alive.stdout.strip():
                subprocess.run(['pkill', '-KILL', '-f', pattern],
                               check=False, timeout=5)
                self._node.get_logger().warn('清理了残留的 slam_toolbox 进程')
            return True
        except Exception as exc:  # noqa: BLE001
            self._node.get_logger().warn(f'清理残留 slam 进程失败：{exc}')
            return False
