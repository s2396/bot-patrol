"""巡检任务执行器：开始/停止，逐点导航 + 拍照 + 语音播报。"""
import os
import re
import threading
import time

from datetime import datetime


class PatrolRunner:
    def __init__(self, gateway, store, images_dir):
        self.gateway = gateway
        self.store = store
        self.images_dir = os.path.abspath(os.path.expanduser(images_dir))
        os.makedirs(self.images_dir, exist_ok=True)

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._skip = threading.Event()
        self._thread = None
        self._index = self._scan_index()
        self._state = {
            'running': False,
            'route': None,
            'index': 0,
            'total': 0,
            'cycle': 0,
            'current': '',
            'message': '空闲',
            'started_at': None,
            'finished_at': None,
            'point_started_at': None,
            'images': [],
            'last_result': None,
            'speech_error': '',
        }

    # ==================== 工具 ====================
    def _scan_index(self):
        max_index = 0
        try:
            for name in os.listdir(self.images_dir):
                match = re.match(r'^(\d+)_', name)
                if match:
                    max_index = max(max_index, int(match.group(1)))
        except OSError:
            pass
        return max_index

    def _update(self, **kwargs):
        with self._lock:
            self._state.update(kwargs)

    def _sleep(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            if self._stop.wait(0.1):
                return

    def _speak(self, text, timeout=8.0):
        """播报只是提醒：任何失败都只记录，绝不中断巡检。"""
        try:
            ok, message = self.gateway.speak(text, timeout=timeout)
        except Exception as exc:  # noqa: BLE001
            ok, message = False, f'播报异常：{exc}'
        if not ok:
            self._update(speech_error=message)
            self.gateway.get_logger().warn(f'语音播报失败（已忽略）：{message}')
        else:
            self._update(speech_error='')
        return ok

    def _capture(self, name):
        self._index += 1
        path = self.gateway.capture_image(name, self.images_dir, self._index)
        if path is None:
            self._update(message=f'{name} 没有可用图像，跳过拍照')
            return None
        with self._lock:
            self._state['images'].append(os.path.basename(path))
        return path

    # ==================== 控制 ====================
    def start(self, route_name):
        with self._lock:
            if self._state['running']:
                return False, '巡检任务已在运行'

        data = self.store.load(route_name)
        points = data.get('patrol_points') or []
        if not points:
            return False, f'路线 {route_name} 没有巡检点'

        self._stop.clear()
        self._skip.clear()
        with self._lock:
            self._state.update({
                'running': True,
                'route': route_name,
                'index': 0,
                'total': len(points),
                'cycle': 0,
                'current': '',
                'message': '任务启动',
                'started_at': time.time(),
                'finished_at': None,
                'point_started_at': None,
                'images': [],
                'last_result': None,
            })

        self._thread = threading.Thread(
            target=self._loop, args=(route_name, data), daemon=True)
        self._thread.start()
        return True, f'已开始巡检 {route_name}（{len(points)} 个点）'

    def stop(self):
        with self._lock:
            if not self._state['running']:
                return False, '当前没有运行中的巡检任务'
            self._state['message'] = '正在停止…'
        self._stop.set()
        self._skip.clear()
        # 取消目标 + 零速兜底，并立刻唤醒导航等待线程（不再等 8 秒）
        self.gateway.abort_navigation(zero_duration=0.6)
        return True, '已停止巡检任务'

    def skip(self):
        """放弃当前点，继续下一个点（不结束整个任务）。"""
        with self._lock:
            if not self._state['running']:
                return False, '当前没有运行中的巡检任务'
        self._skip.set()
        self.gateway.cancel_goal()
        return True, '已请求跳过当前点'

    def status(self):
        with self._lock:
            state = dict(self._state)
            state['images'] = list(self._state['images'])
        now = time.time()
        if state['started_at'] is not None:
            end = state['finished_at'] or now
            state['elapsed'] = round(end - state['started_at'], 1)
        else:
            state['elapsed'] = 0.0
        if state['point_started_at']:
            state['point_elapsed'] = round(now - state['point_started_at'], 1)
        else:
            state['point_elapsed'] = 0.0
        return state

    # ==================== 主循环 ====================
    def _loop(self, route_name, data):
        gateway = self.gateway
        points = data.get('patrol_points') or []
        default_wait = float(data.get('wait_time', 2.0))
        loop_enabled = bool(data.get('loop', False))
        on_failure = str(data.get('on_failure', 'stop') or 'stop').lower()
        max_retries = gateway.max_retries
        nav_timeout = getattr(gateway, 'nav_timeout', 180.0)
        stall_timeout = getattr(gateway, 'stall_timeout', 25.0)
        failed_point = ''
        error = ''
        blocked = False

        try:
            # 先确认定位可用：AMCL 刚启动/刚复位时位姿还在收敛，
            # 这时直接发目标会沿着带偏的朝向跑偏（小房间 1 m 内就能撞上柱子）
            self._update(message='等待定位就绪…')
            ok, loc_msg = gateway.wait_for_localization()
            if not ok:
                blocked = True
                error = loc_msg
                return
            gateway.get_logger().info(f'巡检启动前定位检查：{loc_msg}')
            self._speak(f'巡检任务开始，共{len(points)}个巡检点', timeout=6.0)
            cycle = 0
            while not self._stop.is_set():
                cycle += 1
                self._update(cycle=cycle)
                for position, point in enumerate(points, start=1):
                    if self._stop.is_set():
                        break
                    name = str(point.get('name', f'P{position}'))
                    self._skip.clear()
                    self._update(
                        index=position, current=name,
                        point_started_at=time.time(),
                        message=f'前往 {name}（{position}/{len(points)}）')

                    reached = False
                    skipped = False
                    for attempt in range(1, max_retries + 1):
                        if self._stop.is_set():
                            break
                        if attempt > 1:
                            # 上一轮失败可能留下残留障碍/代价，清一次再试
                            gateway.clear_costmaps()
                        result = gateway.navigate_and_wait(
                            float(point['x']), float(point['y']),
                            float(point.get('yaw', 0.0)),
                            stop_event=self._stop,
                            skip_event=self._skip,
                            timeout=nav_timeout,
                            stall_timeout=stall_timeout)
                        if result == 'succeeded':
                            reached = True
                            break
                        if self._stop.is_set():
                            break
                        if self._skip.is_set():
                            skipped = True
                            break
                        self._update(
                            message=f'{name} 导航失败（{result}），'
                                    f'重试 {attempt}/{max_retries}')
                        self._sleep(2.0)

                    if self._stop.is_set():
                        break
                    if skipped:
                        self._skip.clear()
                        self._update(
                            message=f'已跳过 {name}', last_result='skipped')
                        continue
                    if not reached:
                        if on_failure == 'stop':
                            failed_point = name
                            self._update(
                                message=f'{name} 无法到达，任务已停止（失败策略：停止）',
                                last_result='aborted')
                            break
                        self._update(
                            message=f'{name} 未到达，已按设置跳过',
                            last_result='aborted')
                        continue

                    self._update(message=f'{name} 到达，记录图像')
                    speech = str(point.get('speech') or '').strip()
                    if not speech:
                        speech = f'已到达{name}，巡检正常'
                    self._update(message=f'{name} 到达，播报：{speech}')
                    # 语音只是提醒，失败绝不能中断巡检
                    self._speak(speech, timeout=8.0)
                    path = self._capture(name)
                    if path is not None:
                        self._update(
                            message=f'已记录 {os.path.basename(path)}',
                            last_result='succeeded')
                    self._sleep(float(point.get('wait_time', default_wait)))

                if failed_point or self._stop.is_set():
                    break
                if not loop_enabled:
                    break
        except Exception as exc:  # noqa: BLE001
            error = str(exc)
            self._update(message=f'任务异常：{exc}')
            gateway.get_logger().error(f'巡检任务异常：{exc}')
        finally:
            stopped = self._stop.is_set()
            if stopped:
                gateway.abort_navigation(zero_duration=0.3)
            self._skip.clear()
            if stopped:
                message = '任务已停止'
            elif blocked:
                message = f'任务未启动：{error}'
            elif error:
                message = f'任务异常：{error}'
            elif failed_point:
                message = f'任务终止：{failed_point} 无法到达'
            else:
                message = '任务完成'
            self._update(
                running=False,
                finished_at=time.time(),
                point_started_at=None,
                message=message)
            if blocked:
                # 任务根本没跑起来，别播“巡检任务结束”误导人
                self._speak(f'巡检任务无法启动：{error}', timeout=8.0)
            elif not stopped:
                self._speak('巡检任务结束', timeout=6.0)
            self.gateway.get_logger().info(
                f'巡检任务结束：路线 {route_name}，'
                f'新建图像 {len(self.status()["images"])} 张')
