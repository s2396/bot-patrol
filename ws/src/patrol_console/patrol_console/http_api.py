"""HTTP API 与静态资源。

普通接口只做参数解析和 JSON 序列化，业务全部落在 ConsoleApp / Gateway / Runner 上，
后续替换前端或新增接口只需要在这里加一条路由。
"""
import json
import os
import re
import select
import socket
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlparse

CONTENT_TYPES = {
    'html': 'text/html; charset=utf-8',
    'js': 'application/javascript; charset=utf-8',
    'mjs': 'application/javascript; charset=utf-8',
    'css': 'text/css; charset=utf-8',
    'png': 'image/png',
    'jpg': 'image/jpeg',
    'jpeg': 'image/jpeg',
    'svg': 'image/svg+xml',
    'ico': 'image/x-icon',
    'woff2': 'font/woff2',
    'json': 'application/json; charset=utf-8',
}


class ConsoleHandler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.0'
    server_version = 'PatrolConsole/0.1'

    @property
    def app(self):
        return self.server.app

    def log_message(self, fmt, *args):
        return

    # ==================== 基础输出 ====================
    def _send_json(self, payload, code=200):
        body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', CONTENT_TYPES['json'])
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def _ok(self, message='ok', **extra):
        payload = {'ok': True, 'message': message}
        payload.update(extra)
        self._send_json(payload)

    def _fail(self, message, code=400):
        self._send_json({'ok': False, 'message': str(message)}, code)

    def _body(self):
        length = int(self.headers.get('Content-Length') or 0)
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        try:
            data = json.loads(raw.decode('utf-8'))
            return data if isinstance(data, dict) else {}
        except Exception:  # noqa: BLE001
            return {}

    def _static(self, filename):
        rel = os.path.normpath(unquote(str(filename)).lstrip('/'))
        if not rel or rel.startswith('..') or os.path.isabs(rel):
            return self._fail('资源不存在', 404)
        if rel.endswith('/') or rel == '.':
            rel = os.path.join(rel, 'index.html')
        path = os.path.join(self.app.web_dir, rel)
        if not os.path.isfile(path):
            return self._fail('资源不存在', 404)
        extension = rel.rsplit('.', 1)[-1].lower()
        with open(path, 'rb') as fp:
            body = fp.read()
        self.send_response(200)
        self.send_header(
            'Content-Type', CONTENT_TYPES.get(extension, 'application/octet-stream'))
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-cache')
        self.end_headers()
        self.wfile.write(body)

    # ==================== 路由 ====================
    def do_GET(self):  # noqa: N802
        try:
            parsed = urlparse(self.path)
            path = parsed.path.rstrip('/') or '/'
            query = parse_qs(parsed.query)

            if path == '/':
                return self._static('index.html')

            if path == '/api/v1/status':
                return self._send_json(self.app.status())
            if path == '/api/v1/events':
                return self._sse()
            if path == '/api/v1/map':
                return self._send_json(self.app.map_meta())
            if path == '/api/v1/map/image':
                return self._png()
            if path == '/api/v1/map/quality':
                name = query.get('name', [''])[0]
                return self._send_json(self.app.map_quality(name))
            if path == '/api/v1/costmap/image':
                return self._costmap_png()
            if path == '/api/v1/map3d':
                return self._send_json(self.app.map3d_info())
            if path == '/api/v1/map3d/cloud':
                limit = int(query.get('max', ['120000'])[0])
                return self._cloud_binary(self.app.map3d_cloud(limit))
            if path == '/api/v1/map3d/frame':
                limit = int(query.get('max', ['100000'])[0])
                return self._cloud_binary(self.app.map3d_frame(limit))
            if path == '/api/v1/map3d/library':
                return self._send_json({'maps': self.app.list_maps3d()})
            if path == '/api/v1/map3d/meshes':
                return self._send_json({'meshes': self.app.list_meshes()})
            match = re.match(
                r'^/api/v1/map3d/meshes/([^/]+)/(ply|obj|tsdf)$', path)
            if match:
                return self._mesh_file(
                    unquote(match.group(1)), match.group(2))
            if path == '/api/v1/mapping/explore':
                return self._send_json(self.app.explore_status())
            match = re.match(
                r'^/api/v1/map3d/library/([^/]+)/(cloud|file)$', path)
            if match:
                name = unquote(match.group(1))
                if match.group(2) == 'cloud':
                    return self._cloud_binary(self.app.load_map3d(name))
                return self._ply_file(name)

            if path == '/api/v1/worlds':
                return self._send_json({'worlds': self.app.list_worlds()})
            if path == '/api/v1/maps':
                return self._send_json({'maps': self.app.list_maps()})

            match = re.match(r'^/api/v1/maps/([^/]+)/image$', path)
            if match:
                return self._map_png(unquote(match.group(1)))
            if path == '/api/v1/routes':
                return self._send_json({'routes': self.app.list_routes()})
            if path == '/api/v1/patrol/status':
                return self._send_json(self.app.runner.status())
            if path == '/api/v1/monitor':
                return self._send_json(
                    self.app.monitor(query.get('log', [''])[0]))
            if path == '/api/v1/settings':
                return self._send_json(self.app.settings())
            if path == '/api/v1/images':
                limit = int(query.get('limit', ['60'])[0])
                return self._send_json({'images': self.app.list_images(limit)})
            if path == '/api/v1/camera/stream':
                return self._mjpeg()

            match = re.match(r'^/api/v1/routes/([^/]+)$', path)
            if match:
                name = unquote(match.group(1))
                return self._send_json(self.app.get_route(name))

            match = re.match(r'^/api/v1/images/([^/]+)$', path)
            if match:
                return self._image_file(unquote(match.group(1)))

            if path.startswith('/api/'):
                return self._fail('接口不存在', 404)
            # 其余路径都当作 web 目录下的静态资源（支持 js/pages 等子目录）
            return self._static(path)
        except FileNotFoundError as exc:
            self._fail(exc, 404)
        except ValueError as exc:
            self._fail(exc, 400)
        except Exception as exc:  # noqa: BLE001
            self._fail(f'服务器错误：{exc}', 500)

    def do_POST(self):  # noqa: N802
        try:
            path = urlparse(self.path).path.rstrip('/')
            body = self._body()
            # 记一笔：模式切换/巡检启动到底是谁在什么时候触发的，日志里能查
            self.app.gateway.get_logger().info(
                f'POST {path} {json.dumps(body, ensure_ascii=False)}')

            if path == '/api/v1/map/save':
                name = body.get('name') or time.strftime('map_%Y%m%d_%H%M%S')
                ok, message, yaml_path = self.app.gateway.save_map(name)
                if not ok:
                    return self._fail(message, 500)
                self.app.reload_map(yaml_path)
                self.app.gateway.set_navigation_map(yaml_path)
                try:
                    quality = self.app.map_quality(yaml_path)
                except Exception as exc:  # noqa: BLE001
                    quality = {'error': str(exc)}
                return self._ok(message, yaml=yaml_path,
                                map=self.app.map_meta(), quality=quality)

            if path == '/api/v1/map/live':
                meta = self.app.live_map()
                if meta is None:
                    return self._fail('暂时没有 /map 数据（未建图或话题未发布）', 404)
                return self._ok('实时地图已更新', map=meta)

            if path == '/api/v1/planner':
                name = self.app.gateway.set_planner(body.get('planner', ''))
                return self._ok(
                    f'规划器已切换为 {name}（导航模式重启后生效）',
                    planner=self.app.gateway.planner_snapshot(),
                    mode=self.app.gateway.status()['mode'])

            if path == '/api/v1/costmap/clear':
                cleared = self.app.gateway.clear_costmaps()
                if not cleared:
                    return self._fail('代价地图服务不可用（Nav2 未启动或未就绪）', 409)
                return self._ok('已清除代价地图', cleared=cleared)

            if path == '/api/v1/routes':
                name = body.get('name', '')
                data = self.app.create_route(
                    name, bool(body.get('loop', False)),
                    float(body.get('wait_time', 2.0)),
                    on_failure=body.get('on_failure', 'stop'))
                return self._ok('路线已创建', route=name, points=len(
                    data['patrol_points']))

            if path == '/api/v1/localization':
                self.app.gateway.set_initial_pose(
                    float(body.get('x', 0.0)), float(body.get('y', 0.0)),
                    float(body.get('yaw', 0.0)))
                return self._ok('初始位姿已发布')

            if path == '/api/v1/goal':
                ok, message = self.app.gateway.send_goal(
                    float(body.get('x', 0.0)), float(body.get('y', 0.0)),
                    float(body.get('yaw', 0.0)))
                return self._ok(message) if ok else self._fail(message)

            if path == '/api/v1/patrol/start':
                ok, message = self.app.runner.start(body.get('route', ''))
                return self._ok(message) if ok else self._fail(message)

            if path == '/api/v1/patrol/stop':
                ok, message = self.app.runner.stop()
                return self._ok(message) if ok else self._fail(message)

            if path == '/api/v1/patrol/skip':
                ok, message = self.app.runner.skip()
                return self._ok(message) if ok else self._fail(message)

            if path == '/api/v1/voice':
                text = body.get('text', '')
                ok, message = self.app.gateway.speak(text, timeout=15.0)
                return self._ok(message) if ok else self._fail(message)

            if path == '/api/v1/simulation':
                if body.get('action', 'start') == 'stop':
                    ok, message = self.app.stop_simulation()
                else:
                    ok, message = self.app.start_simulation(
                        gui=bool(body.get('gui', True)),
                        world=str(body.get('world', '') or ''))
                return self._ok(message) if ok else self._fail(message)

            if path == '/api/v1/mode':
                mode = body.get('mode', '')
                if mode == 'stop':
                    ok, message = self.app.stop_mode()
                else:
                    ok, message = self.app.start_mode(mode)
                return self._ok(message) if ok else self._fail(message)

            if path == '/api/v1/home':
                if body.get('action', 'reset') == 'restart_mapping':
                    ok, message = self.app.restart_mapping()
                else:
                    ok, message = self.app.reset_to_home()
                return self._ok(message) if ok else self._fail(message)

            if path == '/api/v1/estop':
                ok, message = self.app.estop()
                return self._ok(message) if ok else self._fail(message)

            if path == '/api/v1/teleop':
                linear, angular = self.app.gateway.teleop(
                    body.get('linear', 0.0), body.get('angular', 0.0))
                return self._ok('已发送', linear=linear, angular=angular)

            if path == '/api/v1/mapping/explore':
                if str(body.get('action', 'start')).lower() == 'stop':
                    ok, message = self.app.stop_explore()
                else:
                    ok, message = self.app.start_explore()
                if not ok:
                    return self._fail(message, 409)
                return self._ok(message, explore=self.app.explore_status())

            if path == '/api/v1/maps/load':
                meta = self.app.load_map(body.get('name', ''))
                return self._ok(f'地图已加载：{body.get("name", "")}', map=meta)

            if path == '/api/v1/maps/refresh':
                meta = self.app.refresh_map()
                return self._ok('地图已刷新', map=meta)

            if path == '/api/v1/maps/save-as':
                summary = self.app.save_map_copy(
                    body.get('source', ''), body.get('name', ''),
                    body.get('image'))
                return self._ok(
                    f'已另存为新地图：{summary["name"]}', map=summary)

            if path == '/api/v1/map3d/reset':
                ok, message = self.app.reset_map3d()
                return self._ok(message) if ok else self._fail(message)
            if path == '/api/v1/map3d/save':
                summary = self.app.save_map3d(body.get('name', ''))
                return self._ok(f'3D 地图已保存：{summary["name"]}', map=summary)
            if path == '/api/v1/map3d/reconstruct':
                stats = self.app.reconstruct_map3d(body.get('name', ''))
                return self._ok(
                    f'3D 重建完成：{stats["mesh_triangles"]} 三角面', recon=stats)

            match = re.match(r'^/api/v1/routes/([^/]+)/points$', path)
            if match:
                name = unquote(match.group(1))
                if body.get('use_current'):
                    pose, localized = self.app.gateway.pose_snapshot()
                    if pose is None:
                        return self._fail('机器人当前没有位姿，无法记录', 409)
                    if not localized:
                        return self._fail('定位未就绪，请先设置初始位姿', 409)
                    x, y, yaw = pose
                else:
                    x = float(body.get('x', 0.0))
                    y = float(body.get('y', 0.0))
                    yaw = float(body.get('yaw', 0.0))
                point = self.app.add_point(
                    name, x, y, yaw, body.get('speech'),
                    point_name=body.get('point_name'))
                return self._ok('点位已记录', point=point,
                                route=self.app.get_route(name))

            return self._fail('接口不存在', 404)
        except (ValueError, FileExistsError, IndexError) as exc:
            self._fail(exc, 400)
        except FileNotFoundError as exc:
            self._fail(exc, 404)
        except Exception as exc:  # noqa: BLE001
            self._fail(f'服务器错误：{exc}', 500)

    def do_PATCH(self):  # noqa: N802
        try:
            path = urlparse(self.path).path.rstrip('/')
            body = self._body()

            match = re.match(r'^/api/v1/routes/([^/]+)/points/(\d+)$', path)
            if match:
                name = unquote(match.group(1))
                point = self.app.update_point(name, int(match.group(2)), body)
                return self._ok('点位已更新', point=point,
                                route=self.app.get_route(name))

            match = re.match(r'^/api/v1/routes/([^/]+)$', path)
            if not match:
                return self._fail('接口不存在', 404)
            name = unquote(match.group(1))
            data = self.app.store.update_settings(
                name,
                loop=body.get('loop'),
                wait_time=body.get('wait_time'),
                on_failure=body.get('on_failure'))
            self._ok('路线设置已更新', route=self.app.get_route(name),
                     loop=data['loop'], wait_time=data['wait_time'],
                     on_failure=data['on_failure'])
        except FileNotFoundError as exc:
            self._fail(exc, 404)
        except IndexError as exc:
            self._fail(exc, 400)
        except (ValueError, TypeError) as exc:
            self._fail(exc, 400)
        except Exception as exc:  # noqa: BLE001
            self._fail(f'服务器错误：{exc}', 500)

    def do_DELETE(self):  # noqa: N802
        try:
            path = urlparse(self.path).path.rstrip('/')
            if path == '/api/v1/goal':
                ok = self.app.gateway.cancel_goal()
                return self._ok('已请求取消导航') if ok else self._fail('没有可取消的导航')

            match = re.match(r'^/api/v1/map3d/library/([^/]+)$', path)
            if match:
                removed = self.app.delete_map3d(unquote(match.group(1)))
                return self._ok(f'已删除 3D 地图：{removed}')

            match = re.match(r'^/api/v1/maps/([^/]+)$', path)
            if match:
                name = unquote(match.group(1))
                removed = self.app.delete_map(name)
                return self._ok(f'已删除地图：{name}', removed=removed)

            match = re.match(
                r'^/api/v1/routes/([^/]+)/points/(\d+)$', path)
            if match:
                name = unquote(match.group(1))
                removed = self.app.store.delete_point(name, int(match.group(2)))
                return self._ok(
                    f'已删除 {removed.get("name", "")}',
                    route=self.app.get_route(name))

            match = re.match(r'^/api/v1/routes/([^/]+)$', path)
            if match:
                name = unquote(match.group(1))
                self.app.delete_route(name)
                return self._ok(f'已删除路线：{name}')

            match = re.match(r'^/api/v1/images/([^/]+)$', path)
            if match:
                name = self.app.delete_image(unquote(match.group(1)))
                return self._ok(f'已删除图片：{name}')

            return self._fail('接口不存在', 404)
        except FileNotFoundError as exc:
            self._fail(exc, 404)
        except IndexError as exc:
            self._fail(exc, 400)
        except ValueError as exc:
            self._fail(exc, 400)
        except Exception as exc:  # noqa: BLE001
            self._fail(f'服务器错误：{exc}', 500)

    # ==================== 流式响应 ====================
    def _png(self):
        png, version = self.app.map.png()
        if not png:
            return self._fail('地图尚未加载', 404)
        self.send_response(200)
        self.send_header('Content-Type', CONTENT_TYPES['png'])
        self.send_header('Content-Length', str(len(png)))
        self.send_header('Cache-Control', 'no-cache')
        self.send_header('ETag', f'"{version}"')
        self.end_headers()
        self.wfile.write(png)

    def _costmap_png(self):
        """返回与当前静态地图同尺寸的代价地图叠加层（透明背景）。"""
        png = self.app.costmap_png()
        if not png:
            return self._fail('当前没有代价地图数据（Nav2 未运行或未发布）', 404)
        self.send_response(200)
        self.send_header('Content-Type', CONTENT_TYPES['png'])
        self.send_header('Content-Length', str(len(png)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(png)

    def _cloud_binary(self, payload):
        """点云二进制（P3DM）：payload 为 (bytes, 版本号)。"""
        body, version = payload
        self.send_response(200)
        self.send_header('Content-Type', 'application/octet-stream')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Map-Version', str(version))
        self.end_headers()
        self.wfile.write(body)

    def _mesh_file(self, name, fmt):
        path = self.app.mesh_file(name, fmt)
        ctype = {
            'ply': 'application/octet-stream',
            'obj': 'text/plain; charset=utf-8',
            'tsdf': 'application/octet-stream',
        }.get(fmt, 'application/octet-stream')
        with open(path, 'rb') as fp:
            body = fp.read()
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header(
            'Content-Disposition',
            f'attachment; filename="{os.path.basename(path)}"')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def _ply_file(self, name):
        """以附件形式下发 PLY，供浏览器下载。"""
        path = self.app.map3d_file(name)
        with open(path, 'rb') as fp:
            body = fp.read()
        self.send_response(200)
        self.send_header('Content-Type', 'application/octet-stream')
        self.send_header('Content-Disposition',
                         f'attachment; filename="{os.path.basename(path)}"')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def _map_png(self, name):
        """返回指定地图的原始图像（地图编辑器加载用）。"""
        png = self.app.map_image_png(name)
        self.send_response(200)
        self.send_header('Content-Type', CONTENT_TYPES['png'])
        self.send_header('Content-Length', str(len(png)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(png)

    def _image_file(self, name):
        path = self.app.image_path(name)
        if path is None:
            return self._fail('图片不存在', 404)
        with open(path, 'rb') as fp:
            body = fp.read()
        self.send_response(200)
        self.send_header('Content-Type', 'image/jpeg')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'max-age=3600')
        self.end_headers()
        self.wfile.write(body)

    def _sse(self):
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream; charset=utf-8')
        self.send_header('Cache-Control', 'no-cache')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.close_connection = True
        try:
            while self.app.running:
                payload = json.dumps(self.app.status(), ensure_ascii=False)
                self.wfile.write(f'data: {payload}\n\n'.encode('utf-8'))
                self.wfile.flush()
                time.sleep(1.0)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _client_gone(self):
        """没有数据可写时也能发现客户端已经断开，避免线程滞留。"""
        try:
            readable, _, _ = select.select([self.connection], [], [], 0)
        except (OSError, ValueError):
            return True
        if not readable:
            return False
        try:
            return not self.connection.recv(1, socket.MSG_PEEK)
        except OSError:
            return True

    def _mjpeg(self):
        self.send_response(200)
        self.send_header(
            'Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.close_connection = True
        last = None
        try:
            while self.app.running:
                jpeg = self.app.gateway.latest_jpeg()
                if jpeg is not None and jpeg is not last:
                    last = jpeg
                    header = (
                        b'--frame\r\nContent-Type: image/jpeg\r\n'
                        b'Content-Length: ' + str(len(jpeg)).encode() + b'\r\n\r\n')
                    self.wfile.write(header)
                    self.wfile.write(jpeg)
                    self.wfile.write(b'\r\n')
                    self.wfile.flush()
                elif self._client_gone():
                    break
                time.sleep(0.1)
        except (BrokenPipeError, ConnectionResetError):
            pass


def create_server(app, host, port):
    server = ThreadingHTTPServer((host, port), ConsoleHandler)
    server.daemon_threads = True
    server.app = app
    return server
