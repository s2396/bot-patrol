#!/usr/bin/env python3
"""巡检控制台入口：ROS 网关跑在后台线程，HTTP 服务跑在主线程。

    ros2 run patrol_console console_server.py
    ros2 launch patrol_bringup patrol_console.launch.py

启动后浏览器打开 http://<host>:<port>/ 即可操作。
"""
import argparse
import signal
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor

from patrol_console.console_app import ConsoleApp
from patrol_console.gateway import Gateway
from patrol_console.http_api import create_server


def _parse_args(argv):
    parser = argparse.ArgumentParser(description='巡检 Web 控制台')
    parser.add_argument('--host', default=None, help='监听地址，默认取节点参数')
    parser.add_argument('--port', type=int, default=None, help='监听端口，默认取节点参数')
    # 其余参数交给 rclpy（--ros-args -p xxx:=yyy）
    known, remaining = parser.parse_known_args(argv)
    return known, remaining


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    options, ros_args = _parse_args(argv)

    rclpy.init(args=ros_args)
    gateway = None
    server = None
    executor = None
    app = None
    spin_thread = None
    try:
        gateway = Gateway()
        if options.host:
            gateway.host = options.host
        if options.port:
            gateway.port = options.port

        app = ConsoleApp(
            gateway=gateway,
            web_dir=gateway.web_dir,
            routes_dir=gateway.routes_dir,
            builtin_points_file=gateway.builtin_points_file,
            images_dir=gateway.images_dir,
            map_yaml=gateway.map_yaml,
            maps_dir=gateway.map_save_dir,
            maps3d_dir=gateway.maps3d_dir,
        )

        executor = SingleThreadedExecutor()
        executor.add_node(gateway)

        def _spin_forever():
            """回调异常会抛到 spin()，一抛线程就没了。

            线程一没，TF/图像/服务回包/导航反馈全部停摆，但 HTTP 还在，
            页面看不出异常，表现就是点「开始巡检」直接提示任务未启动。
            这里兜住异常并继续 spin，至少让控制台的 ROS 侧活着。
            """
            while rclpy.ok():
                try:
                    executor.spin_once(timeout_sec=0.1)
                except Exception as exc:  # noqa: BLE001
                    gateway.get_logger().error(
                        f'ROS 回调异常（已忽略并继续）：{exc}')
                    time.sleep(0.1)

        spin_thread = threading.Thread(target=_spin_forever, daemon=True)
        spin_thread.start()

        try:
            server = create_server(app, gateway.host, gateway.port)
        except OSError as exc:
            gateway.get_logger().error(
                f'无法监听 {gateway.host}:{gateway.port} —— {exc}')
            return 1

        # rclpy 会接管 SIGINT，这里重新指定，保证主线程能退出
        def _stop(signum, frame):  # noqa: ARG001
            raise KeyboardInterrupt

        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                signal.signal(sig, _stop)
            except (ValueError, OSError):
                pass

        gateway.get_logger().info(
            f'控制台已就绪：http://{gateway.host}:{gateway.port}/ '
            f'（静态资源 {app.web_dir}）')
        server.serve_forever(poll_interval=0.2)
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        if server is not None:
            server.shutdown()
            server.server_close()
        if app is not None:
            app.shutdown()
        if executor is not None:
            executor.shutdown(timeout_sec=2.0)
        if spin_thread is not None and spin_thread.is_alive():
            spin_thread.join(timeout=3.0)
        if gateway is not None:
            gateway.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
