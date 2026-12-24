# bot 巡检机器人平台 · 项目文档

> 本文档依据仓库当前代码（`ws/src` 下 4 个平台包 + 1 个机器人包）与 `docs/adr/0001~0009` 整理，覆盖架构、包/模块职责、接口契约、数据格式、配置项与已知限制。
> 快速上手请看根目录 `README.md`；本文档面向需要改代码、接新机器人或排查问题的读者。

---

## 1. 项目概览

| 项 | 内容 |
|---|---|
| 定位 | 两轮差速巡检机器人的**仿真 + 网页控制台**一体化系统 |
| 技术栈 | ROS 2 Humble · Gazebo Classic 11 · Nav2 · slam_toolbox · Vue 3（零构建） |
| 平台名 | `bot`（仓库根与数据根 `~/bot`，工作空间 `~/bot/ws`） |
| 交付形态 | 启动一台 Web 服务，浏览器完成建图 → 存图 → 定位导航 → 路线编排 → 自动巡检 → 留档监控 |
| 数据根 | `~/bot/{maps,routes,patrol_images,logs}` |
| 许可 | Apache-2.0（`ws/src/robots/fishbot/fishbot_robot/LICENSE`） |

核心能力：

1. **一键仿真与建图**：Web 上启停 Gazebo、启停 `slam_toolbox`，地图实时生长。
2. **地图库**：浏览/预览/加载/删除，内置栅格笔刷编辑器（擦除、补墙）另存新图。
3. **导航**：地图点选目标、拖拽设初始位姿、四选一全局规划器、清代价地图、回原点。
4. **巡检编排**：可视化编路线（循环、单点停留、失败策略），执行中显示进度、可跳过当前点。
5. **留档**：每到一个巡检点自动语音播报 + 拍照，照片按 `序号_点位_时间戳` 归档。
6. **3D 建图与 LIO/GICP**：Go2 提供 12 线 3D LiDAR + 200 Hz 6DoF IMU；建图模式伴随启动 C++ `lidar3d_lio_node`，IMU 预测 + PCL GICP scan-to-map 输出 `/lidar3d/odom` 和 `/lidar3d/map`，独立 `map3d` 体素地图；无 3D LiDAR 时退回深度相机点云体素图。保存/重建时做统计离群点过滤、TSDF 融合和 Marching Cubes 网格导出（PLY/OBJ/NPZ）。
7. **自动探索建图与质量评估**：建图模式下按 `/map` 前沿自动规划并走遍可达区域（`mapping_explore.py`），保存时修正 `free_thresh` 避免未知区被判成可通行，提供 `GET /api/v1/map/quality` 质量指标。
7. **监控**：进程/节点/话题、launch 日志尾部、CPU/内存负载、摄像头 MJPEG 预览、键盘遥控、急停。

---

## 2. 术语与领域模型

见 `CONTEXT.md`，以下为平台侧的正式词汇（文档与代码保持一致）：

| 术语 | 含义 | 不要叫 |
|---|---|---|
| **Platform（平台）** | 与具体机器人无关的巡检能力集合（控制台、建图/导航编排、巡检任务、地图与路线管理） | 系统、框架 |
| **Robot Bundle（机器人包）** | 以 ROS 包交付、经 `colcon` 安装后可被平台发现的机器人资产（URDF/mesh/参数/档案） | 模型包、上传的机器人 |
| **Robot Profile（机器人档案）** | 描述“如何驱动这台机器人”的声明（运动接口、frame、话题、限速、参数文件引用） | 配置文件、robot.yaml |
| **Robot Params（机器人参数）** | Nav2/SLAM/控制器调参文件，由档案以文件路径引用，不含 frame 与话题 | 档案 |
| **Motion Interface（运动接口）** | 档案中的 `command` / `reference_frame` / `holonomic` / `max_linear` / `max_angular` / `adapter` | 底盘类型、chassis.type |
| **Interface Mapping（接口映射）** | 档案 `interfaces` 段：标准接口名 → 该机器人实际话题/frame | remap |
| **Bringup（启动编排）** | 平台把一份档案 + 一个场地 + 若干参数文件组装成一次启动；机器人包不提供 launch | 启动脚本 |
| **World（场地）** | 仿真场景文件，属于平台资产（`patrol_bringup/world/`） | 地图、场景包 |
| **Map（地图）** | 某机器人在某场地建图产出的栅格地图（`.yaml` + `.pgm`） | 场地 |
| **Route（路线）** | 建立在某张地图之上、按 `map` 坐标系编排的巡检点序列 | 任务、点位表 |
| **Session（会话）** | 一次 Bringup 的输入组合（机器人 × 场地）；**当前版本尚未实现**，见 §12 | 运行配置 |

设计原则（`docs/adr/`）：

- 机器人以 ROS 包交付，不做裸 zip 上传（ADR-0001）。
- 启动编排归平台，机器人包只交付 xacro/参数/档案（ADR-0002）。
- 包结构 4 + 1：`patrol_console` / `patrol_bringup` / `patrol_missions` / `patrol_interfaces` + `robots/<id>/<id>_robot`（ADR-0003）。
- 档案只声明运动接口，不声明底盘类型，平台中没有 `if robot == 'go2'`（ADR-0004）。
- frame 与话题由档案统一映射，参数文件只留调参（ADR-0005）。

---

## 3. 系统架构

### 3.1 分层视图

```
┌──────────────────────────────────────────────────────────────┐
│ 浏览器：Vue 3 单页控制台   http://<host>:8080                  │
│ 建图 │ 地图库 │ 导航 │ 巡检 │ 巡检图像 │ 监控 │ 设置            │
└──────────────────────────┬───────────────────────────────────┘
                           │ HTTP REST / SSE(1s) / MJPEG
┌──────────────────────────▼───────────────────────────────────┐
│ patrol_console（平台）                                         │
│   console_server  进程入口（ROS 线程 + HTTP 主线程）            │
│   http_api        REST 路由 / 静态资源 / SSE / MJPEG           │
│   console_app     用例聚合、PNG 渲染、地图库、路线、监控         │
│   gateway         ROS 门面（话题/动作/服务绑定、位姿、模式）     │
│   runner          巡检状态机    navigation  Nav2 目标生命周期   │
│   process_manager launch 子进程   media  相机与栅格缓存         │
│   store          路线 YAML        map_utils 静态地图            │
│   profile        档案发现/解析/校验    speech 语音客户端        │
└──────────────────────────┬───────────────────────────────────┘
                           │ rclpy
┌──────────────────────────▼───────────────────────────────────┐
│ patrol_bringup（平台启动编排）                                  │
│   robot.launch.py robot:=<id> world:=<name> slam/nav/missions  │
│   gazebo / nav2 / slam / patrol / patrol_console / record_points│
│   world/ 场地文件        config/slam_params.yaml               │
└──────────────────────────┬───────────────────────────────────┘
                           │
┌──────────────────────────▼───────────────────────────────────┐
│ patrol_missions（平台能力）      patrol_interfaces（平台契约）   │
│   patrol_node / record_points / speech_text_server             │
└──────────────────────────┬───────────────────────────────────┘
                           │
┌──────────────────────────▼───────────────────────────────────┐
│ robots/fishbot/fishbot_robot（机器人包，不含 launch）           │
│   URDF/Xacro · rviz · 出厂地图 · nav2_params                    │
│   config/robot_profile.yaml ← 平台按 <id>_robot + profile 发现  │
└──────────────────────────────────────────────────────────────┘
```

### 3.2 进程与线程拓扑

| 进程/线程 | 由谁创建 | 职责 |
|---|---|---|
| HTTP 主线程 | `console_server.py` | `ThreadingHTTPServer.serve_forever(poll_interval=0.2)` |
| ROS spin 线程 | `console_server.py` | `SingleThreadedExecutor.spin_once(0.1)` 循环，所有 rclpy 回调 |
| HTTP 连接线程 | `ThreadingHTTPServer` | 每连接一线程（`daemon_threads=True`），SSE/MJPEG 为长连接 |
| 巡检线程 | `runner.PatrolRunner.start()` | 逐点阻塞式导航 + 播报 + 拍照，`daemon` |
| launch 子进程 | `process_manager` | `ros2 launch ...`（仿真 / 建图 / 导航），进程组管理 |

**关键约束**：ROS 只有一个执行器线程。任何在 spin 线程里等待另一个回调的写法都会造成全站死锁，因此所有“等待服务/动作结果”的地方统一用 `threading.Event` + `future.add_done_callback`（`gateway._call_service`、`speech.speak`、`navigation.navigate_and_wait`）。

跨线程共享数据用细粒度锁：

| 锁 | 位置 | 保护对象 |
|---|---|---|
| `Gateway._lock` | `gateway.py` | `_pose` / `_localized` / `_tilt` |
| `Gateway._proc_lock` (RLock) | `gateway.py` | `restart_mapping` 整段“停 SLAM→复位→重开建图” |
| `ProcessManager._lock` (RLock) | `process_manager.py` | 所有 spawn/terminate（可重入，因 `start_mode` 内会调 `stop_mode`） |
| `NavigationClient._lock` | `navigation.py` | 目标状态字段与 handle/future |
| `MediaCache` × 4 锁 | `media.py` | JPEG / `/map` / costmap / `/plan` 各自独立，互不阻塞 |
| `RouteStore._lock` | `store.py` | 路线读-改-写原子化 |
| `MapManager._lock` | `map_utils.py` | 地图元信息与 PNG 缓存 |
| `PatrolRunner._lock` | `runner.py` | 巡检状态字典与照片列表 |

---

## 4. 目录结构

```
bot/
├── README.md                    快速上手
├── CONTEXT.md                   领域词汇表（Platform / Robot Profile / Map / Route …）
├── docs/
│   ├── PROJECT.md               本文档
│   └── adr/0001~0009            架构决策记录
├── ws/
│   ├── build/ install/ log/     colcon 产物（.gitignore）
│   └── src/
│       ├── patrol_console/      平台：HTTP API + Vue 3 前端 + ROS 门面 + 档案
│       │   ├── patrol_console/  gateway console_app http_api runner navigation
│       │   │                    media process_manager profile store map_utils speech
│       │   ├── scripts/         console_server.py（可执行入口）
│       │   ├── config/          console_params.yaml
│       │   ├── test/            test_profile.py（Profile 回归测试）
│       │   └── web/             前端（index.html · style.css · js/ · vendor/vue）
│       ├── patrol_bringup/      平台：唯一启动编排
│       │   ├── launch/          robot / gazebo / nav2 / slam / patrol /
│       │   │                    patrol_console / record_points / display_robot
│       │   ├── world/           fishbot_world.world（4×4 m 房间）
│       │   └── config/          slam_params.yaml
│       ├── patrol_missions/     平台：patrol_node / record_points / speech_text_server
│       │   └── config/          patrol_params.yaml · patrol_points.yaml（内置路线）
│       ├── patrol_interfaces/   平台契约：srv/SpeechText.srv
│       └── robots/fishbot/fishbot_robot/
│           ├── urdf/            fishbot.urdf.xacro + base/common/sensors/gazebo
│           ├── params/          nav2_params.yaml
│           ├── map/             fishbot_map.yaml + .pgm（出厂地图）
│           ├── rviz/            fishbot_display.rviz · fishbot_gazebo.rviz
│           ├── config/          robot_profile.yaml ← 平台发现入口
│           └── LICENSE
├── maps/                        运行时地图库（yaml + pgm）
├── routes/                      运行时巡检路线
├── patrol_images/               巡检照片（序号_点位_时间戳.jpg）
├── logs/                        simulation / mapping / navigation / console 日志
└── order/                       临时目录（空）
```

---

## 5. 环境要求与安装

### 5.1 依赖

- Ubuntu 22.04 + ROS 2 Humble
- Gazebo Classic **11**（`gazebo_ros`，**不是** Ignition / Gazebo Sim）
- Python 3.10；前端免 npm（Vue 已随仓库放在 `web/vendor/`）

```bash
sudo apt update
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-cv-bridge ros-humble-xacro ros-humble-joint-state-publisher-gui \
  python3-opencv python3-pil python3-numpy python3-yaml
# 可选：语音播报（缺失时自动降级，不影响巡检与拍照）
sudo apt install -y espeak-ng
```

也可在 `ws/` 下执行 `rosdep install --from-paths src --ignore-src -r -y`。

### 5.2 编译

```bash
git clone <repo> ~/bot          # 建议直接放 ~/bot，数据根默认就是它
cd ~/bot/ws
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` 让 `patrol_console/web`、`patrol_missions/config` 以软链安装——改前端刷新浏览器即生效，改 YAML 无需重编。

构建顺序（由 `exec_depend` 决定）：`patrol_interfaces` → `fishbot_robot` / `patrol_missions` → `patrol_bringup` → `patrol_console`。

---

## 6. 快速开始

### 6.1 Web 控制台

```bash
source /opt/ros/humble/setup.bash
source ~/bot/ws/install/setup.bash
ros2 launch patrol_bringup patrol_console.launch.py
```

浏览器打开 `http://localhost:8080`，四步走完流程：

1. **建图**：点「启动仿真」→ 点「开始建图」→ 用页面遥控或键盘走一圈，右侧地图每 2.5 s 刷新。
2. **保存地图**：点「保存地图」生成 `~/bot/maps/<name>.{yaml,pgm}`；到「地图库」点该图加载，即成为 Nav2 导航地图。
3. **导航**：「导航」页拖拽设初始位姿 → 点选目标 → 可切换 `navfn / navfn_astar / smac / theta`。
4. **巡检**：「巡检」页新建路线 → 逐点「记录当前位姿」（可写播报词）→ 设循环/停留/失败策略 → 开始巡检；「巡检图像」页查看归档。

远端访问：`host` 默认 `0.0.0.0`，局域网用 `http://<IP>:8080`；仅本机可收紧到 `127.0.0.1`（launch 参数或 `console_params.yaml`）。
> 注意：`gateway.py` 里的代码级 fallback 是 `127.0.0.1`，实际生效值来自 `console_params.yaml`（`0.0.0.0`）与 launch 参数。

### 6.2 命令行

```bash
ros2 launch patrol_bringup robot.launch.py slam:=true                 # 仿真 + 建图
ros2 launch patrol_bringup robot.launch.py nav:=true                  # 仿真 + 导航
ros2 launch patrol_bringup robot.launch.py nav:=true missions:=true   # 仿真 + 导航 + 巡检
ros2 launch patrol_bringup robot.launch.py world:=none robot:=go2 nav:=true use_sim_time:=false  # 真机
ros2 launch patrol_bringup robot.launch.py --show-args                 # 查看全部参数

ros2 run nav2_map_server map_saver_cli -f ~/bot/maps/my_map           # 存图
ros2 launch patrol_bringup display_robot.launch.py                    # 只看模型
```

---

## 7. 包与模块详解

### 7.1 patrol_bringup —— 唯一的启动编排

#### `robot.launch.py` 参数表（全部为字符串，布尔由 `_flag()` 解析 `true/1/yes/on`）

| 参数 | 默认 | 作用 |
|---|---|---|
| `robot` | `fishbot` | 机器人 id，决定加载 `<robot>_robot/config/robot_profile.yaml` |
| `world` | `''` | 空=用档案 `world`；`none`=真机跳过 Gazebo；存在文件=直接用；否则在 `patrol_bringup/world/<name>.world` 查找 |
| `model` | `''` | 覆写模型文件；空则档案 `sim.model_path`，再退化到 `<share>/urdf/<robot>.urdf.xacro` |
| `map` | `''` | 覆写导航地图；空则档案 `factory_map` |
| `slam` | `false` | 启动 `slam.launch.py` |
| `nav` | `false` | 启动 `nav2.launch.py` |
| `missions` | `false` | 启动 `patrol.launch.py`（巡检节点 + 语音服务） |
| `gui` | `true` | 是否启动 gzclient |
| `use_sim_time` | `true` | 透传给 slam/nav2/patrol |
| `use_rviz` | `false` | 透传给 gazebo / nav2 |
| `planner` | `navfn` | 透传给 nav2：`navfn / navfn_astar / smac / theta` |
| `image_save_dir` | `''` | 非空才透传给 patrol |

编排逻辑：`OpaqueFunction` 里先算参数，再按 `gazebo`（条件 `world != 'none'`）→ `slam` → `nav2` → `patrol` 的顺序并发 include，彼此无事件等待。`missions` 分支会从档案补 `interfaces.camera → image_topic`、`interfaces.speech_service → speech_service`。

#### 子 launch

| 文件 | 职责与要点 |
|---|---|
| `gazebo.launch.py` | `gzserver`（`verbose:true`）+ 可选 `gzclient` + `robot_state_publisher`（`use_sim_time` 硬编码 True）+ `spawn_entity.py`（`-topic robot_description -entity <robot> -z 0.005`）+ 可选 `rviz2`；`robot_description` 由 `xacro <model>` 生成；统一设置 `XDG_CURRENT_DESKTOP=QT`、清空 `QT_QPA_PLATFORMTHEME` 以避免 Wayland 下 Qt 崩溃 |
| `slam.launch.py` | 转发 `slam_toolbox/online_async_launch.py`，参数 `slam_params_file`（默认 `patrol_bringup/config/slam_params.yaml`）、`use_sim_time` |
| `nav2.launch.py` | 转发 `nav2_bringup/bringup_launch.py`（地图 + AMCL + DWB + BT）+ 可选 `rviz2`；`PLANNERS` 字典定义 4 种全局规划器，把基准 YAML 复制到 `/tmp/nav2_<planner>.yaml` 只替换 `planner_server` 首个插件 |
| `patrol.launch.py` | `speech_text_server`（受 `speech_enabled` 控制）+ `patrol_node`；参数含 `params_file / points_file / image_save_dir / image_topic / speech_service / speech_enabled` |
| `patrol_console.launch.py` | 只起 Web 控制台（`console_gateway`）+ 可选语音服务；**不启仿真/Nav2** |
| `record_points.launch.py` | 只起 `record_points.py`（RViz 录点） |
| `display_robot.launch.py` | 纯模型可视化：rsp（`use_sim_time: False`）+ `joint_state_publisher(_gui)` + rviz（`fishbot_display.rviz`） |

平台资产：`world/fishbot_world.world`（4×4 m 封闭房间，东墙 1 m 门洞，室内圆柱障碍 + 门外方柱，`max_step_size 0.002`）、`config/slam_params.yaml`（`CeresSolver`、分辨率 0.03 m、`max_laser_range 8.0`、`map_update_interval 0.5`；平台仿真里程计无漂移，关闭 scan matching 与回环避免累积偏移；真机可在档案 `params.slam` 指向开启匹配/回环的参数文件）。

---

### 7.2 patrol_console —— Web 控制台

#### 后端模块

分层：`console_server.py`（进程入口）→ `http_api.py`（路由/序列化）→ `console_app.py`（业务聚合）→ `gateway.py`（ROS 门面）→ 能力模块。

| 模块 | 一句话职责 | 主要符号 |
|---|---|---|
| `gateway.py` | ROS 门面：解析参数 + 档案，绑定话题/动作/服务，维护位姿与轻量状态 | `Gateway`：`status()` / `pose_snapshot()` / `process_snapshot()` / `topic_snapshot()` / `node_snapshot()` / `param_snapshot()` / `set_planner()` / `set_navigation_map()` / `save_map()` / `estop()` / `teleop()` / `clear_costmaps()` / `set_initial_pose()` / `start_mode()` / `stop_mode()` / `start_simulation()` / `stop_simulation()` / `reset_to_home()` / `restart_mapping()` |
| `console_app.py` | 应用层：聚合网关 + 路线库 + 地图管理器 + 巡检执行器，含 PNG 渲染 | `ConsoleApp`：`status()` / `live_map()` / `costmap_png()` / `reset_live_map()` / `list_maps()` / `load_map()` / `save_map_copy()` / `delete_map()` / `monitor()` / `settings()` / `list_routes()` / `add_point()` / `list_images()` / `shutdown()` |
| `runner.py` | 巡检状态机：单后台线程逐点导航 + 播报 + 拍照 | `PatrolRunner`：`start()` / `stop()` / `skip()` / `status()` / `_loop()` |
| `process_manager.py` | launch 子进程编排：启停、串行化、日志重定向、残留清理 | `ProcessManager`：`start_mode()` / `stop_mode()` / `start_simulation()` / `stop_simulation()` / `warn_stale()` / `find_stale_launches()` / `kill_stale_launches()` / `kill_leftover_slam()` |
| `navigation.py` | Nav2 目标生命周期：发送/取消/超时/卡死判定/结果复核 | `NavigationClient`：`send_goal()` / `cancel_goal()` / `abort_navigation()` / `navigate_and_wait()` / `publish_zero()` |
| `media.py` | 相机与栅格缓存：高频 ROS 消息 → 线程安全快照 | `MediaCache`：`latest_jpeg()` / `camera_alive()` / `map_grid()` / `costmap_grid()` / `costmap_info()` / `plan_snapshot()` |
| `store.py` | 路线 YAML 读写（唯一写者），原子写入 + 内置路线写时复制 | `RouteStore`：`list_routes()` / `load()` / `create()` / `delete()` / `add_point()` / `delete_point()` / `update_point()` / `update_settings()` |
| `profile.py` | 档案的 ament 发现、路径解析、只读视图与校验 | `RobotProfile`：`get()` / `topic()` / `frame()` / `motion()` / `resolve()` / `validate()` / `summary()`；`discover_profiles()` / `resolve_profile_path()` / `load_profile()` |
| `map_utils.py` | 静态地图加载：yaml+pgm → PNG、元数据、坐标换算 | `MapManager`：`resolve()` / `load()` / `clear()` / `set_png()` / `meta()` / `png()` / `pixel_to_map()` / `map_to_pixel()` |
| `speech.py` | 语音服务客户端，`speak()` 绝不抛异常 | `SpeechClient`：`ready()` / `snapshot()` / `speak()` |
| `http_api.py` | HTTP 层：REST 路由、静态资源、SSE、MJPEG | `create_server()` / `_static()` / `_sse()` / `_mjpeg()` |
| `console_server.py` | 进程入口：ROS 后台线程 + HTTP 主线程 + 信号清理 | `main()` / `_spin_forever()` |

参数优先级统一为 **节点参数 > Robot Profile > 内置 `FALLBACK`**，档案缺字段时控制台仍能启动并给出提示。

#### 启动与退出序列

1. `parse_known_args` 只截 `--host/--port`，其余原样交给 `rclpy.init`。
2. 构造 `Gateway`（节点名 `console_gateway`），命令行覆盖节点参数；构造 `ConsoleApp`，注入 web/routes/images/maps 目录与初始 `map_yaml`。
3. `SingleThreadedExecutor` + 独立 spin 线程（`spin_once(0.1)` + 吞异常，避免回调异常杀掉 spinner 导致“界面正常但功能全废”）。
4. `create_server()` 起 HTTP；端口占用时直接返回 1。
5. 重注册 SIGINT/SIGTERM 为 `KeyboardInterrupt`（rclpy 会接管 SIGINT，否则主线程退不出）。
6. 退出清理顺序：`server.shutdown()` → `app.shutdown()`（回收自己拉起的仿真/模式进程）→ `executor.shutdown()` → join spin 线程 → `destroy_node()` → `rclpy.shutdown()`。

#### 前端

| 项 | 结论 |
|---|---|
| 框架 | Vue 3 全局构建（`web/vendor/vue.global.prod.js`），非 ESM 导入、无 importmap |
| 模块化 | 应用代码用原生 `<script type="module">` + 相对路径 `import`；每个模块 `const { ref, computed } = Vue` |
| 构建 | **无打包器、无 npm、无 CDN**；浏览器逐文件请求，后端静态服务直读磁盘 |
| 页面切换 | 无 vue-router；`state.page` → `COMPONENTS[page]` → `<component :is :key="state.page">`；切页会销毁重建组件 |
| 路由持久化 | `localStorage['fishbot-console-page']` + `location.hash` + `state.page` 三处同步 |
| 目录 | `web/index.html`、`web/style.css`（单文件 18 个分区）、`web/js/{app,store,format}.js`、`js/components/`、`js/pages/` |

**组件**

| 组件 | 职责 |
|---|---|
| `map-canvas.js` | 核心渲染器：底图 PNG → 代价地图叠加 → 路线虚线 → 点位圆+序号+当前点光晕 → Nav2 plan 折线 → goal 十字 → 拖拽箭头 → 机器人箭头；滚轮缩放 0.05~24（围绕光标）、中键/右键/`Shift` 平移、左键拖拽定姿（位移 >3 px 才算 `moved`）、`ResizeObserver` 自动 `fit()`；DPR 适配、线宽 `k = 1/scale` 保持屏幕像素恒定 |
| `map-editor.js` | 栅格笔刷：擦除（254）/ 补墙（0），半径 1~30 px；**逐像素写 RGBA**（避免抗锯齿灰边存成 pgm 后变成“未知区域”导致不可通行）；`toDataURL` → `POST /maps/save-as`，分辨率与 origin 沿用源图 |
| `teleop-pad.js` | 按住键立即发一次 + 每 150 ms 重发；松手/失焦/`Esc`/空格发 (0,0)；线速度 0.05~0.25 m/s、角速度 0.2~1.0 rad/s；键盘 W/A/S/D + 方向键 |
| `camera-view.js` | MJPEG `<img src="/api/v1/camera/stream">`；断流每 5 s 重连 |
| `icon.js` | 24×24 Feather 风格图标表 |
| `viewer3d.js` | 原生 WebGL2 点云渲染器：轨道相机（左键旋转/右键平移/滚轮缩放/双击复位）、圆形点精灵、真彩与高程渐变着色、地面网格与坐标轴、机器人箭头与竖轴、DPR 适配、`setCloud(xyz, rgb)` / `setPose(x, y, yaw)` / `fit()`，零外部依赖 |

**store.js 数据流**

- 单一 `reactive` 状态：`page / theme / connected / status / routes[] / route / images[] / maps[] / monitor / settings / busy{} / toast / logName / tool / layers`。
- `status` 由 SSE 每帧**整体替换**（不合并）；页面不直接读 `state.status`，统一走 `mapMeta` / `robot` / `patrol` 三个 computed。
- 其余数据各自轮询：routes 30 s、images（24 张）15 s、实时栅格 2.5 s（仅建图中）、monitor 2 s、images 页（120 张）10 s。
- 两个统一包装：`api(path, opts)`（自动 JSON、非 2xx 或 `ok:false` 抛错）、`run(key, fn)`（置 `busy[key]`、错误统一 toast、返回 `null` 表示失败）。
- 本地持久化键：`fishbot-console-theme` / `-page` / `-layers`（默认 `cost:false`、`plan:true`）。

**七个页面**

| 页面 | 文件 | 核心功能（主要端点） |
|---|---|---|
| 建图 | `pages/mapping.js` | 启停仿真 `/simulation`、开始/停止建图 `/mode`、实时预览 `/map/live`、存图 `/map/save`、回原点 `/home`、重开建图 `{action:restart_mapping}`；右侧 CameraView + TeleopPad + 地图元信息；`notices` 5 条智能诊断（倾倒/无数据/Nav2 未就绪/等待 `/map`/建图要点） |
| 3D 建图 | `pages/mapping3d.js` | 深度点云实时预览（`Viewer3D`）、真彩/高程着色、跟随机器人、清空 `/map3d/reset`、保存 `/map3d/save`、3D 地图库 `/map3d/library*` 回放/下载/删除；点云摘要来自 SSE 的 `robot.map3d`，体素数变化才拉二进制 |
| 地图库 | `pages/maps.js` | `/maps` 卡片列表（搜索本地过滤）、`/maps/load` 加载、`/maps/<name>` 删除、`/maps/save-as` 编辑另存 |
| 导航 | `pages/navigation.js` | 三段式工具条（拖拽/目标/初始位姿）；`/goal`、`/localization`、`/costmap/clear`、`/home`、`/mode`、`/planner`（导航中应用会自动重启 Nav2）；状态卡显示 `nav.active/state/distance`、`nav_ready`、`localized`；图层开关 plan/cost |
| 巡检 | `pages/patrol.js` | 路线增删改 `/routes*`、点位增删改 `/routes/<name>/points*`（`use_current` 取当前位姿）、执行 `/patrol/{start,stop,skip}`、手动播报 `/voice`；进度条 `index/total`；内置路线禁删 |
| 巡检图像 | `pages/images.js` | `/images?limit=120` 列表、文件名过滤、灯箱预览、删除 `/images/<name>` |
| 监控 | `pages/monitor.js` | `/monitor?log=<name>`：仿真/模式进程 PID 与 uptime、话题表、节点 chip、日志尾部（自动滚底）、CPU/内存 |
| 设置 | `pages/settings.js` | `/settings`：版本、参数快照（只读）、目录与计数、规划器选项、主题切换、连接信息 |

**主题与错误提示**

- 主题：`html[data-theme]` + CSS 变量（`:root` 深色 / `[data-theme="light"]` 覆盖）。界面为简约科技风（扁平面板、细线分隔、单一青色点缀、点阵背景、视口角标）。注意 canvas 调色板在 `map-canvas.js` 与 `map-editor.js` 里另有一份，改配色需同步三处。
- 错误提示三层：`api()` 抛错 → `run()` 统一 `notify(msg, true)` → toast（2800 ms 自动消失）；页面级 `notices` 提示条；后端失败响应统一 `{ok:false, message}`，前端直接展示 `message`。
- 破坏性操作一律 `window.confirm` 二次确认。

---

### 7.3 patrol_missions —— 巡检 / 录点 / 语音

| 可执行 | 节点名 | 作用 |
|---|---|---|
| `patrol_node.py` | `patrol_node` | 读巡检点 YAML，用 `NavigateToPose` 依次导航，到点播报 + 拍照 |
| `record_points.py` | `record_points` | RViz/服务录点，追加写入 `patrol_points.yaml` 并发布 Marker |
| `speech_text_server.py` | `speech_text_server` | 提供 `/speech_text` 服务，调用 `espeak-ng`/`espeak`/`spd-say` 朗读 |

**`patrol_node`**

- 接口：订阅相机 `Image`（`SensorDataQoS`）；发布 `/initialpose`；服务客户端 `patrol_interfaces/SpeechText`；动作客户端 `nav2_msgs/NavigateToPose`（`/navigate_to_pose` 硬编码）；自建 TF Buffer 用 `lookup_transform('map','base_footprint')` 判断定位就绪。
- 参数：`patrol_points_file=''`、`image_topic=/camera_sensor/image_raw`、`image_save_dir=~/bot/patrol_images`、`speech_service=/speech_text`、`enable_speech=True`、`max_retries=2`（强制 ≥1）、`set_initial_pose=False`、`initial_pose_x/y/yaw`、`localization_timeout=30.0`。
- **必须用自建 `SingleThreadedExecutor`**（成员变量强引用持有）：早期用 `nav2_simple_commander` 时它内部另起全局执行器，连续发目标会出现 goal/result 错位（第二个点乱跑或提前停车）。
- 流程：`load_points()` → 等 `/navigate_to_pose` 最多 60 s（超时抛 `RuntimeError`）→ 可选发布初始位姿（连发 5 次）→ 等定位（超时只告警）→ 播报“巡检任务开始，共 N 个巡检点” → 逐点最多 `max_retries` 次 `goto()`，失败间隔 2 s → 成功则「播报 → 拍照 → 停留 `wait_time`」→ 连续失败则播报“前往 X 失败，跳过”→ 结束播报“巡检任务结束”并打印统计。
- 拍照：`cv_bridge` → `bgr8` → `cv2.imwrite`，文件名 `f'{序号:03d}_{tag}_{datetime.now():%Y%m%d_%H%M%S}.jpg'`（**墙钟时间，不受 `use_sim_time` 影响**）；启动时扫描已有最大序号续编，不覆盖历史。无帧时只告警。
- 语音失败、无相机、定位静默都不会中断巡检。

**`record_points`**

- 三种录点入口：`/goal_pose`（RViz 2D Goal Pose，含 yaw）、`/clicked_point`（Publish Point，yaw 取参数）、服务 `/patrol/add_here`（TF 当前位姿）；`/patrol/undo` 撤销。
- 写文件：点名自动 `P{n}`，坐标 `round(...,2)`，`speech` 为 `已到达{name}，{suffix}`；`yaml.safe_dump(sort_keys=False)` 重写整个文件（**手写注释不保留**），固定两行 HEADER；首次覆盖非本工具生成的文件时自动备份 `*.yaml.bak`（仓库内已存在 `patrol_points.yaml.bak`）。
- 发布 `/patrol_points_markers`（`MarkerArray`，ARROW + TEXT，0.5 s 定时）。
- 注意：RViz 的「2D Goal Pose」会同时把目标发给 Nav2，机器人真的会开过去。

**`speech_text_server`**

- 参数：`service_name=/speech_text`、`engine=auto`、`language=auto`、`rate=160`、`wait=True`、`timeout=30.0`。
- 引擎探测 `espeak-ng > espeak > spd-say`；语言 `auto` → 含汉字用 `cmn` 否则 `en`；`zh` 系列映射为 `cmn`。
- `MultiThreadedExecutor` + `ReentrantCallbackGroup`；空文本/无后端/超时/非零返回码都返回 `success=false`，**从不向调用方抛异常**。`wait: true` 时调用是阻塞的（巡检节点给 20 s 超时）。

---

### 7.4 patrol_interfaces —— 平台契约

```
# srv/SpeechText.srv
string text        # 请求
---
bool success       # 响应
string message
```

纯 `ament_cmake` + `rosidl_generate_interfaces`；`package.xml` 声明 `build_depend rosidl_default_generators`、`exec_depend rosidl_default_runtime`、`member_of_group rosidl_interface_packages`。Python 侧 `from patrol_interfaces.srv import SpeechText`，命令行类型名 `patrol_interfaces/srv/SpeechText`。

---

### 7.5 fishbot_robot —— 机器人包（不含 launch）

**URDF 树**（`fishbot.urdf.xacro` 依次 include base / sensors / gazebo）

```
base_footprint ──fixed── base_link (xyz 0 0 0.09)
 ├ left_wheel_link   continuous, axis y, origin (0, +0.11, 0.0325-0.09)
 ├ right_wheel_link  continuous, axis y, origin (0, -0.11, ...)
 ├ caster_link       fixed 球, x = -0.09
 ├ front_caster_link fixed 球, x = +0.09
 ├ laser_link        fixed, z = 0.08（离地 ≈0.17 m）
 ├ imu_link          fixed
 └ camera_link       fixed (x 0.095) → camera_optical_frame (rpy -90° 0 -90°)
```

关键尺寸/质量：`base_radius 0.10 / base_height 0.06 / base_mass 1.0`；`wheel_radius 0.0325 / wheel_width 0.02 / wheel_y 0.11 → wheel_separation 0.22`；`caster_radius 0.02`；`caster_x -0.09`、`front_caster_x +0.09`。

设计细节（“为什么”）：重心后移 `origin_x=-0.045` 让支撑轮吃重；碰撞体比视觉略小；轮 joint `damping=0.02`（0.1 会吃掉扭矩）；支撑球用 **fixed + 零摩擦**（加 revolute 会让 `diff_drive` 的 odom twist 变 NaN）。

**Gazebo 插件与传感器**

| 传感器 | 参数 | 插件 → 话题 |
|---|---|---|
| 2D 激光 | `ray`、10 Hz、360 线、`-π~π`、0.12–8.0 m、`resolution 0.01`、噪声 σ0.01 | `libgazebo_ros_ray_sensor.so` → `/scan`（frame `laser_link`） |
| IMU | 100 Hz，角速度 σ0.001 / 线加速度 σ0.017 | `libgazebo_ros_imu_sensor.so` → `/imu`（frame `imu_link`） |
| 相机 | 30 Hz、`hFOV 1.047`、640×480、clip 0.02–8.0 | `libgazebo_ros_camera.so` → `/camera_sensor/image_raw`、`/camera_sensor/camera_info`（frame `camera_optical_frame`） |
| 深度相机 | `depth`、5 Hz、`hFOV 1.2`、320×240、clip 0.3–4.0 | `libgazebo_ros_camera.so` → `/depth_camera/points`（PointCloud2，x/y/z+rgb float32，frame `depth_camera_optical_frame`）、`/depth_camera/depth_image`、`/depth_camera/image_raw`；URDF 装在 RGB 相机正上方 3.5 cm |
| 差速驱动 | `max_wheel_torque 0.15`、`max_wheel_acceleration 5.0`、30 Hz | `libgazebo_ros_diff_drive.so`：`/cmd_vel` → `/odom` + `base_footprint` TF；**刻意不写 `odometry_source`** |

摩擦：`base_link mu1/mu2=0.05`、轮 `0.9/0.2`、支撑球 `0.0/0.0`（`kp/kd` 不可改，会 NaN）。

**`params/nav2_params.yaml` 关键参数**

- AMCL：`base_frame_id base_footprint`、差分模型、`1000/500` 粒子、`laser_max_range 8.0`、`max_beams 60`、`transform_tolerance 1.0`、`set_initial_pose: True` + `initial_pose (0,0,0)`（避免 `planner_server` 卡 inactive）。
- controller：`controller_frequency 5.0`、`failure_tolerance 1.0`、进度检查 0.25 m / 20 s、目标容差 `xy/yaw 0.15`、DWB `max_vel_x 0.26`、`max_vel_theta 1.0`、`acc_lim_x 2.5`、`sim_time 1.7`、7 个 critics。
- costmap：局部 `rolling 3×3 @0.05`、`robot_radius 0.14`（**不是默认 0.22**，否则 0.45 m 门洞会被膨胀成不可通行）、`inflation_radius 0.25 / cost_scaling 3.0`；全局 `track_unknown_space true`。
- `bt_navigator`：`bt_loop_duration 50`、`default_server_timeout 1000`（为 2–4 核 + Gazebo 抖动放宽）。
- `planner_server`：`NavFnPlanner`、`tolerance 0.5`——会被 `nav2.launch.py` 按 `planner:=` 覆盖。
- `velocity_smoother`：`max_accel [0.8, 0, 1.5]`——重心在轮轴后 1 cm，减速度 >1.4 m/s² 会前翻。

**其它资产**：`map/fishbot_map.yaml`（`resolution 0.05`、`origin [-2.61,-2.67,0]`、`mode trinary`）；`rviz/fishbot_display.rviz`（Fixed Frame `base_footprint`）；`rviz/fishbot_gazebo.rviz`（Fixed Frame `odom`）。

**`package.xml` 的 export**

```xml
<export>
  <build_type>ament_cmake</build_type>
  <patrol_robot_profile>config/robot_profile.yaml</patrol_robot_profile>
</export>
```

`CMakeLists.txt` 只 `install(DIRECTORY urdf rviz map params config)`，无 `launch/`。

---

### 7.6 Robot Profile 规范

平台按约定发现档案：包名以 `_robot` 结尾，且 `share/<pkg>/config/robot_profile.yaml` 存在 → `{去掉 _robot 的 id: 档案路径}`。平台不保存机器人清单，卸载包即消失。

当前 `fishbot` 档案字段（`schema: 1`）：

| 段 | 字段 | 说明 |
|---|---|---|
| 顶层 | `schema` / `id` / `label` / `package` / `description_package` | `schema` 必须为 1 |
| `bringup` | `gazebo` / `nav2` / `slam` | `"包名/launch文件"`，平台据此拉起子进程 |
| `world` | `{package, path}` | 场地属于平台资产 |
| `motion` | `command: /cmd_vel`、`reference_frame: base_footprint`、`holonomic: false`、`max_linear: 0.25`、`max_angular: 1.0`、`adapter: []` | 平台只关心这四件事 + 适配节点 |
| `interfaces` | `base_frame / map_frame / odom_frame / map / odom / scan / scan_frame / imu / camera / camera_info / depth_points / depth_frame / costmap / plan / amcl_pose / initial_pose / navigate_to_pose / speech_service` | 标准接口 → 实际话题名 / frame；`depth_points`/`depth_frame` 为 3D 建图可选接口，缺失时退回 `/scan` |
| `params` | `nav2: {package, path}`、`slam: {package, path}` | 只含调参，不含 frame/话题 |
| `factory_map` | `{package, path}` | 出厂地图 |
| `sim` | `model` / `model_path` / `spawn{x,y,z,yaw}` / `home{...}` | 真机档案可整段省略 |
| `tiers` | `required: [scan, odom, map_frame, navigate_to_pose]`、`optional: [imu, camera, depth_points, costmap, plan]` | **当前仅用于展示，未参与强制校验**，见 §12 |

**解析优先级**（`resolve_profile_path`）：显式 `robot_profile` 路径 → 环境变量 `PATROL_ROBOT_PROFILE`（`robot` 为空时）→ `discover_profiles()` 命中 → 猜包名 `<robot>_robot` → 环境变量兜底 → `sorted(profiles)[0]`（稳定排序，避免随机）。

**校验**（`RobotProfile.validate()`，返回错误列表而不抛异常）：

- 档案为空 / `schema != 1` / 缺 `id` 或 `package`；
- `package` 无法 `get_package_share_directory`（未安装或不可索引）；
- 缺 `base_frame` / `map_frame` / `navigate_to_pose` 任一；
- `motion.command` 为空、`holonomic is None`、`max_linear`/`max_angular` ≤ 0；
- `bringup.*` 填写时必须含 `/`；
- `params.nav2` / `params.slam` / `factory_map` / `world` 解析出的文件不存在。

测试：`patrol_console/test/test_profile.py` 覆盖三条——fishbot 档案完整链路（发现 → 加载 → 四个资源 `isfile` → `validate() == []`）、显式路径不存在（解析器返回空串、加载器抛 `ProfileError`）、空档案校验失败且 `motion_command()` 回退 `/cmd_vel`。

---

## 8. HTTP API

统一前缀 `/api/v1`；路径统一 `rstrip('/')`，带尾斜杠等价；`/api/*` 未匹配返回 404，其余落到静态资源。错误码约定：`FileNotFoundError → 404`、`ValueError/FileExistsError/IndexError/TypeError → 400`、其余 → 500；“代价地图服务不可用”与“未定位/无位姿”用 **409**。写操作成功返回 `{ok: true, message, ...}`，失败 `{ok: false, message}`。

### GET

| 路径 | 作用 |
|---|---|
| `/` | `index.html` |
| `/api/v1/status` | 全量状态 JSON |
| `/api/v1/events` | SSE 事件流（1 s 一帧全量 status） |
| `/api/v1/map` | 当前地图元数据 |
| `/api/v1/map/image` | 当前地图 PNG（`ETag`） |
| `/api/v1/costmap/image` | 代价地图透明叠加层 PNG |
| `/api/v1/maps` | 地图库列表 |
| `/api/v1/map3d` | 3D 点云摘要：`voxels/version/frames/source/alive/bounds/voxel/full/topic`（随 status 的 `robot.map3d` 每秒下发） |
| `/api/v1/map3d/cloud?max=120000` | 当前点云二进制（`application/octet-stream`，`X-Map-Version` 头，最多 `max` 点等距抽稀） |
| `/api/v1/map3d/library` | 3D 地图库列表（`name/points/size/mtime/time`） |
| `/api/v1/map3d/library/<name>/cloud` | 已保存 PLY 转回点云二进制（回放用） |
| `/api/v1/map3d/library/<name>/file` | 原样下载 `<name>.ply`（`Content-Disposition`） |
| `/api/v1/maps/<name>/image` | 任意地图灰度 PNG（编辑器加载用） |
| `/api/v1/routes` | 路线列表 |
| `/api/v1/routes/<name>` | 单条路线详情 |
| `/api/v1/patrol/status` | 巡检状态 |
| `/api/v1/monitor?log=<name>` | 进程 / 话题 / 节点 / 日志尾 160 行 / 系统负载 |
| `/api/v1/settings` | 版本、参数快照、目录、计数、规划器与失败策略选项 |
| `/api/v1/images?limit=60` | 照片列表 |
| `/api/v1/images/<name>` | 单张照片 JPEG（`max-age=3600`） |
| `/api/v1/camera/stream` | MJPEG 流（`multipart/x-mixed-replace; boundary=frame`） |

### POST

| 路径 | 请求体 | 作用 |
|---|---|---|
| `/api/v1/mode` | `{mode: mapping\|navigation\|stop}` | 启停建图/导航模式 |
| `/api/v1/simulation` | `{action: start\|stop, gui}` | 启停 Gazebo |
| `/api/v1/map/save` | `{name?}` | `map_saver_cli` 落盘并重载（缺省名 `map_%Y%m%d_%H%M%S`） |
| `/api/v1/map/live` | — | 拉一帧 `/map` 刷新实时预览（无数据 404） |
| `/api/v1/map3d/reset` | — | 清空当前累积的 3D 点云（已保存文件不受影响） |
| `/api/v1/map3d/save` | `{name?}` | 当前点云写 `~/bot/maps3d/<name>.ply`（重名 400，空点云 400，缺省名 `map3d_%Y%m%d_%H%M%S`） |
| `/api/v1/maps/load` | `{name}` | 载入地图并设为导航地图 |
| `/api/v1/maps/refresh` | — | 重新读取当前地图 yaml/pgm |
| `/api/v1/maps/save-as` | `{source, name, image: dataURL}` | 编辑器另存 |
| `/api/v1/goal` | `{x, y, yaw}` | 发送导航目标 |
| `/api/v1/localization` | `{x, y, yaw}` | 发布初始位姿 |
| `/api/v1/planner` | `{planner}` | 切换全局规划器（下次启动导航生效） |
| `/api/v1/costmap/clear` | — | 清全局 + 本地代价地图（服务不可用 409） |
| `/api/v1/patrol/start` | `{route}` | 开始巡检 |
| `/api/v1/patrol/stop` | — | 停止巡检 |
| `/api/v1/patrol/skip` | — | 跳过当前点 |
| `/api/v1/routes` | `{name, loop, wait_time, on_failure}` | 新建路线 |
| `/api/v1/routes/<name>/points` | `{use_current:true}` 或 `{x,y,yaw, speech?, point_name?}` | 添加点位（`use_current` 无位姿 409） |
| `/api/v1/voice` | `{text}` | 手动播报（15 s 超时） |
| `/api/v1/home` | `{action: reset\|restart_mapping}` | 回原点 / 重开建图 |
| `/api/v1/estop` | — | 停止巡检 + 导航急停 |
| `/api/v1/teleop` | `{linear, angular}` | 遥控（后端按档案限速夹紧后回显） |

### PATCH / DELETE

| 方法 | 路径 | 作用 |
|---|---|---|
| PATCH | `/api/v1/routes/<name>` | 更新 `loop` / `wait_time` / `on_failure` |
| PATCH | `/api/v1/routes/<name>/points/<index>` | 更新单点（index **从 1 开始**） |
| DELETE | `/api/v1/goal` | 取消目标（无目标 400） |
| DELETE | `/api/v1/maps/<name>` | 删除地图（同目录图片一并删） |
| DELETE | `/api/v1/map3d/library/<name>` | 删除 3D 地图（`.ply` 文件） |
| DELETE | `/api/v1/routes/<name>` | 删除路线（运行中/内置路线被拒） |
| DELETE | `/api/v1/routes/<name>/points/<index>` | 删除点位，返回整条路线 |
| DELETE | `/api/v1/images/<name>` | 删除照片 |

> 相比 `README.md` 的 API 摘要，此处补充了 `POST /maps/refresh`、`DELETE /images/<name>`、`GET /costmap/image` 三条路由，并说明 `/map` 与 `/map/image` 是两条独立路由（前者 JSON 元数据、后者 PNG）。

---

## 9. 数据与文件格式

### 9.1 地图（`~/bot/maps/<name>.yaml` + `<name>.pgm`）

```yaml
image: s1.pgm
mode: trinary
resolution: 0.03
origin: [-1.99, -1.98, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

- **没有索引文件**：地图库直接 `os.listdir(maps_dir)`，过滤 `.yaml/.yml` 与隐藏文件，逐条读 yaml + PIL 取宽高 + `stat` 取大小与 mtime，按 mtime **倒序**返回；`active` 通过路径与当前地图比较判定。
- **建图产物保存**（`Gateway.save_map`）：`subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',base, ...])`，最多 2 次尝试、每次 45 s；同名旧文件先 `os.replace` 成 `.bak<毫秒戳>`，成功才删备份、失败回滚。保存前若近 10 s 无 `/map` 会告警。
- **编辑另存**（`ConsoleApp.save_map_copy`）：目标名只保留 `isalnum()` 与 `-_`，同名报错；把浏览器 PNG 量化成 ROS 三档（`<102→0` 占用、`102~229→205` 未知、`≥230→254` 自由）——这一步是必需的，否则抗锯齿灰阶会被 `map_server` 判成中间态；手写二进制 P5 头写 pgm，yaml 沿用源图的 `resolution/origin/thresholds`（坐标不漂移），首行加注释 `# 由 <源文件> 编辑另存`。
- **坐标换算**：`px = (x - origin_x) / resolution`，`py = height - (y - origin_y) / resolution`；反向 `x = origin_x + px*res`，`y = origin_y + (height - py)*res`。前后端必须一致（`map_utils.py` 与 `map-canvas.js`）。
- 实时地图来自 `/map`，`yaml_path` 打 `<live:/map>` 前缀；3 s 无新帧视为 SLAM 已停。
- **注意**：当前地图文件不含 `robot`/`world` 归属字段（ADR-0006 尚未落地，见 §12）。

### 9.2 路线（`~/bot/routes/<name>.yaml`）

```yaml
# 巡检路线配置（patrol_console 写入）
# 坐标系 map，单位：米 / 弧度
loop: false          # 是否循环
wait_time: 2.0       # 每点停留秒数（可单点覆盖）
on_failure: stop     # stop | skip，默认 stop
patrol_points:
- name: P1
  x: 3.16
  y: 2.05
  yaw: 2.95
  speech: 已到达P1，巡检正常
```

- 与 `patrol_missions/config/patrol_points.yaml` **完全兼容**；后端所有点位 index **从 1 开始**。
- 写入采用「临时文件 + `os.replace`」原子替换，整个读-改-写在 `RouteStore._lock` 内完成；未知顶层键原样保留（向前兼容），`on_failure` 非法值静默回落到 `stop`。
- 路线名白名单：字母/数字/下划线/短横线/汉字，不以 `.` 开头。
- **内置路线**：`patrol_missions/config/patrol_points.yaml` 在列表中标记 `builtin: true`，禁删；首次修改时写时复制到 `routes/`，不污染安装目录。

### 9.2b 3D 地图（`~/bot/maps3d/<name>.ply`）与 P3DM 实时流

- 磁盘：标准 **二进制小端 PLY**（`element vertex N`，`float x/y/z` + `uchar red/green/blue`），`comment` 里带 `robot` / `world` / `source` / `raw_points` / `removed_outliers` / `mesh` / `saved`。CloudCompare、MeshLab、RViz 均可直接打开。保存走 `<path>.tmp` + `os.replace` 原子落盘。
- 3D LIO：`patrol_console/src/lidar3d_lio_node.cpp`（C++/PCL）订阅 3D LiDAR + IMU，IMU 旋转/加速度传播 + `pcl::GeneralizedIterativeClosestPoint` 配准局部体素子图，发布 `/lidar3d/odom`、`/lidar3d/map`，由 `process_manager.start_aux('lidar3d_lio')` 随映射模式启停；`CloudMapper.ingest_external()` 接管体素显示，不回混深度点。
- 3D 后处理（`patrol_console/pointcloud_mesh.py`）：统计离群点过滤（KD-tree kNN）→ 体素降采样/法线估计（朝最近传感器位姿）→ surfel TSDF splatting（默认 0.05 m、截断 0.12 m）→ VTK Marching Cubes + 轻量平滑；输出 `maps3d/<name>.ply`、`maps3d/meshes/<name>.ply/.obj`、`maps3d/tsdf/<name>.npz`，并暴露 `GET /api/v1/map3d/meshes`、`POST /api/v1/map3d/reconstruct`。
- 实时流（`/api/v1/map3d/cloud`）：`magic "P3DM"`(4) + `version(B) flags(B) reserved(H) count(I) voxel(f)` = 16 字节头，随后 `count × 3 float32` 坐标与（`flags & 1` 时）`count × 3 uint8` 颜色。头字段为小端。
- 建图核心（`patrol_console/mapping3d.py`）：
  - `decode_cloud()` 直接按 `fields` 的 `offset/datatype` 从 `PointCloud2` 取列，`rgb/rgba` 按位重解释为 uint32 再拆通道（避免 float32 的 NaN 位模式被数值转换破坏），也支持 `r/g/b` 或 `red/green/blue` 独立通道；
  - `CloudMapper` 把点用 `map ← header.frame_id` TF 变换到 `map`，过滤 `0.15 m < 距离 < max_range`、`-0.3 < z < 2.5`，每帧抽稀到 ≤ 2 万点后入图；**深度点云与 `/scan` 各自节流**（`min_interval`），且深度点云到达后 2 s 内屏蔽激光兜底——共用节流窗会被 10 Hz 激光把 5 Hz 深度点云永久饿死；
  - `VoxelMap`：体素边长默认 0.03 m，键为三轴各 21 位打包的 int64（偏移 `2^20` 支持负坐标），同一体素合并并累加颜色和，最终颜色 = 所有观测均值；体素数上限 `max_voxels`（默认 40 万），满了之后 `full: true` 不再新增但仍更新已有体素颜色；快照结果按 `version` 缓存；`ingest_external()` 可切换到 3D LIO 地图。

### 9.3 照片（`~/bot/patrol_images/`）

命名 `f'{序号:03d}_{tag}_{%Y%m%d_%H%M%S}.jpg'`，例如 `001_P1_20261201_153000.jpg`。序号在巡检启动时扫描目录 `^(\d+)_` 取最大值续编，跨任务/跨进程不覆盖历史（当前仓库已有 172 张）。

### 9.4 日志（`~/bot/logs/`）

`simulation.log` / `mapping.log` / `navigation.log` / `console.log`。`process_manager` 以**追加**模式写入，每次启动先写一行 `===== YYYY-mm-dd HH:MM:SS 启动 <name> =====`，`stdout` 与 `stderr` 合并重定向。前端通过 `GET /api/v1/monitor?log=<name>` 读取尾部（`readlines()[-N:]`，整文件读入内存，大日志有内存尖峰）。

---

## 10. 配置参考

### 10.1 `patrol_console/config/console_params.yaml`（节点 `console_gateway`）

机器人相关项**留空 = 取档案，填值 = 覆盖档案**（便于临时调试）。

| 分组 | 键 | 默认 | 说明 |
|---|---|---|---|
| 通用 | `use_sim_time` | `true` | |
| HTTP | `host` / `port` / `web_dir` | `0.0.0.0` / `8080` / `''` | `web_dir` 空则用 share 下的 `web` |
| 档案 | `robot` / `robot_profile` | `fishbot` / `''` | `robot_profile` 可写绝对路径 |
| 接口映射 | `base_frame` `map_frame` `image_topic` `imu_topic` `map_topic` `costmap_topic` `plan_topic` `speech_service` `cmd_vel_topic` `navigate_action` `initial_pose_topic` `amcl_pose_topic` `scan_topic` `depth_points_topic` `depth_frame` `scan_frame` | 全空 | 空则取 `interfaces.*` |
| 3D 建图 | `map3d_voxel` / `map3d_max_range` / `map3d_min_interval` / `map3d_max_voxels` / `map3d_min_z` / `map3d_max_z` | `0.03` / `3.0` / `0.3` / `400000` / `0.08` / `2.5` | 体素边长(m) / 最远距离(m) / 入图最小间隔(s) / 体素上限 / 有效障碍物高度带(map 坐标系 z，单位 m，滤掉地面与超高杂点) |
| 行为 | `enable_speech` / `max_retries` / `nav_timeout` / `stall_timeout` / `planner` | `true` / `2` / `180.0` / `25.0` / `navfn` | `max_retries` 含首次尝试 |
| 限速 | `speed_limit_enabled` / `outdoor_speed_ratio` / `indoor_margin` | `true` / `0.6` / `1.6` | 室内 margin 之外按比例降速 |
| 目录 | `data_root` / `routes_dir` / `images_dir` / `map_save_dir` / `maps3d_dir` / `launch_log_dir` | `~/bot` / 空 / 空 / 空 / 空 / 空 | 其余目录由 `data_root` 派生（`maps3d_dir` → `~/bot/maps3d`） |
| 资产 | `map_yaml` `nav2_params_file` `slam_params_file` `world` `builtin_points_file` `description_package` `gazebo_launch` `nav2_launch` `slam_launch` | 全空 | 空则取档案 |
| 复位 | `sim_model` / `home_x` / `home_y` / `home_z` / `home_yaw` | 空 / 0 / 0 / 0.005 / 0 | `sim_model` 空则取 `sim.model` |

### 10.2 其它参数文件

| 文件 | 关键内容 |
|---|---|
| `patrol_bringup/config/slam_params.yaml` | `CeresSolver`、分辨率 0.03 m、`max_laser_range 8.0`、`map_update_interval 0.5`；仿真关闭 scan matching/回环（里程计无漂移），真机用档案 `params.slam` 覆盖 |
| `fishbot_robot/params/nav2_params.yaml` | 见 §7.5 |
| `patrol_missions/config/patrol_params.yaml` | `patrol_node` 与 `speech_text_server` 两段参数，见 §7.3 |
| `fishbot_robot/config/robot_profile.yaml` | 见 §7.6 |

参数文件可被档案的 `params.nav2` / `params.slam` 指向别的路径。

### 10.3 ROS 接口一览

| 类型 | 名称 | 说明 |
|---|---|---|
| 话题 | `/cmd_vel` | `geometry_msgs/Twist` 速度指令 |
| 话题 | `/scan` · `/imu` · `/camera_sensor/image_raw` · `/camera_sensor/camera_info` | 传感器 |
| 话题 | `/odom` · `/map` · `/amcl_pose` · `/plan` · `/global_costmap/costmap` | 里程计 / 栅格图 / AMCL 位姿 / 全局路径 / 代价地图 |
| 话题 | `/initialpose` · `/goal_pose` · `/clicked_point` | 初始位姿（控制台与巡检节点都会发）/ 录点入口 |
| 话题 | `/patrol_points_markers` | 录点可视化 |
| 动作 | `/navigate_to_pose` | `nav2_msgs/NavigateToPose` |
| 服务 | `/speech_text` | `patrol_interfaces/SpeechText` |
| 服务 | `/patrol/add_here` · `/patrol/undo` | `std_srvs/Trigger` |
| 服务 | `/global_costmap/clear_entirely_global_costmap` 等 | 代价地图清理 |

---

## 11. 关键实现要点

### 11.1 模式切换（建图 / 导航）

`POST /mode` → `ConsoleApp.start_mode`（mapping 时先 `reset_live_map()`）→ `Gateway.start_mode` → `ProcessManager.start_mode`：

1. 校验 mode ∈ {`mapping`, `navigation`}；同模式且进程存活 → 幂等返回“已在运行”。
2. 先 `stop_mode()`（切换不复用进程）——停止前先 `stop_motion(0.2)` 零速刹车，防止 Nav2 被杀后底盘保持最后速度。
3. 清残留：mapping → `pkill [a]sync_slam_toolbox_node` + 清 `slam.launch.py`；navigation → 清 `nav2.launch.py`。残留识别要求命令行含 `robot:=<id>`，并排除自身 PID 与当前 proc。
4. `_spawn`：`ros2 launch <pkg> <file> robot:=<id> [extra...]`，`preexec_fn=os.setsid`，输出追加到 `logs/<name>.log`。
5. 停止用 `os.killpg(SIGINT)` → 等 15 s → 超时 `SIGKILL` 进程组。

参数装配：mapping 传 `slam_params_file:=档案 params.slam`；navigation 传 `use_rviz:=false`、`planner:=`、`map:=<当前导航图>`、`params_file:=档案 params.nav2`；仿真未跑时告警“可能拿不到 `/scan` 与 TF”。

PID 不落盘：控制台重启后靠 `pgrep -af` 重新发现；启动时只 `warn_stale()` 告警，真正清杀发生在下一次启动同类模式。

**缓存失效点**：`start_mode` / `stop_mode` / `stop_simulation` / `restart_mapping` 各处都要 `clear_map_cache()`，漏掉就会“页面还显示上一局的图”。`stop_simulation` 会顺带停止建图模式（机器人没了，继续建图只会把旧图当新图）。

### 11.2 巡检状态机（`PatrolRunner`）

状态字段：`running / route / index / total / cycle / current / message / started_at / finished_at / point_started_at / images[] / last_result / speech_error`，`status()` 派生 `elapsed`、`point_elapsed`。

```
出发前：wait_for_localization(3 s)
        ├─ 未定位 → blocked，message="任务未启动：…"，直接返回
        ├─ 位姿出界 → 判"定位跑飞"
        └─ 定位静默但位姿可用 → set_initial_pose(tight=True) 对齐后放行
播报"巡检任务开始，共 N 个巡检点"
while not stop:
  for 每个点（index 从 1）:
    重试 max_retries 次：
      attempt>1 先 clear_costmaps()
      navigate_and_wait(...) → 判定码
    成功 → 播报 → 拍照 → 停留 wait_time
    跳过 → last_result='skipped'，继续下一点（不结束任务）
    失败耗尽 → on_failure: stop(break) | skip(continue)
finally: 停止时零速 0.3 s；消息优先级 已停止 > 未启动 > 异常 > 点位失败 > 完成
```

`navigate_and_wait` 判定码：

| 返回 | 触发条件 |
|---|---|
| `succeeded` | 到达 |
| `not_reached` | Nav2 报成功但实测离目标 >0.6 m（防定位坏掉却判成功） |
| `timeout` | 超过 `nav_timeout`（最小 10 s），或目标 10 s 内未被 accept |
| `stalled` | 启动 10 s 后，剩余距离连续 `stall_timeout` 变化 <0.1 m |
| `canceled` | `stop_event`/`skip_event` 置位或用户取消 |
| `rejected` | Nav2 未就绪 / 目标被拒 |
| `aborted` / `unknown` | Nav2 主动放弃 / 未知 |

超时与卡死都会先 `cancel_goal()` 并等 8 s 取消完成再返回。`stop()` 会立即 `abort_navigation()` 置 event，使等待线程秒级唤醒（否则要等满 8 s）。

语音失败只写 `speech_error` 与 warn，**绝不中断巡检**。

### 11.3 导航客户端细节

- 目标时间戳**故意留 0**：Nav2 收到目标后要排队几秒，写发送时刻会让它查 TF 时那一帧已被淘汰。
- 过期结果隔离：`future is not self._goal_future` / `goal_handle is not self._goal_handle`。
- “取消在途”补偿：目标还在发送中就被取消时打 `_cancel_pending`，accept 后补一次 cancel。
- 分区限速按 `nav2_msgs` 版本用 `hasattr(msg,'speed_limit')` 分支；`velocity_smoother 1.1.20` 不支持该消息，失败即永久关闭该功能。

### 11.4 媒体与渲染

- 相机回调按 10 Hz 节流 JPEG 编码；`latest_jpeg()` 返回同一对象，MJPEG 靠身份比较判断是否有新帧。
- `/plan` 下采样到 ≤300 点并补末端点；超过 10 s 无更新即置空，避免残留旧路径误导。
- 代价地图重采样到静态地图像素网格：`255`（未知）不涂色，膨胀层透明度按 `cost/98` 渐变，缓存键 `(seq, w, h, resolution)`。
- SSE 固定 1 s 推送全量 status（无增量、无心跳注释）；MJPEG 在无新帧时用 `select + MSG_PEEK` 探测客户端断开，防止线程滞留。

### 11.5 复位与重开建图

- `reset_tf_buffer()`：手工销毁 `tf_sub`/`tf_static_sub` 后重建 Buffer/Listener——`/reset_world` 把仿真时间拨回 0，旧 TF 会变成“未来数据”被拒收。
- `reset_to_home()`：连发两次 `set_initial_pose(tight=True)`，间隔 0.6 s（AMCL 用“当时的 odom”换算 map→odom，需等 odom 刷新后补发）。
- `restart_mapping()`：停 SLAM → 复位 → 清缓存 → 重开建图，整段在 `_proc_lock` 内。

### 11.6 安全与健壮性

- 单线程执行器下所有回调自行吞异常（`media._image_cb`、`_speed_limit_cb`、`_spin_forever` 三层防御）——回调抛异常会直接杀掉 spinner，表现为“页面正常但点开始巡检提示任务未启动”。
- 所有用户输入文件名做穿越防护（`basename` + 非 `.` 开头 + 后缀白名单 / `normpath` + 拒 `..`）。
- 遥控：前端 150 ms 重发 + 失焦必停，后端再按 `max_linear`/`max_angular` 夹紧。
- 无鉴权、无 HTTPS，默认 HTTP/1.0 + `ThreadingHTTPServer`；SSE 与 MJPEG 各占一个连接线程。

---

## 12. 已知限制与待落地项

以下为当前代码与 ADR 目标之间的差距，改代码前必须知道：

1. **`tiers` 未强制**：`profile.py` 里 `OPTIONAL_INTERFACES` 已定义但从未使用，`validate()` 不读 `tiers`，`tiers` 只出现在 `summary()` 给前端展示。也就是说“必需项缺失禁止建图/导航”目前只是声明，未生效。
2. **Session / 机器人 × 场地（ADR-0007、0009）未实现**：代码库中无 `session`、`active_robot` 等概念，控制台固定读一份档案（`robot: fishbot`），也没有机器人选择器。
3. **地图与路线归属（ADR-0006）仅部分落地**：新保存的 `maps/*.yaml` 已写入 `robot`/`world` 字段（3D PLY 注释也带 `robot`/`world`），但加载与启动时尚未校验归属；路线里仍无 `map` 标识。**旧点位与地图必须同源**——仓库自带巡检点（P1 x≈3.1 等）落在出厂地图坐标系，用 `fishbot_world.world` 重新建图后这些点位会失效。
4. **`robot.launch.py` 的档案点号 key 失效**：该文件用 `dict.get()` 而非点号路径解析，`'sim.model_path'`、`'params.nav2'`、`'params.slam'`、`'interfaces.camera'`、`'interfaces.speech_service'` 恒为 `None`，只有顶层 `'world'`、`'factory_map'` 生效。fishbot 因默认值与档案恰好一致而看不出来，换机器人会踩坑。对照 `profile.py` 的 `get('a.b')` 才实现了点号解析。
5. **单机假设**：全仓无 `namespace=`、`tf_prefix`、`frame_prefix`（`slam.launch.py` 声明了 `robot` 参数但未使用）；`nav2.launch.py` 把临时参数写到固定 `/tmp/nav2_<planner>.yaml`，并发实例会互相覆盖。多机器人并行需要重写而非扩展。
6. **frame 不一致**：`amcl.base_frame_id = base_footprint`，而 `bt_navigator` / `controller_server` / 两个 costmap / `behavior_server` 用 `base_link`；巡检节点与录点默认 `base_footprint`。
7. **分辨率不一致**：`slam_params.yaml` 建图 0.03 m/px，出厂地图 0.05 m/px；雷达量程需三方对齐（xacro 0.12–8.0 ↔ slam 0.15–8.0 ↔ AMCL 0.15–8.0）。
8. **真机 `use_sim_time`**：`world:=none` 只是不 include gazebo（连 `robot_state_publisher`、`spawn_entity` 都不会起），`use_sim_time` 默认仍为 `true`，必须显式 `use_sim_time:=false`，且 `nav2_params.yaml` 里各节点的 `use_sim_time: True` 也要一并改——`nav2.launch.py` 只重写 `planner_server` 段。
9. **配置生效位置**：`patrol.launch.py` 默认读 **install 目录副本**；改源码 `patrol_points.yaml` 需重编译，或显式 `points_file:=$HOME/bot/ws/src/patrol_missions/config/patrol_points.yaml`。`gazebo.launch.py` 与 `display_robot.launch.py` 的 `use_sim_time` 是硬编码，不受参数控制；`gazebo.launch.py` 也没有使用档案 `sim.spawn` 的 x/y/yaw。
10. **日志读取内存**：`monitor` 用 `readlines()[-N:]`，日志很大时有内存尖峰。
11. **前端限制**：无构建链（不能 TS / tree-shaking，每页十余个模块请求，模板运行时编译）；`:key="state.page"` 使页面切走即销毁，局部状态丢失，跨页共享只能放 `state`；主题配色在 CSS 与 canvas JS 中双份定义。3D 点云视图要求浏览器支持 WebGL2，不支持时页面给出提示。
13. **3D 建图边界**：已提供 3D LiDAR + 6DoF IMU 的 GICP/LIO 松耦合里程计与 TSDF/网格后处理；但当前尚无回环闭合/全局位姿图（长距离会累积漂移），`map3d` 与 2D `map` 不做融合/绑定校验，`map3d` 仍是独立坐标系；TSDF 是离线/保存时批量重建（默认 0.05 m 体素），未做实时增量网格；真机 Unitree 4D LiDAR 的驱动与内外参标定需要按实际机器人档案替换仿真 12 线传感器配置。Web 端单次最多下发 12 万点；Go2 等新机型按档案声明 `interfaces.{depth_points,lidar3d,imu}`/对应 frame 即可接入。
12. **语音**：需系统装有 `espeak-ng`/`espeak`/`spd-say` 之一，缺失时服务只打印文本并返回失败；`wait: true` 下服务调用是阻塞的。

---

## 13. ADR 索引

| 编号 | 决策 |
|---|---|
| 0001 | 机器人资产以 ROS 包（Robot Bundle）交付，不做裸 zip 上传 |
| 0002 | 启动编排归平台，机器人包不提供 launch；档案保留声明式挂载逃生口 |
| 0003 | 平台 4 包 + `robots/` 资产目录，数据根改为 `~/bot` |
| 0004 | 档案只声明 Motion Interface，不声明底盘类型 |
| 0005 | frame 与话题由档案映射表统一，参数文件只留调参 |
| 0006 | 地图与路线硬绑定机器人/场地，归属不匹配直接拒绝（**未落地**） |
| 0007 | 任一时刻只有一台当前机器人，切换是强一致编排（**未落地**） |
| 0008 | 演示版冻结，多机器人探索在独立 worktree 进行（历史决策，重构已完成） |
| 0009 | Session = 机器人 × 场地，二者一次选定（**未落地**） |

---

## 14. 故障排查

| 现象 | 排查 |
|---|---|
| 网页打不开 | `console_server` 是否启动；8080 是否被占用；远端访问需 `host: 0.0.0.0` 并放行防火墙 |
| 地图不更新 | `slam_toolbox` 未启动时 `/map` 无发布：先在「建图」页点「开始建图」，或命令行起 `slam.launch.py` |
| 导航提示未定位 | AMCL 需要初始位姿：在「导航」页拖拽设一次，或让巡检节点 `set_initial_pose:=true` 自行发布 |
| 巡检提示“任务未启动” | 多为 3 s 内拿不到 AMCL 位姿（定位静默/地图与点位不同源）；查看 `logs/` 与 `monitor` 日志 |
| 没有声音 | 未装 `espeak-ng`/`espeak`/`spd-say`，语音自动降级，巡检与拍照不受影响 |
| 改了前端没生效 | 用 `--symlink-install` 编译 + 浏览器强刷（Ctrl+F5） |
| 保存地图失败 | 近 10 s 内是否有 `/map`；目标名是否已存在；看 `logs/mapping.log` |
| 机器人“撞一下回原点” | world `max_step_size` 被改大导致接触求解发散（应保持 0.002） |
| Gazebo 启动即崩 | Wayland 下 Qt 主题问题，launch 已设 `XDG_CURRENT_DESKTOP=QT`；检查是否装的是 Gazebo Classic 11 而非 Ignition |

---

## 15. 许可

Apache-2.0，全文见 `ws/src/robots/fishbot/fishbot_robot/LICENSE`。
