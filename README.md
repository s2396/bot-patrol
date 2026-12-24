# fishbot 巡检机器人

基于 **ROS 2 Humble + Gazebo Classic 11 + Nav2** 的两轮差速巡检机器人仿真系统，配套一套开箱可用的 **Vue 3 Web 控制台**：在浏览器里就能完成建图、存图、定位导航、路线编排、自动巡检、现场拍照留档与运行监控，无需打开 RViz 或敲任何 `ros2` 命令。

## 功能特性

| 模块 | 能力 |
|---|---|
| 建图 | 一键启动仿真 + `slam_toolbox` 在线异步建图，网页实时看地图生长，随时存图 |
| 3D 建图 | Go2 带 12 线 3D LiDAR + 6DoF IMU，GICP/LIO 松耦合里程计独立建 3D 图；输出自动做统计离群点过滤、TSDF 融合与 Marching Cubes 网格重建（PLY/OBJ/NPZ），无 3D LiDAR 时兼容深度相机/2D 激光体素图；WebGL 实时预览 |
| 地图库 | 浏览 / 预览 / 加载 / 删除地图，内置栅格笔刷编辑器（擦除、补墙）可改完另存 |
| 导航 | 地图上点选目标点、拖拽设初始位姿、切换全局规划器、清代价地图、一键回原点 |
| 巡检 | 可视化编排多条巡检路线，支持循环、单点停留、失败策略；执行中显示进度，可跳过当前点 |
| 留档 | 每到一个巡检点自动拍照 + 语音播报，照片按 `序号_点位_时间戳` 归档 |
| 监控 | 进程状态、节点 / 话题列表、launch 日志尾部、CPU / 内存负载 |
| 其他 | 摄像头 MJPEG 实时预览、键盘遥控、急停、深浅色主题 |

## 系统架构

> 2026-12 重构：已按 `docs/adr/0001~0009` 重排为 **4+1** 结构
> （`patrol_console` / `patrol_bringup` / `patrol_missions` / `patrol_interfaces`
> \+ `robots/<id>/<id>_robot`）。启动统一走 `robot.launch.py`，
> 机器人接口由 **Robot Profile** 声明，平台不再硬编码话题名。

```
┌────────────────────────────────────────────────────────────────┐
│        浏览器：Vue 3 单页控制台  http://<host>:8080              │
│   建图 │ 3D 建图 │ 地图库 │ 导航 │ 巡检 │ 巡检图像 │ 监控 │ 设置│
└───────────────────────────┬────────────────────────────────────┘
                            │  HTTP REST / SSE 事件流 / MJPEG
┌───────────────────────────▼────────────────────────────────────┐
│ patrol_console（平台）                                            │
│   http_api ── REST/静态资源      console_app ── 用例聚合          │
│   gateway  ── ROS 门面            runner/store/map_utils         │
│   media / navigation / speech / process_manager ── 单一职责模块   │
│   profile  ── Robot Profile 发现、加载、校验                      │
└───────────────────────────┬────────────────────────────────────┘
                            │  rclpy
┌───────────────────────────▼────────────────────────────────────┐
│ patrol_bringup（平台启动编排）                                     │
│   robot.launch.py robot:=<id> world:=<name> slam/nav/missions     │
│   gazebo / nav2 / slam / patrol / patrol_console / record_points  │
│   world/ 场地文件      config/slam_params.yaml                   │
└───────────────────────────┬────────────────────────────────────┘
                            │
┌───────────────────────────▼────────────────────────────────────┐
│ patrol_missions（平台能力）      patrol_interfaces（平台契约）       │
│   patrol_node / record_points / speech_text_server                │
└───────────────────────────┬────────────────────────────────────┘
                            │
┌───────────────────────────▼────────────────────────────────────┐
│ robots/fishbot/fishbot_robot（机器人包，不含 launch）              │
│   URDF/Xacro · rviz · 出厂地图 · nav2_params                     │
│   config/robot_profile.yaml  ← 平台按 <id>_robot + profile 发现    │
└────────────────────────────────────────────────────────────────┘
```

## 目录结构

```
bot/
├── ws/                            ROS 2 工作空间
│   └── src/
│       ├── patrol_console/        平台：HTTP API + Vue 3 前端 + ROS 门面 + Profile
│       │   ├── patrol_console/    gateway / media / navigation / speech /
│       │   │                      process_manager / profile / runner / store
│       │   ├── config/            console_params.yaml
│       │   ├── test/              Profile 回归测试
│       │   └── web/               前端（零构建）
│       ├── patrol_bringup/        平台：唯一启动编排
│       │   ├── launch/            robot.launch.py + gazebo/nav2/slam/patrol/...
│       │   ├── world/             fishbot_world.world（4×4 m 房间）
│       │   └── config/            slam_params.yaml
│       ├── patrol_missions/       平台：巡检节点、录点、语音播报
│       ├── patrol_interfaces/     平台契约：SpeechText.srv 等
│       └── robots/
│           └── fishbot/
│               └── fishbot_robot/ 机器人包：URDF/Xacro、rviz、出厂地图、
│                                 nav2_params、config/robot_profile.yaml
├── maps/                          运行时地图库（yaml + pgm）
├── maps3d/                        运行时 3D 地图库（PLY 点云）
├── routes/                        运行时巡检路线
├── patrol_images/                 巡检现场照片
└── logs/                          各 launch 的运行日志
```

## 环境要求

- Ubuntu 22.04 + **ROS 2 Humble**
- Gazebo Classic **11**（`gazebo_ros` 包，非 Ignition/Gazebo Sim）
- Python 3.10、Vue 3 前端已随仓库提供（`web/vendor/vue.global.prod.js`，**不需要 npm**）

安装依赖（在已 `source /opt/ros/humble/setup.bash` 的终端中）：

```bash
sudo apt update
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-cv-bridge \
  ros-humble-xacro \
  ros-humble-joint-state-publisher-gui \
  ros-humble-pcl-conversions libpcl-dev python3-vtk9 \
  python3-opencv python3-pil python3-numpy python3-yaml

# 语音播报可选（缺省时语音功能自动降级，不影响巡检与拍照）
sudo apt install -y espeak-ng
```

> 也推荐执行一次 `rosdep install --from-paths src --ignore-src -r -y`（在 `ws` 下）自动补齐。

## 安装与编译

> 地图、路线、照片、日志默认在 `~/bot/...`，**建议直接把仓库克隆到 `~/bot`**；克隆到别处只需改 `ws/src/patrol_console/config/console_params.yaml` 里的 `data_root`（或单独设 `routes_dir` 等）。

```bash
git clone git@github.com:s2396/bot-patrol.git ~/bot
cd ~/bot/ws
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` 让 `patrol_console/web` 以软链安装，改前端刷新浏览器即生效，无需重新编译。

## 快速开始（Web 控制台）

```bash
source /opt/ros/humble/setup.bash
source ~/bot/ws/install/setup.bash
ros2 launch patrol_bringup patrol_console.launch.py
```

浏览器打开 **http://localhost:8080**，然后按四步走完整个流程：

1. **建图** → 点「启动仿真」，机器人出现在 Gazebo 的 4×4 房间中；再点「开始建图」（`slam_toolbox` 启动），可点「自动探索建图」让机器人按 `/map` 前沿自动走遍所有可达房间（也可继续用页面/键盘遥控补扫），右侧地图实时生长。
   - 自动探索：`POST /api/v1/mapping/explore` `{"action":"start"|"stop"}`，状态见 `GET /api/v1/mapping/explore` 或 `status.explore`；没有可达前沿后自动结束。
   - 建图质量：`GET /api/v1/map/quality` 查看当前实时/已加载地图的已知率、自由连通率、噪点率、前沿数与综合分，保存接口也会返回 `quality`。
   - 3D LiDAR + 6DoF IMU：开始建图会伴随启动 `lidar3d_lio_node`（`patrol_console/launch/lidar3d_lio.launch.py`），GICP 配准局部子图 + IMU 旋转/加速度预测，输出 `/lidar3d/odom` 与 `/lidar3d/map`，`status.lio` 可查；3D 视图自动切到 3D LiDAR LIO 点云，没有 3D LiDAR 时退回深度相机。
   - 3D 输出：保存 3D 地图时自动做统计离群点过滤（SOR）→ 法线估计 → TSDF 体素融合 → VTK Marching Cubes，生成清洗后 `<name>.ply`、网格 `maps3d/meshes/<name>.{ply,obj}`、体数据 `maps3d/tsdf/<name>.npz`；`POST /api/v1/map3d/reconstruct` 可对当前点云即时重建，`GET /api/v1/map3d/meshes` 列出结果。
   - 想看三维效果就进「3D 建图」页：点云按位姿实时铺开，可切「真彩 / 高程」着色，右上角可保存，并在「3D 地图库」里回放或下载。
2. **保存地图** → 建完点「保存地图」生成 `~/bot/maps/<名字>.{yaml,pgm}`；到「地图库」点该图「加载」，它同时成为 Nav2 的导航地图。
3. **导航** → 在「导航」页拖拽设定初始位姿（或用 AMCL 位姿），再设目标点试跑；可切换 `navfn / navfn_astar / smac / theta` 规划器。
4. **巡检** → 在「巡检」页新建路线，逐个点「记录当前位姿」添加巡检点（可写每个点的播报文本），设置循环 / 停留时间 / 失败策略后「开始巡检」。巡检过程中每到一个点自动播报并拍照，「巡检图像」页可查看归档结果。

远端访问：`host` 默认 `0.0.0.0`，局域网内用 `http://<机器IP>:8080` 打开即可；仅本机使用可将 `port`/`host` 通过 launch 参数或 `console_params.yaml` 收紧到 `127.0.0.1`。

## 命令行方式（不使用 Web 控制台）

```bash
# 一条命令：仿真 + 建图
ros2 launch patrol_bringup robot.launch.py slam:=true

# 一条命令：仿真 + 导航
ros2 launch patrol_bringup robot.launch.py nav:=true

# 一条命令：仿真 + 导航 + 巡检
ros2 launch patrol_bringup robot.launch.py nav:=true missions:=true

# 真机：world:=none 跳过 Gazebo，机器人 id 换成对应包
ros2 launch patrol_bringup robot.launch.py world:=none robot:=go2 nav:=true

# 也可单独启动各段（调试用）
ros2 launch patrol_bringup gazebo.launch.py
ros2 launch patrol_bringup slam.launch.py
ros2 launch patrol_bringup nav2.launch.py
ros2 launch patrol_bringup patrol.launch.py
```

`robot.launch.py` 的全部参数：`ros2 launch patrol_bringup robot.launch.py --show-args`。

保存地图：

```bash
ros2 run nav2_map_server map_saver_cli -f ~/bot/maps/my_map
```

只要机器人模型、不需要仿真时：

```bash
ros2 launch patrol_bringup display_robot.launch.py
```

## 包说明

### fishbot_robot — 机器人包（URDF/参数/地图，不含 launch）

- **底盘**：圆柱 `r=0.10 m / h=0.06 m`、`mass=1.0 kg`；两驱动轮 `r=0.0325 m`、轮距 `0.22 m`，前后各一零摩擦支撑球，**两轮差速**
- **传感器**：
  - 2D 激光 `ray`：360 线、`10 Hz`、量程 `0.12–8.0 m` → `/scan`
  - IMU：`100 Hz` → `/imu`
  - 相机：`640×480 @30 Hz`，水平 FOV ≈60° → `/camera_sensor/image_raw`、`/camera_sensor/camera_info`
- **Gazebo 插件**：`gazebo_ros_diff_drive`（`/cmd_vel` → `odom`、`base_footprint` TF）、`gazebo_ros_ray_sensor`、`gazebo_ros_imu_sensor`、`gazebo_ros_camera`
- **world（平台资产）**：位于 `patrol_bringup/world/fishbot_world.world`——`4×4 m` 封闭房间，东墙留 `1 m` 门洞，室内圆柱障碍 + 门外方柱；ODE 步长 `0.002 s`
- **nav2_params.yaml**：全局 `NavFn`、局部 `DWB`（`max_vel_x 0.26 m/s`、`max_vel_theta 1.0 rad/s`）、`robot_radius 0.14`、`inflation_radius 0.25`、AMCL 差分模型（`1000` 粒子，`laser_max 8.0`）
- **config/robot_profile.yaml**：声明 `motion`（指令入口/坐标系/限速/是否全向）、`interfaces`（frame 与话题映射）、`bringup`、`params`、`sim`、`tiers`；平台只读这份声明，不识别“底盘类型”

### patrol_bringup — 启动编排

| 入口 | 作用 |
|---|---|
| `robot.launch.py` | 唯一 Bringup：`robot:=<id> world:=<name> slam/nav/missions:=true`；真机用 `world:=none` |
| `gazebo.launch.py` | Gazebo Classic 仿真（模型/世界由参数注入） |
| `nav2.launch.py` | 地图 + AMCL + 规划/控制，支持 `planner:=navfn|navfn_astar|smac|theta` |
| `slam.launch.py` | `slam_toolbox` 在线异步建图 |
| `patrol.launch.py` | 巡检节点 + 语音服务 |
| `patrol_console.launch.py` | Web 控制台 + 语音服务 |
| `record_points.launch.py` / `display_robot.launch.py` | 录点工具 / 模型预览 |

场地文件在 `world/`，平台级 SLAM 参数在 `config/slam_params.yaml`；机器人包不再提供 launch。

### patrol_interfaces — 平台契约

与具体机器人无关的接口定义；当前只有 `srv/SpeechText.srv`（`text` → `success` + `message`），供 `patrol_missions` 与 `patrol_console` 共用。

### patrol_missions — 巡检与语音

| 可执行 | 节点 | 作用 |
|---|---|---|
| `patrol_node.py` | `patrol_node` | 读取巡检点 YAML，用 `NavigateToPose` 依次导航，到点播报 + 拍照 |
| `record_points.py` | `record_points` | RViz / 服务录点，追加写入 `patrol_points.yaml` 并发布 Marker |
| `speech_text_server.py` | `speech_text_server` | 提供 `/speech_text` 服务，调用 `espeak-ng`/`espeak`/`spd-say` 朗读 |

巡检点文件（`config/patrol_points.yaml`，Web 端的路线文件同构）：

```yaml
loop: false          # 是否循环巡检
wait_time: 2.0       # 每点停留秒数，可在单点覆盖
patrol_points:
  - name: P1         # 点位名（也是照片文件名中的 tag）
    x: 3.1
    y: -0.63
    yaw: 2.56        # 弧度
    speech: 已到达P1，巡检正常
```

巡检行为：单点导航失败按 `max_retries` 重试（默认 2 次，重试前清代价地图），仍失败则按 `stop | skip` 策略处理；到达后依次执行「语音播报 → 拍照 → 停留 `wait_time`」。照片文件名形如 `001_P1_20261201_153000.jpg`，序号自动续编，不覆盖历史。

### patrol_console — Web 控制台

- 单进程双线程：后台 `SingleThreadedExecutor` 跑 ROS 门面，主线程跑 `ThreadingHTTPServer`
- `gateway.py` 只做参数/档案解析与绑定；相机与栅格在 `media.py`，目标生命周期在 `navigation.py`，播报在 `speech.py`，仿真/建图/导航进程在 `process_manager.py`
- 机器人接口由 `profile.py` 从 `<id>_robot/config/robot_profile.yaml` 加载；换机器人不改控制台代码
- 前端：Vue 3 全局构建 + 原生 ES Module，**无打包器、无 CDN、无需 npm build**
- 通信：REST 轮询 + **SSE**（`/api/v1/events`，1 s 推一次全局状态）+ **MJPEG**（`/api/v1/camera/stream`）
- 页面与对应前端文件：

| 页面 | 文件 | 核心功能 |
|---|---|---|
| 建图 | `web/js/pages/mapping.js` | 启停仿真/建图、地图实时预览、摄像头、遥控、存图、回原点 |
| 3D 建图 | `web/js/pages/mapping3d.js` + `components/viewer3d.js` | 深度点云实时预览（原生 WebGL，旋转/平移/缩放）、真彩/高程着色、跟随机器人、清空、保存 PLY、3D 地图库回放/下载/删除 |
| 地图库 | `web/js/pages/maps.js` | 列表/搜索/预览/加载/删除，栅格编辑器另存 |
| 导航 | `web/js/pages/navigation.js` | 设初始位姿与目标、取消、切规划器、清代价地图 |
| 巡检 | `web/js/pages/patrol.js` | 路线与点位增删改、执行/停止/跳过、进度、手动播报 |
| 巡检图像 | `web/js/pages/images.js` | 照片列表、搜索、灯箱预览 |
| 监控 | `web/js/pages/monitor.js` | 进程、节点、话题、日志尾部、系统负载 |
| 设置 | `web/js/pages/settings.js` | 主题、连接信息、参数快照、目录与计数 |

## HTTP API 摘要

完整路由见 `ws/src/patrol_console/patrol_console/http_api.py`。

| 分组 | 主要接口 |
|---|---|
| 状态 | `GET /api/v1/status`、`GET /api/v1/events`（SSE） |
| 建图 | `POST /api/v1/mode`（`mapping`/`navigation`/`stop`）、`POST /api/v1/map/save`、`POST /api/v1/map/live`、`GET /api/v1/map[/image]`、`GET /api/v1/map/quality`、`GET|POST /api/v1/mapping/explore` |
| 3D 建图 | `GET /api/v1/map3d`、`GET /api/v1/map3d/cloud`（P3DM 二进制）、`POST /api/v1/map3d/{reset,save,reconstruct}`、`GET /api/v1/map3d/library`、`GET /api/v1/map3d/library/<name>/{cloud,file}`、`DELETE /api/v1/map3d/library/<name>`、`GET /api/v1/map3d/meshes`、`GET /api/v1/map3d/meshes/<name>/{ply,obj,tsdf}` |
| 地图库 | `GET /api/v1/maps`、`GET /api/v1/maps/<name>/image`、`POST /api/v1/maps/load`、`POST /api/v1/maps/save-as`、`DELETE /api/v1/maps/<name>` |
| 导航 | `POST|DELETE /api/v1/goal`、`POST /api/v1/localization`、`POST /api/v1/planner`、`POST /api/v1/costmap/clear` |
| 巡检 | `POST /api/v1/patrol/{start,stop,skip}`、`GET /api/v1/patrol/status` |
| 路线 | `GET|POST /api/v1/routes`、`GET|PATCH|DELETE /api/v1/routes/<name>`、`POST /api/v1/routes/<name>/points`、`PATCH|DELETE /api/v1/routes/<name>/points/<index>` |
| 图像 | `GET /api/v1/images`、`GET /api/v1/images/<name>`、`GET /api/v1/camera/stream` |
| 控制 | `POST /api/v1/simulation`、`POST /api/v1/home`、`POST /api/v1/estop`、`POST /api/v1/teleop`、`POST /api/v1/voice` |
| 其他 | `GET /api/v1/monitor`、`GET /api/v1/settings` |

## 关键接口一览

| 类型 | 名称 | 说明 |
|---|---|---|
| 话题 | `/cmd_vel` | `geometry_msgs/Twist` 速度指令 |
| 话题 | `/scan` · `/imu` · `/camera_sensor/image_raw` | 激光 / IMU / 相机 |
| 话题 | `/odom` · `/map` · `/amcl_pose` | 里程计 / 栅格地图 / AMCL 位姿 |
| 话题 | `/initialpose` | 初始位姿（控制台与巡检节点都会发） |
| 动作 | `/navigate_to_pose` | `nav2_msgs/NavigateToPose` |
| 服务 | `/speech_text` | `patrol_interfaces/SpeechText`（`string text` → `bool success, string message`） |
| 服务 | `/global_costmap/clear_entirely_global_costmap` 等 | `std_srvs/Empty` 代价地图清理 |

## 参数与数据目录

主配置文件：`ws/src/patrol_console/config/console_params.yaml`（节点 `console_gateway`）

```yaml
robot: fishbot           # 决定加载 <robot>_robot/config/robot_profile.yaml
robot_profile: ''        # 可显式指定档案路径
host: 0.0.0.0            # HTTP 监听地址
port: 8080               # HTTP 端口
planner: navfn           # navfn | navfn_astar | smac | theta
max_retries: 2           # 单点导航失败重试次数
nav_timeout: 180.0       # 单点导航超时（秒）
stall_timeout: 25.0      # 卡死判定（秒）
data_root: ~/bot      # 其余目录默认由它派生
routes_dir: ''           # 留空 = data_root/routes
images_dir: ''           # 留空 = data_root/patrol_images
map_save_dir: ''         # 留空 = data_root/maps
launch_log_dir: ''       # 留空 = data_root/logs
# 接口/launch/参数文件留空 = 取档案；填值则覆盖
base_frame: ''
image_topic: ''
cmd_vel_topic: ''
navigate_action: ''
```

| 目录 | 内容 |
|---|---|
| `~/bot/maps` | 地图库，`<name>.yaml` + `<name>.pgm` |
| `~/bot/maps3d` | 3D 地图库，`<name>.ply`（已做离群点过滤的带色点云）；`meshes/<name>.{ply,obj,json}` 为 TSDF 三角网格，`tsdf/<name>.npz` 为 TSDF 体数据 |
| `~/bot/routes` | 巡检路线，每条 `<name>.yaml`（原子写入，带注释头） |
| `~/bot/patrol_images` | 巡检照片 `序号_点位_时间戳.jpg` |
| `~/bot/logs` | `simulation.log` / `mapping.log` / `navigation.log` |

建图参数在 `ws/src/patrol_bringup/config/slam_params.yaml`（`CeresSolver`、分辨率 `0.03 m`、`max_laser_range 8.0`、720 线扫描；平台仿真里程计无漂移，关闭 scan matching/回环以避免累积偏移，真机可在档案 `params.slam` 覆盖）；Nav2 参数在 `ws/src/robots/fishbot/fishbot_robot/params/nav2_params.yaml`。保存的 `maps/<name>.yaml` 会写入 `robot`/`world` 标识并固定 `free_thresh: 0.196`，保证 205 未知像素不会被 Nav2 误判成自由区域。3D LiDAR/IMU 的 GICP/LIO 参数在 `patrol_console/launch/lidar3d_lio.launch.py` 暴露（默认 `scan_voxel=0.10`、`target_voxel=0.12`、`map_voxel=0.05`、`process_interval=0.12`）。

## 常见问题

- **网页打不开**：确认 `console_server` 已启动且 8080 未被占用；远端访问需 `host: 0.0.0.0` 并放行防火墙。
- **地图不更新**：`slam_toolbox` 未启动时 `/map` 无发布，先在「建图」页点「开始建图」或在命令行启动 `patrol_bringup/slam.launch.py`。
- **导航提示未定位**：AMCL 需要初始位姿，在「导航」页拖拽设一次，或让巡检节点通过 `set_initial_pose:=true` 自行发布。
- **没有声音**：未安装 `espeak-ng`/`espeak`/`spd-say`，语音服务会自动降级，巡检与拍照不受影响。
- **巡检每次都从第一个点开始**：路线 `loop: false` 表示跑完一轮即结束；照片序号会延续，便于长期留档。
- **改了前端没生效**：用 `--symlink-install` 编译并对浏览器做强刷（Ctrl+F5）。
- **3D 点云不增长**：3D 建图依赖 `map → 传感器` 的 TF，要先「开始建图」（或导航模式）让 SLAM/AMCL 发布位姿；点云来源显示「深度相机」说明走的是深度点云，显示「激光雷达」说明该机器人档案没配 `interfaces.depth_points`，退回了 2D 激光兜底。

## 接入宇树 Go2（仿真）

平台按 Robot Profile 驱动，**代码不区分机型**。仓库里已按约定建好 `ws/src/robots/go2/go2_robot`，模型资料取自宇树官方 [unitree_ros](https://github.com/unitreerobotics/unitree_ros) 的 `robots/go2_description`（commit `42af0795`，BSD-3-Clause，见包内 `LICENSE.unitree`）：

- 保留官方网格、质量/惯量、12 个腿部关节限位，以及官方 IMU / 前视相机安装点。
- 平台当前没有四足步态控制器：腿部默认按站立姿态固定（`xacro` 参数 `fixed_legs:=true`），整机由 `libgazebo_ros_planar_move.so` 按 `/cmd_vel` 运动学驱动并发布 `/odom`；`go2.urdf.xacro fixed_legs:=false` 可恢复官方 revolute 关节，供之后接 ros2_control / 步态控制器。
- 网格在 xacro 里用 `file://$(find go2_robot)/meshes/*.dae` 引用（Gazebo Classic 直接给 `package://` 网格 URI 时渲染线程会卡死，相机/深度相机不出帧）。
- 档案声明 `scan: /scan`、`depth_points: /depth_camera/points`、`depth_frame: depth_camera_optical_frame`、`lidar3d: /lidar3d/points`、`lidar3d_frame: lidar3d_link`、`imu: /imu`、`imu_frame: imu_link`；12 线 × 240 点 10 Hz 3D LiDAR 与 200 Hz 6DoF IMU。暂无出厂地图，`nav:=true` 需显式传 `map:=`。

```bash
ros2 launch patrol_bringup robot.launch.py robot:=go2 slam:=true          # 建图
ros2 launch patrol_bringup robot.launch.py robot:=go2 nav:=true map:=/abs/path/map.yaml
```

换成其他 Go2 仿真（例如自带 3D 雷达的官方 SDK 仿真）时，只需在自己的 `go2_robot/config/robot_profile.yaml` 里声明实际话题，控制台无需改动：

```yaml
interfaces:
  scan: /scan                         # 2D 激光，提供位姿（slam_toolbox）与兜底点云
  # 仿真里的深度相机 / 3D 雷达点云（sensor_msgs/PointCloud2，含 x/y/z，可选 rgb 或 r/g/b）
  depth_points: /camera/depth/points  # 以该仿真实际话题名为准
  depth_frame: camera_depth_optical_frame
```

- 点云按 `header.frame_id` 查 TF 变换到 `map`，话题名只认档案，支持深度相机、3D 激光任何 PointCloud2；3D LiDAR 在 `slam.launch` 之外的独立 `lidar3d_lio_node` 里做 GICP/LIO，输出独立 `map3d` 地图和 `/lidar3d/odom`。
- 只挂 3D 雷达、没有 2D `/scan` 的机器人已有 3D 里程计来源（`/lidar3d/odom`），但 2D Nav2/slam_toolbox 仍需要 `/scan` 或把 3D 点云投影成 2D 后再接。

## 许可

Apache-2.0，见 `ws/src/robots/fishbot/fishbot_robot/LICENSE`。
