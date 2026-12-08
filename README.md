# fishbot 巡检机器人

基于 **ROS 2 Humble + Gazebo Classic 11 + Nav2** 的两轮差速巡检机器人仿真系统，配套一套开箱可用的 **Vue 3 Web 控制台**：在浏览器里就能完成建图、存图、定位导航、路线编排、自动巡检、现场拍照留档与运行监控，无需打开 RViz 或敲任何 `ros2` 命令。

## 功能特性

| 模块 | 能力 |
|---|---|
| 建图 | 一键启动仿真 + `slam_toolbox` 在线异步建图，网页实时看地图生长，随时存图 |
| 地图库 | 浏览 / 预览 / 加载 / 删除地图，内置栅格笔刷编辑器（擦除、补墙）可改完另存 |
| 导航 | 地图上点选目标点、拖拽设初始位姿、切换全局规划器、清代价地图、一键回原点 |
| 巡检 | 可视化编排多条巡检路线，支持循环、单点停留、失败策略；执行中显示进度，可跳过当前点 |
| 留档 | 每到一个巡检点自动拍照 + 语音播报，照片按 `序号_点位_时间戳` 归档 |
| 监控 | 进程状态、节点 / 话题列表、launch 日志尾部、CPU / 内存负载 |
| 其他 | 摄像头 MJPEG 实时预览、键盘遥控、急停、深浅色主题 |

## 系统架构

```
┌────────────────────────────────────────────────────────────────┐
│        浏览器：Vue 3 单页控制台  http://<host>:8080              │
│   建图 │ 地图库 │ 导航 │ 巡检 │ 巡检图像 │ 监控 │ 设置          │
└───────────────────────────┬────────────────────────────────────┘
                            │  HTTP REST / SSE 事件流 / MJPEG
┌───────────────────────────▼────────────────────────────────────┐
│ patrol_console                                                   │
│   http_api  ── REST 路由与静态资源     gateway ── ROS 桥接        │
│   runner    ── 巡检任务线程            store   ── 地图/路线持久化 │
└───────────────────────────┬────────────────────────────────────┘
                            │  rclpy
┌───────────────────────────▼────────────────────────────────────┐
│ fishbot_patrol                                                   │
│   patrol_node  ── 命令行巡检状态机     speech_text_server ── TTS  │
└───────────────────────────┬────────────────────────────────────┘
                            │
┌───────────────────────────▼────────────────────────────────────┐
│ fishbot_description                                              │
│   Nav2（AMCL + NavFn + DWB） │ slam_toolbox │ Gazebo Classic 11   │
│   URDF/Xacro 模型 · world 场景 · nav2_params · 地图              │
└────────────────────────────────────────────────────────────────┘
```

## 目录结构

```
chapt6/
├── chapt6_ws/                     ROS 2 工作空间
│   └── src/
│       ├── fishbot_description/   机器人模型（URDF/Xacro）、Gazebo 世界、Nav2 参数、地图
│       │   ├── urdf/              fishbot.{urdf.xacro,base,sensors,gazebo,common}.xacro
│       │   ├── launch/            display_robot / gazebo / nav2
│       │   ├── world/             fishbot_world.world（4×4 m 房间 + 门洞 + 障碍物）
│       │   ├── params/            nav2_params.yaml
│       │   ├── rviz/              模型预览 与 仿真点云 两套配置
│       │   └── map/               fishbot_map.{yaml,pgm} 出厂地图
│       ├── fishbot_patrol/       巡检控制节点、录点工具、语音播报服务、SpeechText 接口
│       ├── patrol_console/       Web 控制台（HTTP API + Vue 3 前端，前端零构建）
│       └── (构建产物 build/ install/ log/ 不纳入版本控制)
├── maps/                         运行时地图库（yaml + pgm）
├── routes/                       运行时巡检路线（每条一个 yaml）
├── patrol_images/                巡检现场照片
└── logs/                         各 launch 的运行日志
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
  python3-opencv python3-pil python3-numpy python3-yaml

# 语音播报可选（缺省时语音功能自动降级，不影响巡检与拍照）
sudo apt install -y espeak-ng
```

> 也推荐执行一次 `rosdep install --from-paths src --ignore-src -r -y`（在 `chapt6_ws` 下）自动补齐。

## 安装与编译

> 代码中地图、路线、照片、日志的默认目录是 `~/chapt6/...`，**建议直接把仓库克隆到 `~/chapt6`**；如克隆到别处，请修改 `chapt6_ws/src/patrol_console/config/console_params.yaml` 与 `chapt6_ws/src/fishbot_patrol/config/patrol_params.yaml` 中的路径。

```bash
git clone git@github.com:s2396/bot-patrol.git ~/chapt6
cd ~/chapt6/chapt6_ws
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` 让 `patrol_console/web` 以软链安装，改前端刷新浏览器即生效，无需重新编译。

## 快速开始（Web 控制台）

```bash
source /opt/ros/humble/setup.bash
source ~/chapt6/chapt6_ws/install/setup.bash
ros2 launch patrol_console patrol_console.launch.py
```

浏览器打开 **http://localhost:8080**，然后按四步走完整个流程：

1. **建图** → 点「启动仿真」，机器人出现在 Gazebo 的 4×4 房间中；再点「开始建图」（`slam_toolbox` 启动），用键盘遥控 `/cmd_vel` 或页面遥控走一圈，右侧地图实时生长。
2. **保存地图** → 建完点「保存地图」生成 `~/chapt6/maps/<名字>.{yaml,pgm}`；到「地图库」点该图「加载」，它同时成为 Nav2 的导航地图。
3. **导航** → 在「导航」页拖拽设定初始位姿（或用 AMCL 位姿），再设目标点试跑；可切换 `navfn / navfn_astar / smac / theta` 规划器。
4. **巡检** → 在「巡检」页新建路线，逐个点「记录当前位姿」添加巡检点（可写每个点的播报文本），设置循环 / 停留时间 / 失败策略后「开始巡检」。巡检过程中每到一个点自动播报并拍照，「巡检图像」页可查看归档结果。

远端访问：`host` 默认 `0.0.0.0`，局域网内用 `http://<机器IP>:8080` 打开即可；仅本机使用可将 `port`/`host` 通过 launch 参数或 `console_params.yaml` 收紧到 `127.0.0.1`。

## 命令行方式（不使用 Web 控制台）

```bash
# 终端 1：Gazebo 仿真（含机器人模型与传感器插件）
ros2 launch fishbot_description gazebo.launch.py

# 终端 2：建图（可选，已有地图时跳过）
ros2 launch patrol_console slam.launch.py

# 终端 2/3：Nav2 导航（AMCL 定位 + 路径规划 + DWB 控制）
ros2 launch fishbot_description nav2.launch.py

# 终端 4：巡检（先启动 Gazebo 与 Nav2）
ros2 launch fishbot_patrol patrol.launch.py
```

保存地图：

```bash
ros2 run nav2_map_server map_saver_cli -f ~/chapt6/maps/my_map
```

只要机器人模型、不需要仿真时：

```bash
ros2 launch fishbot_description display_robot.launch.py
```

## 包说明

### fishbot_description — 模型与仿真世界

- **底盘**：圆柱 `r=0.10 m / h=0.06 m`、`mass=1.0 kg`；两驱动轮 `r=0.0325 m`、轮距 `0.22 m`，前后各一零摩擦支撑球，**两轮差速**
- **传感器**：
  - 2D 激光 `ray`：360 线、`10 Hz`、量程 `0.12–8.0 m` → `/scan`
  - IMU：`100 Hz` → `/imu`
  - 相机：`640×480 @30 Hz`，水平 FOV ≈60° → `/camera_sensor/image_raw`、`/camera_sensor/camera_info`
- **Gazebo 插件**：`gazebo_ros_diff_drive`（`/cmd_vel` → `odom`、`base_footprint` TF）、`gazebo_ros_ray_sensor`、`gazebo_ros_imu_sensor`、`gazebo_ros_camera`
- **world**：`4×4 m` 封闭房间，东墙留 `1 m` 门洞，室内圆柱障碍 + 门外方柱；ODE 步长 `0.002 s`
- **nav2_params.yaml**：全局 `NavFn`、局部 `DWB`（`max_vel_x 0.26 m/s`、`max_vel_theta 1.0 rad/s`）、`robot_radius 0.14`、`inflation_radius 0.25`、AMCL 差分模型（`1000` 粒子，`laser_max 8.0`）

### fishbot_patrol — 巡检与语音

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

- 单进程双线程：后台 `SingleThreadedExecutor` 跑 ROS 网关，主线程跑 `ThreadingHTTPServer`（`gateway.py` / `http_api.py`）
- 前端：Vue 3 全局构建 + 原生 ES Module，**无打包器、无 CDN、无需 npm build**
- 通信：REST 轮询 + **SSE**（`/api/v1/events`，1 s 推一次全局状态）+ **MJPEG**（`/api/v1/camera/stream`）
- 页面与对应前端文件：

| 页面 | 文件 | 核心功能 |
|---|---|---|
| 建图 | `web/js/pages/mapping.js` | 启停仿真/建图、地图实时预览、摄像头、遥控、存图、回原点 |
| 地图库 | `web/js/pages/maps.js` | 列表/搜索/预览/加载/删除，栅格编辑器另存 |
| 导航 | `web/js/pages/navigation.js` | 设初始位姿与目标、取消、切规划器、清代价地图 |
| 巡检 | `web/js/pages/patrol.js` | 路线与点位增删改、执行/停止/跳过、进度、手动播报 |
| 巡检图像 | `web/js/pages/images.js` | 照片列表、搜索、灯箱预览 |
| 监控 | `web/js/pages/monitor.js` | 进程、节点、话题、日志尾部、系统负载 |
| 设置 | `web/js/pages/settings.js` | 主题、连接信息、参数快照、目录与计数 |

## HTTP API 摘要

完整路由见 `chapt6_ws/src/patrol_console/patrol_console/http_api.py`。

| 分组 | 主要接口 |
|---|---|
| 状态 | `GET /api/v1/status`、`GET /api/v1/events`（SSE） |
| 建图 | `POST /api/v1/mode`（`mapping`/`navigation`/`stop`）、`POST /api/v1/map/save`、`POST /api/v1/map/live`、`GET /api/v1/map[/image]` |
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
| 服务 | `/speech_text` | `fishbot_patrol/SpeechText`（`string text` → `bool success, string message`） |
| 服务 | `/global_costmap/clear_entirely_global_costmap` 等 | `std_srvs/Empty` 代价地图清理 |

## 参数与数据目录

主配置文件：`chapt6_ws/src/patrol_console/config/console_params.yaml`（节点 `console_gateway`）

```yaml
host: 0.0.0.0            # HTTP 监听地址
port: 8080               # HTTP 端口
planner: navfn           # navfn | navfn_astar | smac | theta
max_retries: 2           # 单点导航失败重试次数
nav_timeout: 180.0       # 单点导航超时（秒）
stall_timeout: 25.0      # 卡死判定（秒）
routes_dir: ~/chapt6/routes
images_dir: ~/chapt6/patrol_images
map_save_dir: ~/chapt6/maps
launch_log_dir: ~/chapt6/logs
```

| 目录 | 内容 |
|---|---|
| `~/chapt6/maps` | 地图库，`<name>.yaml` + `<name>.pgm` |
| `~/chapt6/routes` | 巡检路线，每条 `<name>.yaml`（原子写入，带注释头） |
| `~/chapt6/patrol_images` | 巡检照片 `序号_点位_时间戳.jpg` |
| `~/chapt6/logs` | `simulation.log` / `mapping.log` / `navigation.log` |

建图参数在 `config/slam_params.yaml`（`CeresSolver`、分辨率 `0.03 m`、`max_laser_range 8.0`、开启回环检测）；Nav2 参数在 `fishbot_description/params/nav2_params.yaml`。

## 常见问题

- **网页打不开**：确认 `console_server` 已启动且 8080 未被占用；远端访问需 `host: 0.0.0.0` 并放行防火墙。
- **地图不更新**：`slam_toolbox` 未启动时 `/map` 无发布，先在「建图」页点「开始建图」或在命令行启动 `patrol_console/slam.launch.py`。
- **导航提示未定位**：AMCL 需要初始位姿，在「导航」页拖拽设一次，或让巡检节点通过 `set_initial_pose:=true` 自行发布。
- **没有声音**：未安装 `espeak-ng`/`espeak`/`spd-say`，语音服务会自动降级，巡检与拍照不受影响。
- **巡检每次都从第一个点开始**：路线 `loop: false` 表示跑完一轮即结束；照片序号会延续，便于长期留档。
- **改了前端没生效**：用 `--symlink-install` 编译并对浏览器做强刷（Ctrl+F5）。

## 许可

Apache-2.0，见 `chapt6_ws/src/fishbot_description/LICENSE`。
