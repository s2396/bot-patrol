# patrol_missions —— 巡检任务能力

平台侧的巡检任务实现包，只包含节点与配置；**launch 已迁移到 `patrol_bringup`**，
接口契约在 `patrol_interfaces`。包含巡检控制、可视化录点与语音播报三个节点。

## 系统架构

```
┌────────────┐  Topic: /camera_sensor/image_raw  ┌──────────────┐  Service: /speech_text  ┌──────────────────┐
│  相机节点  │ ───────────────────────────────▶ │              │ ──────────────────────▶ │ 语音播放服务节点 │
└────────────┘                                  │ 巡检控制节点 │                          └──────────────────┘
┌────────────┐          Param                  │              │  Topic/Action           ┌──────────────────┐
│导航点配置文件│ ───────────────────────────────▶ │              │ ──────────────────────▶ │    导航系统      │
└────────────┘                                  └──────────────┘  /navigate_to_pose      └──────────────────┘
```

| 角色 | 提供者 |
| --- | --- |
| 相机节点 | Gazebo 相机插件（话题 `/camera_sensor/image_raw`，`camera_info` 同名） |
| 导航点配置文件 | `config/patrol_points.yaml`，由巡检控制节点以参数形式读取 |
| 巡检控制节点 | `scripts/patrol_node.py` |
| 语音播放服务节点 | `scripts/speech_text_server.py`，服务 `/speech_text`（`patrol_interfaces/srv/SpeechText.srv`） |
| 导航系统 | Nav2（动作 `/navigate_to_pose`），由巡检节点用 `rclpy` 的 `ActionClient` 调用 |

## 接口说明

- 订阅话题：`/camera_sensor/image_raw`（`sensor_msgs/msg/Image`，SensorDataQoS）
- 服务：`/speech_text`（`patrol_interfaces/srv/SpeechText`，请求 `string text`，响应 `bool success` + `string message`）
- 动作：`/navigate_to_pose`（`nav2_msgs/action/NavigateToPose`）
- 参数：`patrol_points_file`、`image_topic`、`image_save_dir`、`speech_service`、`enable_speech`、
  `max_retries`（单点导航失败重试次数）、`set_initial_pose` 等，见 `config/patrol_params.yaml`

巡检节点的所有回调都在**同一个执行器**里 spin。早期版本用 `nav2_simple_commander`，
它内部会再起一个全局执行器，连续发目标时会出现 goal/result 响应错位
（表现为第二个巡检点乱跑或提前停车），因此改为自己持有 `ActionClient`，
并在导航失败时按 `max_retries` 自动重试。

## 导航点配置文件

```yaml
loop: false        # 是否循环巡检
wait_time: 2.0     # 每个点停留时间（秒）
patrol_points:
  - name: A点
    x: -1.30       # map 坐标系下的坐标
    y: -1.30
    yaw: 0.0       # 到达后的朝向（弧度）
    speech: "已到达A点，巡检正常"
```

坐标与建图结果（`fishbot_robot/map/fishbot_map.yaml`）在同一 map 坐标系下，
修改配置文件后重启巡检控制节点即可生效。

注意：launch 默认读取安装目录里的副本 `install/patrol_missions/share/patrol_missions/config/patrol_points.yaml`，
改完源码中的配置需要重新 `colcon build --packages-select patrol_missions`；
也可以启动时直接指向源码文件：

```bash
ros2 launch patrol_bringup patrol.launch.py \
  points_file:=$HOME/bot/ws/src/patrol_missions/config/patrol_points.yaml
```

## 可视化录制巡检路线

`record_points.py` 把“在 RViz 里点击地图”变成“往配置文件里追加巡检点”，
不需要手动抄坐标。

1. 先启动仿真、Nav2 与 RViz。
2. 启动录点工具，把点位直接写进源码中的配置文件（避免被下次编译覆盖）：
   ```bash
   ros2 launch patrol_bringup record_points.launch.py \
     points_file:=$HOME/bot/ws/src/patrol_missions/config/patrol_points.yaml
   ```
3. 三种录点方式，任选其一：

   | 方式 | 操作 | 记录内容 |
   | --- | --- | --- |
   | `2D Goal Pose` | 点击并拖出朝向后松开 | `x/y` + 拖出的 `yaw`（推荐） |
   | `Publish Point` | 单击地图（不要拖动） | `x/y`，`yaw` 取参数 `clicked_point_yaw` |
   | 服务 `add_here` | 机器人到位后调用服务 | 当前位姿（TF `map`→`base_footprint`），最可靠 |

   前两种需要在 RViz 里看到 `已记录 P1（...）` 才算成功；`2D Pose Estimate`
   发的是 `/initialpose`，不会被记录。

   第三种不依赖任何 RViz 点击工具，先让机器人开到目标位置，再执行：
   ```bash
   # 手动遥控开过去
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   # 或直接在 RViz 里用 Nav2 面板发导航目标，到点后执行：
   ros2 service call /patrol/add_here std_srvs/srv/Trigger
   ```
4. RViz 里 `Add` → `By topic` → `/patrol_points_markers`（MarkerArray）
   可查看已录制的点位箭头与编号。
5. 点错了撤销最后一个点：
   ```bash
   ros2 service call /patrol/undo std_srvs/srv/Trigger
   ```
6. 录完在 `patrol_points.yaml` 里把 `name`、`speech` 改成实际含义，再启动巡检即可。

注意事项：

- `2D Goal Pose` 同时会把目标发给 Nav2，机器人会真的开过去（正好可验证该点可达）；
  不想让机器人动就先把 `nav2.launch.py` 停掉，或改用 `Publish Point` 工具。
- 点了没反应时，先在另一个终端 `ros2 topic echo /goal_pose`（或 `/clicked_point`）验证点击是否真的发出消息；
  也可以 `ros2 node info /rviz` 看 Publishers 里有没有 `/goal_pose`，没有就说明该工具没被加载。
- 录点工具写回 YAML 时会统一重排格式，手写注释不保留；首次覆盖手写文件前会自动备份为 `patrol_points.yaml.bak`。
- `speech_suffix` 参数可自定义默认播报内容后缀，默认 `巡检正常`。

## 编译与运行

```bash
cd ~/bot/ws
colcon build --packages-select patrol_missions
source install/setup.bash
```

1. 启动仿真（相机、雷达、差速底盘）：
   ```bash
   ros2 launch patrol_bringup gazebo.launch.py
   ```
2. 启动 Nav2 导航（**同时自动拉起 RViz**，不必再单独开终端）：
   ```bash
   ros2 launch patrol_bringup nav2.launch.py
   ```
   RViz 起来后，用 `2D Pose Estimate` 给出初始位姿（或在 `patrol_params.yaml`
   中把 `set_initial_pose` 设为 `true` 并填写初始坐标）。
   只想跑导航、不想要 RViz 时加 `use_rviz:=false`。
3. 启动巡检系统（语音播放服务节点 + 巡检控制节点）：
   ```bash
   ros2 launch patrol_bringup patrol.launch.py
   ```

单独调试语音播报：

```bash
ros2 run patrol_missions speech_text_server.py
ros2 service call /speech_text patrol_missions/srv/SpeechText "{text: '你好，巡检系统测试'}"
```

巡检图像保存到项目根目录下的 `patrol_images` 文件夹（默认
`~/bot/patrol_images`，可用 `patrol_params.yaml` 的 `image_save_dir`
或启动参数 `image_save_dir:=` 修改），文件名为 `序号_巡检点名称_时间戳.jpg`。

## 启动顺序与 RViz

| 顺序 | 命令 | 说明 |
| --- | --- | --- |
| 1 | `ros2 launch patrol_bringup gazebo.launch.py` | 起 Gazebo 仿真（`use_rviz:=true` 可同时看模型，非必需） |
| 2 | `ros2 launch patrol_bringup nav2.launch.py` | 起 Nav2，**同时带 RViz**，在这里给初始位姿 |
| 3 | `ros2 launch patrol_bringup patrol.launch.py` | 跑巡检 |
| 备选 | `ros2 launch patrol_bringup record_points.launch.py points_file:=...` | 录巡检点 |

RViz 只是可视化客户端，靠话题和 TF 工作，本身不参与导航计算：提前开、最后开都能用，
只要在“用 `2D Pose Estimate` 设初始位姿”和“用 `2D Goal Pose` 录点”之前打开即可。
所以正常流程里不需要单独启动 RViz，第 2 步会顺带拉起。

## 语音后端

语音播放服务节点按 `espeak-ng` → `espeak` → `spd-say` 的顺序自动选择，
也可通过参数 `engine` 指定。若系统没有可用的语音合成程序，服务仍会
返回失败并打印文本，巡检流程不会中断。

语言参数 `language: auto` 会按文本内容自动选择：包含汉字时用 `cmn`
（普通话），否则用 `en`。`zh` / `zh-cn` 也会被映射为 `cmn`——直接传 `zh`
时 speech-dispatcher 不一定选中中文音色，听起来会像乱码。

espeak 系列引擎是规则合成，中文能听懂但机械。想要接近真人的音质，
可以安装在线神经语音 `edge-tts`（需要 ffmpeg 播放 mp3）：

```bash
pip3 install --user edge-tts
sudo apt install -y ffmpeg
edge-tts --voice zh-CN-XiaoxiaoNeural --text "巡检开始" --write-media /tmp/t.mp3
ffplay -nodisp -autoexit /tmp/t.mp3      # 先试听效果
```

## launch 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `params_file` | `config/patrol_params.yaml` | 节点参数文件 |
| `points_file` | `config/patrol_points.yaml` | 导航点配置文件 |
| `image_save_dir` | `~/bot/patrol_images` | 巡检图像保存目录 |
| `use_sim_time` | `true` | 使用 Gazebo 仿真时间 |
| `speech_enabled` | `true` | 是否启动语音播放服务节点 |
