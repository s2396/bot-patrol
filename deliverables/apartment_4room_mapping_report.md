# 四居室公寓（Go2）建图缺陷、改进与最终地图

## 最终产物

- 2D 栅格地图：`maps/apartment_4room_go2_20261223.yaml` + `.pgm`（331×265，0.03 m/px，未知/自由/障碍三态，已绑定 `robot: go2` / `world: apartment_4room.world`）
- 3D 点云地图：`maps3d/apartment_4room_go2_20261223.ply`（209,021 个 0.03 m 体素，XY 投影覆盖 2,393 个 0.1 m 格，真彩 PLY）
- 预览：`deliverables/apartment_4room_go2_20261223_map.png`、`deliverables/apartment_4room_go2_20261223_3d_top.png`
- 质量报告：`GET /api/v1/map/quality?name=apartment_4room_go2_20261223`

## 定位到的现有建图缺陷

1. **只能人工遥控建图**：没有自动探索/覆盖规划，漏走房间就只能得到残缺地图，也无法判断还剩哪里没扫。
2. **保存地图把未知区变成可通行区**：`map_saver` 写出的 `free_thresh: 0.25` 与未知像素值 205（`(255-205)/255≈0.196`）冲突，Nav2 `map_server` 加载后未知格被判成 FREE（旧图 19,853 个未知格全部消失，危险）。
3. **SLAM 跟随运动学里程计仍在做 scan matching**：微小匹配噪声累积成 `map→odom` 偏移（实测 4~5 cm / 约 1°），整张图相对世界坐标错位，墙边出现假自由格；对称四居室开回环还容易误匹配。
4. **雷达线数偏稀**：360 线（1°）在 0.03 m 栅格、4 m 距离处相邻射线间距约 7 cm，墙面呈点状虚线、噪点/毛刺多。
5. **建图参数与自动移动速度不匹配**：扫描抽样间隔 0.2 s / 0.2 m，且 `map_update_interval` 1 s，慢速自动探索时地图更新滞后、扫描插入过稀。
6. **3D 建图参数偏保守且缺少归属**：默认深度入图距离只有 3.0 m（相机 far=4.0 m）、体素上限 40 万；旧 PLY 只有 `robot` 注释，没有 `world` 标识，无法区分“哪台机器人在哪个世界建的地图”。
7. **地图缺少归属元数据**：旧 yaml 没有 `robot`/`world` 字段，PLY 没有 `world` 注释。

## 已实施的改进

- 新增 `mapping_explore.py`：读取 `/map` 前沿 → 连通域聚类 → 膨胀障碍上的 BFS/视线拉直路径 → 纯追踪发布 `/cmd_vel` → 无进展拉黑重规划 → 无可达前沿自动结束；接入控制台与建图页「自动探索建图」按钮。
- 保存地图统一修正 `free_thresh: 0.196`，写入 `robot`/`world`；3D PLY 注释同样写入 `robot`/`world`。
- 新增 `map_quality.py` 与 `GET /api/v1/map/quality`：已知率、最大连通自由区、孤立噪点、前沿数、封闭未知区、综合分；保存接口返回质量报告。
- SLAM：Go2 激光 360→720 线；`map_update_interval` 0.5 s、扫描抽样 0.15 s / 0.12 m / 0.10 rad；仿真里程计无漂移，关闭 scan matching 与回环（真机可用档案 `params.slam` 覆盖）。
- 3D：深度相机最远 4.0 m 全量入图、入图间隔 0.25 s、体素上限 60 万。
- 新增离线测试：`test_mapping_explore.py`、`test_map_quality.py`（全部 25 项 pytest 通过）。

## 量化对比（对照 `apartment_4room.world` 碰撞几何）

| 指标 | 旧图 `map_20261221_123254` | 新图 `apartment_4room_go2_20261223` |
|---|---|---|
| 障碍格相对真实几何精度 | 93.5% | **100%** |
| 真实障碍内被误标自由面积 | 0.380 m² | **0.044 m²** |
| 室内真实自由区已知覆盖率 | 94.5% | **94.8%** |
| 已知自由区最大连通分量 | 99.9% | **100%** |
| 3D 点云 | 194,450 体素，max_range 3.0 m，无 world 注释 | **209,021 体素（+7.5%），max_range 4.0 m，含 `world apartment_4room.world`** |

剩余约 3.2 m² 未知集中在床/书桌与外墙之间（宽度 0.19~0.29 m）机器人无法进入且被遮挡的阴影区，保留为 unknown 而非错误 free 是安全正确的做法。
