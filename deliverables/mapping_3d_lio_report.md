# Go2 3D LiDAR + 6DoF IMU / GICP-LIO / TSDF 网格升级报告

## 交付产物

- 2D 栅格地图：`maps/apartment_4room_lio_go2_20261224.{yaml,pgm}`（331×265，0.03 m/px，`quality_score=88.9`，`known_ratio=0.7836`，未知区被 `map_server` 正确保留为 `-1`）
- 清洗后 3D 点云：`maps3d/apartment_4room_lio_go2_20261224.ply`（63,804 点，0.05 m LIO 体素，已剔除 1,589 个离群点）
- TSDF 网格：`maps3d/meshes/apartment_4room_lio_go2_20261224.ply`、`.obj`（148,680 顶点 / 297,784 三角面）
- TSDF 体数据：`maps3d/tsdf/apartment_4room_lio_go2_20261224.npz`（211×170×32，0.05 m 体素，截断 0.12 m）
- 预览：`deliverables/apartment_4room_lio_go2_20261224_3d_top.png`（LIO 点云俯视）
  `deliverables/apartment_4room_lio_go2_20261224_mesh_top.png`（TSDF 网格俯视）
- 重建元数据：`maps3d/meshes/apartment_4room_lio_go2_20261224.json`

## 新增/修改的实现

1. **3D LiDAR 插件**（`go2_sensors.xacro` + `go2_gazebo.xacro` + `go2_const.xacro`）
   - `lidar3d_link` 顶部安装，Gazebo Classic CPU ray 多线传感器：水平 240 × 垂直 12 线、±15°、10 Hz、0.20~12 m、Gaussian 噪声 0.012 m。
   - 通过 `libgazebo_ros_ray_sensor.so` 输出 `sensor_msgs/PointCloud2` 到 `/lidar3d/points`（frame `lidar3d_link`）。
2. **6DoF IMU**（`go2_gazebo.xacro`）
   - 200 Hz 三轴陀螺 + 三轴加速度计，带高斯噪声与零偏随机游走；`/imu`，frame `imu_link`。
   - Go2 档案新增可选接口 `lidar3d / lidar3d_frame / imu_frame`，`tiers.optional` 增加 `lidar3d`。
3. **GICP + IMU 松耦合 LIO**（`patrol_console/src/lidar3d_lio_node.cpp`，PCL + Eigen + rclcpp）
   - 6DoF IMU 角速度积分旋转先验、重力补偿加速度积分平移先验；静止时自动估计重力向量。
   - PCL `GeneralizedIterativeClosestPoint` 将当前 3D 点云配准到 6 m 局部体素子图；配准结果校正位姿并差分更新速度。
   - 全局 0.05 m 体素地图融合，按关键帧位移/转角重建降采样局部子图；发布 `/lidar3d/odom` 与 `/lidar3d/map`。
   - 随建图模式由 `process_manager.start_aux('lidar3d_lio')` 启停；`CloudMapper.ingest_external()` 接管控制台 3D 显示，不再混入深度相机点。
4. **3D 后处理**（`patrol_console/pointcloud_mesh.py`）
   - 统计离群点过滤 SOR（KD-tree 20 近邻，均值+2.5σ）。
   - 体素降采样 + PCA 法线估计，法线朝向最近 LIO 观测位姿（自由空间一侧）。
   - 法线加权 surfel splatting 构建 TSDF，VTK Marching Cubes + WindowedSinc 平滑 + CleanPolyData 提取网格。
   - `save_map3d` 自动写入清洗点云、网格 PLY/OBJ、TSDF NPZ；新增 `POST /api/v1/map3d/reconstruct`、`GET /api/v1/map3d/meshes`、`GET /api/v1/map3d/meshes/<name>/{ply,obj,tsdf}`。

## 本次世界实测结果

- 自动探索 142 s 覆盖全屋，3D LIO 点云范围 `[-5.025, 5.025] × [-4.005, 4.005] × [-0.045, 1.035]`，与 10×8 m 公寓几何一致（LIO 初始高度由 TF 对齐到 0.499 m）。
- 原始 LIO 体素 65,393 → SOR 后 63,804（剔除 1,589，离群阈值 0.125 m）；清洗后点云 PLY 936 KB。
- TSDF 网格 297,784 三角面，网格文件 5.4 MB（PLY）/ 9.8 MB（OBJ），体数据 777 KB（float16 npz）。
- 2D 地图质量：已知率 78.36%，最大连通自由区 100%，孤立噪点率 0.32%，综合分 88.9（上一版 87.4）。
- 回归测试：`pytest` 35 项全部通过（含 3D 点云/TSDF/网格、自动探索、地图质量、档案与 3D 编解码）。

## 仍存在的限制（下一步可继续做）

- 当前 LIO 是松耦合 GICP + IMU 预测，尚无回环闭合/全局位姿图；长距离或重复场景会有累计漂移。
- LIO 节点在当前 4 核仿真中约 2~5 Hz（GICP 占单核），实时性可继续用关键帧局部地图/多线程配准优化。
- `map3d` 与 2D `map` 目前独立坐标系，未做跨地图绑定/融合校验。
- TSDF/网格为保存时批量重建；真机 Unitree 4D LiDAR 需按实际驱动、点云格式和内参替换仿真的 12 线 ray 配置。
