# frame 与话题由档案映射表统一，参数文件只留调参

同一批事实（base frame、`/scan`、相机话题）此前分散在 `console_params.yaml`、`nav2_params.yaml`、`slam_params.yaml` 与 `gateway.py` 的默认参数四处，换机器人要同时改四个文件。故决定：由 **Robot Profile** 提供一张 **Interface Mapping**（`frames.*` / `topics.*`），平台持有一份默认值（即当前约定名），档案只写差异；Bringup 在生成 Nav2/SLAM 临时参数时注入这些名字，控制台节点按同一张表建订阅。**Robot Params** 中不再出现 frame 与话题，只保留调参。

**Considered Options:** A 档案映射表 + 平台默认值（选中）；B 平台固定标准名、要求机器人包 remap（把改造成本推给资产作者，且 Go2 的 `base` 等命名要改 URDF）；C 只映射话题、frame 强制标准。

**Consequences:** Bringup 从“原样传参”升级为“合成参数文件”（读映射 → 注入 frame/topic → 合并规划器覆盖 → 写临时 yaml），现有 `_planner_params_file()` 是雏形；好处是更换机器人时失效点从四处收敛到一处。
