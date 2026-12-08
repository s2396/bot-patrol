# 启动编排归平台，机器人包不提供 launch

平台要接入不以“页面上传”的方式引入的第三方机器人（见 ADR-0001），因此不能让每台机器人自带 `gazebo.launch.py`。仿真启动里混着大量平台约定——spawn 高度、`use_rviz:=false`、Qt 环境补丁、残留进程清理、日志落盘——它们与机器人本身无关，却决定了建图能否干净。故决定：由平台提供唯一的启动编排（`robot:=<id> world:=<name>`），机器人包只交付 xacro、档案与参数；档案保留 `extra_nodes` / `controllers` 逃生口，用于挂载腿式机器人所需的 `controller_manager` 与步态节点。

**Considered Options:** A 机器人包自带 launch（灵活但平台约定重复且进程清理按文件名失效）；B 平台统一 launch、档案纯声明（干净但腿式机器人无法挂控制器）；C B + 档案声明式挂载额外节点（选中）。

**Consequences:** 接入新机器人不需要写 launch；但档案 schema 多出执行性字段，必须校验，否则会退化成“变相写 launch”。进程清理改为按 `robot:=` 参数匹配，不再依赖 launch 文件名。
