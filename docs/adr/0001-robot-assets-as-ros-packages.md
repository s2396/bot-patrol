# 机器人资产以 ROS 包形式交付，不做裸 zip 上传

平台需要按需接入第三方机器人。备选方案是网页上传 zip 解压即用，但这要求平台自行解决 xacro 的 `$(find <pkg>)` 与 mesh 的 `package://` 解析；Gazebo Classic 依赖 ament 索引与 `GAZEBO_MODEL_PATH`，裸 zip 没有包名，同一份资产在本机能跑、换机即失效。因此决定：机器人只以 **Robot Bundle**（ROS 包）形式交付，经 `colcon` 安装后被平台发现；网页上传若实现，也只是包安装的包装形态。

**Considered Options:** A 仅 ROS 包（选中）；B 仅网页上传 zip；C 两者并行，接口按 C 设计但首期只实现 A。

**Consequences:** 新增机器人需要一次 `colcon build`（`--symlink-install` 下改参数不必重编），页面不能"拖拽即用"；平台需要一个包发现与档案校验器，而不是一个上传解压器。
