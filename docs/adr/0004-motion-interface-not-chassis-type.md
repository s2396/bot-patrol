# 档案只声明运动接口，不声明底盘类型

多机器人接入时最容易想到的做法是给档案加 `chassis.type: diff | omni | legged`，平台按类型分派。但平台真正依赖的只有四件事：指令入口是否为 `/cmd_vel`、Twist 语义在哪个坐标系、限速多少、是否全向。一旦引入类型枚举，每新增一种底盘形态都要回到平台加分支，重演“参数写死在平台里”的老问题。故决定：档案声明 **Motion Interface**（`command`/`reference_frame`/`holonomic`/`max_linear`/`max_angular`/`adapter`），平台不识别任何底盘类型；`chassis.label` 仅供界面展示。

**Considered Options:** A 底盘类型枚举 + 平台分派；B 运动接口声明（选中）。

**Consequences:** 腿式机器人的步态控制被完全关在 `adapter.nodes` 里，`gateway.py` 不需要 `if robot == 'go2'`；代价是档案必须自证一致性（例如 `holonomic: false` 时 Nav2 必须用差速控制器），这项校验落进 Profile 校验器。
