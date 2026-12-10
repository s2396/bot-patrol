# Robot Patrol Platform

一个可接入多台机器人的巡检平台：平台提供建图、导航、巡检编排与留档能力，机器人以可插拔资产的形式接入。

## Language

**Platform（平台）**:
单一系统实例，与具体机器人无关的巡检能力集合（控制台、建图/导航编排、巡检任务、地图与路线管理）；机器人在运行时选择，不为每台机器人生成代码副本。
_Avoid_: 系统、项目、框架

**Robot Bundle（机器人包）**:
以 ROS 包形式交付、经 `colcon` 安装后可被平台发现的机器人资产（URDF/mesh/参数/声明）。
_Avoid_: 模型包、机器人文件、zip 包、上传的机器人

**Robot Profile（机器人档案）**:
描述一台机器人如何被平台驱动的一组声明（底盘能力、frame、传感器话题、限速、导航与建图参数引用）。
_Avoid_: 配置文件、参数集、robot.yaml

**Robot Params（机器人参数）**:
机器人专属的调参文件（Nav2/SLAM/控制器），由 **Robot Profile** 以文件路径引用，不属于接入契约。
_Avoid_: 档案、配置

**Motion Interface（运动接口）**:
机器人档案中描述“平台如何驱动这台机器人”的声明（指令入口、Twist 语义坐标系、限速、是否全向、可选适配器）。
_Avoid_: 底盘类型、chassis.type、驱动方式

**Session（会话）**:
一次 **Bringup** 的输入组合：一台带 **Robot Profile** 的机器人与一个 **World**；平台在任一时刻至多持有一个，界面显示的会话必须与正在运行的一致。
_Avoid_: 当前机器人、运行配置、组合、场景选择

**Capability Tier（能力档位）**:
机器人档案中每个接口的必需性分档；必需项缺失禁止建图与导航（仿真仍可启动），可选项缺失只禁用对应功能。
_Avoid_: 优先级、必需参数

**Interface Mapping（接口映射）**:
机器人档案中对标准接口（frame 与话题）到该机器人实际名字的映射；未声明项由平台默认值补齐。
_Avoid_: remap、话题别名

**Bringup（启动编排）**:
平台把一份 **Robot Profile**、一个 **World** 与若干 **Robot Params** 组装成一次仿真或导航启动的行为；机器人包不提供 launch。
_Avoid_: 启动脚本、launch 文件

**World（场地）**:
机器人运行的仿真场景文件，属于平台而非机器人包。
_Avoid_: 地图、场景包

**Map（地图）**:
某台机器人在某个 World 里建图产出的栅格地图，文件内自带 `robot` 与 `world` 标识，同时归属于该机器人与该场地。
_Avoid_: 场地、world

**Route（路线）**:
建立在唯一一张 Map 之上、按 map 坐标系编排的巡检点序列。
_Avoid_: 任务、点位表

## Relationships

- 一个 **Robot Bundle** 提供且只提供一份 **Robot Profile**，并通过 `package.xml` 的 `<export>` 声明其位置
- 平台不保存**机器人清单**：列表是 ament 索引的投影，卸载包即消失
- 一份 **Robot Profile** 引用零到多份 **Robot Params**（当前至少 Nav2 与 SLAM 两份）
- 一次 **Bringup** 消费一份 **Robot Profile**、一个 **World** 与其引用的 **Robot Params**
- **Robot Params** 只含调参，不含 frame 与话题名（这些归 **Interface Mapping**）
- 一台机器人（**Robot Profile**）可在多个 **World** 中建出多张 **Map**
- 一张 **Map** 只属于一台机器人，且只属于一个 **World**
- 一条 **Route** 只建立在一张 **Map** 之上，并记录该 **Map** 的标识
- 归属不匹配的 **Map** / **Route** 不得被加载或启动（见 ADR-0006）
- 任一时刻至多一个 **Session**；更换机器人或更换场地都走同一条停止序列并清空 TF 与地图缓存（见 ADR-0007、ADR-0009）
- 平台可在没有 **Session** 的状态下运行（只提供机器人列表、场地列表与选择入口）
- 地图列表按 **Session** 过滤，保存地图时归属由当前 **Session** 决定，不由用户填写

## Example dialogue

> **Dev:** "接入新机器人时，是不是连它的 world 一起打进包里？"
> **Domain expert:** "不。**World** 是场地，不随机器人走；**Robot Bundle** 只带 **Robot Profile** 和机器人自身资产，**Map** 是平台在该 **World** 里建出来的。"

## Flagged ambiguities

- "上传机器人" 曾被理解为网页上传 zip 解压即用 —— 已决议：只接受 **Robot Bundle**（ROS 包 + `colcon` 安装），网页上传后置为包装形态。
- "地图" 与 "场地" 曾被混用 —— 已决议：**World** 是 world 文件，**Map** 是建图产物。
- 平台代号 `chapt6` 是书章节名，不是产品名 —— 已决议：平台名 `bot`，仓库根与数据根 `~/bot`，工作空间 `~/bot/ws`。2026-12-10 已完成迁移；旧路径 `~/chapt6` 暂留为兼容软链，IDE 重开 `~/bot` 后即可删除。
