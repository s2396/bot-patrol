# 平台 4 包 + robots/ 资产，数据根改为 ~/bot

包名此前等于机器人名（`fishbot_description`、`fishbot_patrol`），导致第二台机器人无处安放，且 `fishbot_patrol` 装的是与机器人无关的巡检能力。故决定重排为：平台包 `patrol_console`（HTTP + Web + 网关 + 档案校验）、`patrol_bringup`（全部 launch）、`patrol_missions`（巡检状态机/录点/语音）、`patrol_interfaces`（`SpeechText` 等契约）；机器人包统一 `<id>_robot`，物理路径 `ws/src/robots/<id>/`。仓库根即数据根，改为 `~/bot`；工作空间 `chapt6_ws` 改为 `ws`。

**Considered Options:** A 只改两个包名、不拆 interfaces、不建 `robots/`（改动小但资产与平台仍混在 `src/` 顶层）；B 仅改文案不改包名（等于不解决）；C 4+1 结构（选中）。

**Consequences:** 影响面约 85 处 `fishbot` 与 42 处 `chapt6` 路径引用；改名后 `install/` 必须清理重建，外部脚本、systemd、笔记里写死的路径全部失效。收益是新增机器人不再触碰任何平台包。
