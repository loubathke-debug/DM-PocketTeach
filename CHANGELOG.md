# Changelog

All notable changes to **DM-PocketTeach** are documented in this file.

## [v1.4.0] - 2026-12-19

### Added
- **多核并发安全架构升级**：
  - 手持端引入四把独立非嵌套自旋锁（`g_enc_mux`、`g_telem_mux`、`g_scope_mux`、`g_ui_mux`）与 Core 1 → Core 0 原子 `UiSnapshot` 快照，Core 0 `ui_render_task` 严格纯只读渲染，消除字符串撕裂与跨核竞态。
  - 底座 ESP-NOW 邮箱新增单次边沿事件 OR 累积机制（`CMD_ONESHOT_FLAG_MASK`）与 `preset_id` 保底，杜绝高频心跳包覆盖急停/使能/夹爪等瞬态指令。
- **回放倍速、原路倒放与循环测试**：`TEACH` 页支持 `SPD 0.5x/1.0x/1.5x`、`DIR FWD/REV`、`LOOP 1x/3x/5x/INF`，多轮循环自动平滑 `APPROACH` 衔接并受 `>=125°C` 二级温保保护。
- **关键路点编排（`WPT` 模式）**：支持最多 16 个关键姿态录制、逐点配置夹爪动作（`KEEP / OPEN / GRASP / SOFT_REL`）与轨迹类型（`JNT` S-Curve+ZVD / `LIN` SE(3) 测地线直线），独立存盘为 `/wpt_01.csv`..`/wpt_16.csv`，长按 `SAVE WPT` 可逐点撤销或删槽。
- **掌上实时示波器（`SCOPE` 第 6 页）**：30 Hz、200 点环形缓存，支持 `J1~J6` 任意轴切换 `POS DES/ACT` 双曲线、`ERR (mrad)`、`TAU_EXT (Nm)`（带碰撞阈值红虚线）与 `LIVE / FREEZE` 冻结。
- **末端临时负载质量补偿（`0–500 g`）**：`CTRL` 页第 3 档滑条与 Web Studio 支持调节附加质量，底座通过精确 TCP 雅可比叠加重力前馈并同步修正碰撞外力矩残差。
- **Web Studio 升级**：中英双语切换，新增 `[WPT]` 路点 CSV 下载/删除与 Payload 质量配置。

### Fixed
- **彻底根治连续轨迹回放抖动卡顿**：移除底座 `TRAJ_PLAY` 中对无线抖动敏感的短周期递归五次 Hermite，改用 120 Hz 无条件稳定临界阻尼速度前馈跟踪器（`ωn=16 rad/s` + 物理加速度护栏），配合手持端 3 遍零相位高斯平滑与 Catmull-Rom C1 三次样条插值。

## [v1.3.0] - 2026-12-19

### Added
- 独立 `IMP+G` 柔顺阻抗模式与 `50%–300%` 等阻尼比在线热调（默认 `160%`，NVS 持久）。
- 自定义安全 `FOLD` 折叠收纳位（移除易扯线的 `[0,0,0,0,0,0]` 零点预设）。
- 三级温度保护（110°C 预警 / 125°C 暂停新任务 / 140°C 急停）、方向感知硬限位、4 条故障黑匣子、`MON` 页单轴独立使能/失能。
- 失能可选自动恢复 J1~J6 临时 RAM 为 `POS_VEL (2)`，无缝衔接 PC ROS 2 / 控制面板。
- 中英双语 Web Studio（CSV 导出、底座参数无线热同步、手持端浏览器 OTA）。
- 双核 UI/控制解耦（Core 0 15 Hz 刷屏 + Core 1 1 kHz 输入与 50~80 Hz 发包）与动态加速度点动步长。

## [v1.2.0] - 2026-12-19

### Added
- 1:1 移植实机验证的 7 号夹爪 `MitGripperController`（彻底修复初版夹爪猛闭与误触发 E-STOP）。
- 严格 CAN 发送白名单（硬拦截 `0xFE`/`0xAA`/J7 模式写）、`0x33/0x55` 寄存器应答过滤、`0xFF` 温度毛刺过滤、J4 ±2π 跨圈分支锁定。
- 加权 SE(3) CLIK + 4 步阻尼牛顿微修（`< 0.1 mm`）与 10 参数实机重力回归模型。
