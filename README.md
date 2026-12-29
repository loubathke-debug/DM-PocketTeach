# DM-PocketTeach v1.4

> 双节点无线全达妙机械臂示教器 & 阻抗力控遥控终端（适配 **reBot B601-DM** 6+1 轴全达妙机械臂）

[![License: MIT](https://img.shields.io/badge/License-MIT-cyan.svg)](LICENSE)
[![PlatformIO](https://img.shields.io/badge/Build-PlatformIO-orange.svg)](https://platformio.org/)
[![ESP32](https://img.shields.io/badge/MCU-ESP32%20%2B%20ESP32--S3-blue.svg)](https://www.espressif.com/)

本项目灵感源自并致敬开源项目 [xiayip/reBot_Arm_HMI](https://github.com/xiayip/reBot_Arm_HMI)，在其基础上重构为 **全达妙 MIT 力控底座 + 双核无锁 7 页仪表盘示教器**。系统 1:1 融合实机标定的 10 参数重力回归、FFT 抑振阻尼、7 号柔顺夹爪三段软释放、加权 SE(3) 牛顿 CLIK、Catmull-Rom 平滑回放、关键路点编排（`WPT`）、掌上实时示波器（`SCOPE`）与中英双语 Web Studio（CSV/WPT 导出 + 参数热同步 + 浏览器 OTA）。

> **说明**：当前 v1.4 为完整软硬件功能封版；3D 打印手持外壳与底座固定盒设计文件（`.step` / `.stl`）将在后续迭代上传至 [`hardware/`](hardware/README.md) 目录。

---

## 目录

- [与原版对比亮点](#与原版对比亮点)
- [系统架构与多核并发设计](#系统架构与多核并发设计)
- [硬件清单与引脚接线](#硬件清单与引脚接线)
- [7 轴达妙电机参数与安全护栏](#7-轴达妙电机参数与安全护栏)
- [核心功能详解](#核心功能详解)
- [7 页仪表盘与按键速查](#7-页仪表盘与按键速查)
- [仓库目录结构](#仓库目录结构)
- [编译、单元测试与烧录指南](#编译单元测试与烧录指南)
- [什么时候烧录底座 / 什么时候烧录手持](#什么时候烧录底座--什么时候烧录手持)
- [适配你自己的机械臂参数](#适配你自己的机械臂参数)
- [后续计划 & 致谢](#后续计划--致谢)

---

## 与原版对比亮点

| 维度 | 原版基础方案 | DM-PocketTeach v1.4 |
|---|---|---|
| **底层控制模式** | 基础位置控制 | **120 Hz 全达妙 MIT 力位混合控制**（位置保持 + 零重力拖动 + 独立 `IMP+G` 柔顺阻抗） |
| **重力与摩擦补偿** | 粗略静态补偿 / 无 | **10 参数实机 URDF 重力回归** + `0.68×tanh` 破静摩擦 + 运动冻结积分 + **`0–500 g` 临时负载质量补偿** |
| **7 号夹爪控制** | 易猛闭 / 触发急停 | **1:1 移植实机 `MitGripperController`**（双向超前角限幅、0.35 Nm 恒力抓握、三段式软释放防弹飞） |
| **笛卡尔控制** | 基础雅可比微步 | **加权 SE(3) DLS CLIK (`W=diag(3,3,3,1,1,1)`) + `so3_exp/log` + 4 步阻尼牛顿微修**（`< 0.1 mm`） |
| **示教与回放** | 单一录播 | **双模示教**：20 Hz 连续轨迹（3 遍零相位平滑 + Catmull-Rom + 120 Hz 临界阻尼前馈无抖动）+ **16 点关键路点编排（`WPT`，支持 `JNT/LIN` 与夹爪动作）** + **倍速/原路倒放/循环** |
| **在线诊断与调参** | 无 | **掌上 30 Hz 实时示波器（`SCOPE` 页）** + 4 条故障黑匣子 + 单轴独立使能/失能 + 中英双语 Web Studio + 浏览器 OTA |
| **上位机兼容与安全** | 需手动断连 | **CAN 白名单硬禁 `0xFE`/`0xAA`**（绝不污染电机 Flash）、PC 上位机自动让权、失能可选恢复 `POS_VEL (2)`、三级温保 |

---

## 系统架构与多核并发设计

```mermaid
flowchart LR
    subgraph ARM["reBot B601-DM (7-DoF Damiao Arm)"]
        M1["J1-J3 DM4340 (0x01..0x03)"]
        M2["J4-J6 DM4310 (0x04..0x06)"]
        M3["J7 Gripper DM4310 (0x07 / RX 0x17)"]
    end

    subgraph BASE["Base Node: ESP32-WROOM-32 + SN65HVD230DR"]
        B0["Core 0: Wi-Fi / ESP-NOW RX<br/>g_rx_mux (单次事件 OR 累积防丢)"]
        B1["Core 1: 120 Hz 控制环<br/>TWAI 1Mbps CAN + 10参重力/负载<br/>+ 临界阻尼前馈 + 夹爪MIT + 看门狗"]
        B0 --> B1
    end

    subgraph HH["Handheld Node: ESP32-S3 N16R8 + ST7789 + EC11"]
        H_ISR["GPIO ISR: EC11 编码器<br/>g_enc_mux"]
        H_WIFI["Core 0: ESP-NOW RX<br/>g_telem_mux"]
        H1["Core 1: 1 kHz 输入 & 50-80 Hz TX<br/>SE(3) CLIK / 轨迹&WPT / LittleFS / NVS"]
        H0["Core 0: 15 Hz 纯只读 ui_render_task<br/>g_ui_mux(UiSnapshot) + g_scope_mux<br/>SPI DMA 推屏 + WS2812 RGB LED"]
        H_ISR --> H1
        H_WIFI --> H1
        H1 --> H0
    end

    ARM <-->|"1 Mbps Classic CAN"| B1
    B1 <-->|"ESP-NOW 自动配对<br/>Telem 157B @ 30Hz / Cmd 74B @ 30-80Hz"| HH
```

### 为什么这套多核架构零抖动、零死锁？
- **底座 (`ESP32-WROOM-32`)**：
  - Wi-Fi 回调与 120 Hz 主控环通过 `g_rx_mux` 自旋锁邮箱隔离；**单次边沿事件标志（`CMD_ONESHOT_FLAG_MASK`：急停、使能/失能、夹爪抓取/释放、保存折叠位等）与 `preset_id` 在邮箱内做 OR/保底累积**，彻底杜绝 30 Hz 心跳包在主控环消费前覆盖关键指令。
- **手持 (`ESP32-S3`)**：
  - **四把独立非嵌套自旋锁**（`g_enc_mux`、`g_telem_mux`、`g_scope_mux`、`g_ui_mux`），临界区内只做纯 RAM `memcpy`（`< 5 μs`），绝不嵌套加锁，**数学上无死锁可能**。
  - **严格核间职责隔离**：`LittleFS`、`Preferences (NVS)`、CLIK、回放/路点状态机与 ESP-NOW 发送全部独占 Core 1；Core 0 的 `ui_render_task`（8 KB 栈）仅从独占静态 `UiSnapshot` 渲染 320×240 精灵，32 ms 的 SPI 推屏全程无锁，彻底杜绝字符串撕裂、越界读与点动卡顿。

---

## 硬件清单与引脚接线

### 1. 物料清单 (BOM)

| 节点 | 核心器件 | 规格说明 |
|---|---|---|
| **底座节点 (Base)** | ESP32-WROOM-32 开发板 | 240 MHz 双核，4 MB Flash |
| **底座 CAN 收发器** | SN65HVD230DR 模块 | 3.3 V 供电，1 Mbps Classic CAN（注意总线终端 120 Ω 匹配） |
| **手持终端 (Handheld)** | ESP32-S3-DevKitC-1 (N16R8) | 16 MB Flash + 8 MB OPI PSRAM（PSRAM 用于 5 分钟示教缓存） |
| **手持彩屏** | 2.4" ST7789 IPS LCD | 240×320 分辨率，SPI 接口，无触摸 |
| **手持交互** | EC11 旋转编码器（带按压） + 轻触按键 K0 | 旋钮负责选择与无级调节，K0 负责切页/返回/双击急停 |

### 2. 底座节点接线 (`firmware_base`)

| ESP32-WROOM-32 引脚 | 连接目标 | 说明 |
|---|---|---|
| `GPIO 21` | SN65HVD230 `CTX / TXD` | TWAI CAN 发送 |
| `GPIO 22` | SN65HVD230 `CRX / RXD` | TWAI CAN 接收 |
| `3V3` / `GND` | SN65HVD230 `VCC / GND` | 3.3 V 供电，并与机械臂 CAN 接口共地 (`GND`) |
| 收发器 `CANH / CANL` | 机械臂 CAN 总线 `CANH / CANL` | 1 Mbps Classic CAN |

> **安全警示**：**严禁将机械臂 24 V 主电源直连 ESP32 或 CAN 收发器！** 底座由独立 5 V USB 供电，仅通过 `CANH / CANL / GND` 挂接 CAN 总线。

### 3. 手持终端接线 (`firmware_handheld/include/pins_s3.h`)

| 功能分组 | 信号名 | ESP32-S3 GPIO | 备注 |
|---|---|---|---|
| **ST7789 彩屏** | `SCLK` | `GPIO 12` | SPI2 40 MHz |
| | `MOSI (SDA)` | `GPIO 11` | 3-wire SPI |
| | `RST` | `GPIO 13` | 硬件复位 |
| | `DC` | `GPIO 9` | 数据/命令选择 |
| | `CS` | `GPIO 10` | 片选 |
| | `BLK` | `GPIO 8` | PWM 背光控制 |
| **EC11 编码器** | `ENC_A` | `GPIO 4` | 内部上拉，双边沿中断 |
| | `ENC_B` | `GPIO 5` | 内部上拉，双边沿中断 |
| | `ENC_PUSH` | `GPIO 6` | 内部上拉，短按确认 / 长按快捷 |
| **独立功能键** | `KEY_K0` | `GPIO 7` | 内部上拉，短按切页 / 双击或长按急停 |
| **状态灯** | `RGB LED` | `GPIO 48` | 板载 WS2812（无需外接） |

---

## 7 轴达妙电机参数与安全护栏

默认配置 1:1 对齐实机 **reBot B601-DM**（详见 [`arm_config.h`](firmware_base/include/arm_config.h)）：

| 轴 | 型号 | TX (MIT) | RX Master ID | 量程 (P / V / T) | 方向 `dir` | 零点偏置 (rad) | 原始软限位 (rad) | 特殊属性 |
|---|---|---|---|---|---|---|---|---|
| **J1** | DM4340 | `0x01` | `0x0B` | 12.5 / 8.0 / 28.0 | `+1` | `-0.0322` | `[-3.1400, +1.9659]` | 底座旋转（重力硬锁 0） |
| **J2** | DM4340 | `0x02` | `0x0C` | 12.5 / 8.0 / 28.0 | `+1` | `-1.5429` | `[-1.5700, +1.1500]` | 大臂主承重 |
| **J3** | DM4340 | `0x03` | `0x0D` | 12.5 / 8.0 / 28.0 | `+1` | `-1.6535` | `[-1.8000, +0.7600]` | 小臂承重 |
| **J4** | DM4310 | `0x04` | `0x0E` | 12.5 / 30.0 / 10.0 | `+1` | `+3.1043` | `[-6.0000, -1.5700]` | 上电自动锁定 ±2π 跨圈分支 |
| **J5** | DM4310 | `0x05` | `0x0F` | 12.5 / 30.0 / 10.0 | **`-1`** | `+0.0711` | `[-1.8200, +1.3900]` | 反向安装 |
| **J6** | DM4310 | `0x06` | `0x10` | 12.5 / 30.0 / 10.0 | `+1` | `+1.5613` | 连续旋转 | 无硬限位 |
| **J7** | DM4310 | `0x07` | **`0x17`** | 12.5 / 30.0 / 10.0 | `-1` | `+7.1056` | `[+1.4052, +7.1056]` | 仅用 MIT，绝不写 `0x7FF` |

### 强制安全机制（不会影响 PC 上位机与电机 Flash）
- **CAN 发送白名单 (`damiao::validate_can_tx`)**：硬件层强制拦截 **`0xFE`（写零点）**、**`0xAA`（写 Flash）** 及 **对 7 号电机发送 `0x7FF`**；使能时仅临时写 J1~J6 RAM `RID=10 = 1 (MIT)`，断电自动恢复电机原有 Flash 配置。
- **PC 上位机自动让权**：监听到总线 `0x01..0x07` 主机发帧立即自动退入 `LISTEN_ONLY` 只读副屏模式；可选开启 `DIS -> POS_VEL`，失能后自动将 J1~J6 RAM 恢复为 `POS_VEL (2)`，无缝切回 ROS 2 / PC 面板。
- **不提供 `[0,0,0,0,0,0]` 归零预设**：避免 90° 姿态拉扯线缆，改用安全 **`OBS` 观测位** 与可现场保存的 **`FOLD` 自定义折叠收纳位**。
- **三级温保 + 方向感知硬限位 + 蜂蜜缓降急停**：110°C 预警 → 125°C 暂停新任务并引导回 `FOLD` → 140°C 高阻尼软停；故障自动写入 4 条黑匣子环供手持端排查。

---

## 核心功能详解

1. **四种核心控制模式（均基于 120 Hz MIT 实时闭环）**
   - **`HOLD`（刚性悬停 / 跟踪）**：FFT 标定 `TRACK_KP/KD` + 95% 重力前馈 + `0.68×tanh` 破静摩擦 + 仅静止生效的悬停积分器。
   - **`ZERO-G`（零重力拖动）**：默认 `84%` 重力补偿（可热调 `0%–95%`）+ 关节虚拟软限位气垫墙，手感轻巧、松手不漂移。
   - **`IMP+G`（柔顺阻抗模式）**：95% 重力补偿 + 低刚度等阻尼比缩放（`kp × scale`, `kd × √scale`）+ 45% 同向摩擦辅助；可在 `CTRL` 底部滑条热调 **`50%–300%`**（默认 `160%`，NVS 记忆），手推明显让位、松手温柔弹回原位。
   - **`SOFT_ESTOP`（蜂蜜缓降急停）**：清零 `kp`、保留 `85%` 高阻尼与 `60%` 轻重力托举，防止急停重砸桌面。
2. **末端临时负载质量补偿（`0–500 g`）**
   - 考虑到行星减速机静摩擦较大（J2/J3 为 `0.91 / 1.18 Nm`），未采用易被摩擦污染的 3 姿态静态辨识，而是采用稳健的**已知负载克数输入**：在 `CTRL` 底部滑条第 3 档设置 `0–500 g`，底座通过精确 TCP 雅可比叠加重力前馈并同步扣除 `tau_ext` 残差，抓取重物不坠臂、不误报碰撞。
3. **无抖动连续示教（`TRAJ`）+ 倍速 / 倒放 / 循环**
   - 20 Hz 录制至 8 MB PSRAM（最长 5 分钟），支持先 `SAFE REPLAY` 试播再决定 `SAVE RAM` 写入 16 槽位 CSV（覆盖已有槽位需二次确认）。
   - 停止录制与读取 CSV 时自动执行 **3 遍零相位高斯平滑** 消除采样拍频与手抖；回放采用 **Catmull-Rom C1 三次样条** + 底座 **120 Hz 临界阻尼速度前馈跟踪器**（`ωn=16 rad/s` + `10/18 rad/s²` 加速度护栏），彻底杜绝抖动卡顿。
   - 支持 **`SPD 0.5x / 1.0x / 1.5x`**、**`DIR FWD / REV`（原路倒放）**、**`LOOP 1x / 3x / 5x / INF`** 循环测试。
4. **关键路点编排（`WPT` + 夹爪动作序列）**
   - 最多录制 16 个关键姿态，每点独立设定夹爪动作（`KEEP / OPEN / GRASP / SOFT_REL`）与轨迹段类型（`JNT` S-Curve+ZVD 或 `LIN` 笛卡尔 SE(3) 测地线直线），独立保存为 `/wpt_01.csv`..`/wpt_16.csv`，长按 `SAVE WPT` 可逐点撤销或删槽。
5. **掌上实时示波器（`SCOPE`）**
   - 30 Hz、200 点环形缓存（~6.7 s 窗口），支持 `J1~J6` 切换 **`POS DES/ACT`**（期望 vs 实测双曲线）、**`ERR (mrad)`**、**`TAU_EXT (Nm)`**（带红色碰撞阈值虚线）与 **`LIVE / FREEZE`** 冻结。
6. **中英双语 Web Studio + 浏览器 OTA**
   - 进入 `SYS -> WEB STUDIO (OTA)` 自动先 3 次失能机械臂再开启热点 **`DM-PocketTeach`**（密码 **`12345678`**），浏览器打开 `http://192.168.4.1`（右上角中/英切换）：
     - 下载/删除 16 槽位 `[TRAJ]` 与 `[WPT]` CSV；
     - 在线编辑 10 重力基参数、碰撞灵敏度、Payload 负载、自定义 `FOLD` 姿态、`DIS->POS_VEL`，保存重启后自动通过 `ConfigPacket` 无线同步至底座；
     - 浏览器直接上传手持端 `firmware.bin` 无线 OTA 升级（适合装好外壳后免拆线更新）。

---

## 7 页仪表盘与按键速查

| 全局按键 | 作用 |
|---|---|
| **`K0` 短按** | 循环切换 7 页（`MON → CTRL → JOG → CART → TEACH → SCOPE → SYS`）；编辑态下退出编辑并保存 |
| **`K0` 双击 / 长按 (0.75 s)** | **全局急停**（立即触发蜂蜜缓降软停） |
| **旋钮转动** | 移动光标；编辑态下实时调节参数或驱动机械臂 |

| 页面 | 短按旋钮 (`PUSH`) | 长按旋钮 (`0.55 s`) |
|---|---|---|
| **0. `MON`（监控）** | 直达对应关节的 `JOG` 点动 | **单关节（J1~J7）独立使能 / 失能** |
| **1. `CTRL`（总控）** | 执行 `ENABLE / DISABLE / HOLD / ZERO-G / IMP+G / OBS / FOLD / RESET` 或进入底部滑条编辑 | 停在 `FOLD`：**保存当前姿态为自定义折叠位**；停在底部滑条：在 **`ZERO-G 重力` / `IMP+G 刚度` / `TCP 负载 (0-500g)`** 三档间切换 |
| **2. `JOG`（点动）** | 进入/退出 J1~J6 或夹爪无级点动；或触发 `FULL OPEN / GRASP / SOFT REL` | 左栏机械臂 `J1` ↔ 右栏夹爪 `GRIP` 秒切 |
| **3. `CART`（笛卡尔）** | 进入/退出 `X/Y/Z/Rx/Ry/Rz` 加权 SE(3) CLIK 运动；或切换步长（`2/5/10 mm`） | — |
| **4. `TEACH`（示教）** | 选槽位 / 切换 `SPD` `DIR` `LOOP` / 执行 `RECORD` `SAVE` `PLAY` `DELETE`（`WPT` 下为 `ADD POSE` `PT ACTION` `RUN SEQ` `SAVE WPT`） | 停在顶卡 `S01`：**切换 `TRAJ` 连续 ↔ `WPT` 路点**；`WPT` 停在 `PT ACTION`：切 **`JNT / LIN`**；`WPT` 停在 `SAVE WPT`：**弹出末点 / 删除槽位**；其余区域：**原地一键开关 `ZERO-G`** |
| **5. `SCOPE`（示波器）** | 切换监控轴 `J1~J6`、通道（`POS / ERR / TAU_EXT`）及 `LIVE / FREEZE` | — |
| **6. `SYS`（系统）** | 切换主题（Obsidian Cyan / Braun Studio）、开关 `DIS->POS_VEL`、查看故障黑匣子、进入 Web Studio | 快捷发送全轴 **`0xFB` 清错** |

---

## 仓库目录结构

```text
.
├── firmware_base/                 # 底座 ESP32-WROOM-32 固件 (120 Hz CAN + MIT)
│   ├── platformio.ini
│   ├── include/
│   │   ├── arm_config.h           # [共享] 7 轴电机、增益、限位与预设位
│   │   ├── espnow_packets.h       # [共享] v1.4 ESP-NOW 协议结构体 (<=250B)
│   │   ├── damiao_protocol.h      # 达妙编解码、CAN 白名单、J4 跨圈分支锁定
│   │   ├── gravity_model.h        # 10 参数重力回归 + TCP 负载补偿 + 外力矩残差
│   │   ├── gripper_mit.hpp        # 7 号夹爪 MitGripperController (1:1 对齐实机)
│   │   └── motion_engine.h        # S-Curve+ZVD、五次 Hermite、三级温保、看门狗
│   └── src/
│       ├── main.cpp               # 120 Hz 主控环、临界阻尼前馈、ESP-NOW 邮箱
│       ├── damiao_protocol.cpp
│       ├── gravity_model.cpp
│       └── motion_engine.cpp
├── firmware_handheld/             # 手持 ESP32-S3 固件 (双核 7 页 UI + CLIK + Web Studio)
│   ├── platformio.ini
│   ├── include/
│   │   ├── arm_config.h           # [共享] 与底座保持完全一致
│   │   ├── espnow_packets.h       # [共享] 与底座保持完全一致
│   │   ├── pins_s3.h              # ST7789 + EC11 + K0 引脚定义
│   │   ├── kinematics_clik.h      # URDF 正运动学、SE(3) 加权牛顿 CLIK、测地线插值
│   │   └── teach_types.h          # Waypoint 路点与 ScopeRing 示波器环
│   └── src/
│       ├── main.cpp               # Core 1 控制/录制/回放/WebAP + Core 0 纯读渲染
│       └── kinematics_clik.cpp
├── tests/
│   └── test_control_core.cpp      # 8 组主机 C++ 核心单元测试 (无需硬件)
├── scripts/
│   ├── sim_damiao_7dof.py         # SocketCAN 7 轴仿真器 (支持离线联调)
│   └── sync_from_pc.py            # 从 PC real_gravity_base.json 导出 C++ 重力参数
├── hardware/                      # 3D 打印外壳 / 硬件文件目录（后续版本上传）
├── CHANGELOG.md
├── LICENSE                        # MIT License
└── README.md
```

---

## 编译、单元测试与烧录指南

### 前置环境
- [PlatformIO CLI](https://platformio.org/install/cli)（推荐 Python 3 + `pip install platformio`）
- `g++`（支持 C++17，用于运行主机单元测试）

### 1. 运行 8 组 C++ 离线单元测试（推荐每次改算法前先跑）

```bash
g++ -std=c++17 -O2 -Wall -Wextra \
  -Ifirmware_base/include -Ifirmware_handheld/include \
  tests/test_control_core.cpp \
  firmware_base/src/damiao_protocol.cpp \
  firmware_base/src/gravity_model.cpp \
  firmware_base/src/motion_engine.cpp \
  firmware_handheld/src/kinematics_clik.cpp \
  -o /tmp/test_control_core && /tmp/test_control_core
```

### 2. 烧录底座 (`ESP32-WROOM-32`)

```bash
cd firmware_base
pio run -t upload --upload-port /dev/ttyUSB0
```

### 3. 烧录手持端 (`ESP32-S3-DevKitC-1`)

```bash
cd firmware_handheld
pio run -t upload --upload-port /dev/ttyACM0
```

> **常见问题**：如果上传报错 `Could not open /dev/ttyUSB0 ... Resource temporarily unavailable`，说明另一个终端正在运行 `pio device monitor` 占用串口，先按 `Ctrl+C` 关闭串口监视器再烧录即可。

---

## 什么时候烧录底座 / 什么时候烧录手持

两块板子通过 ESP-NOW 独立运行，日常二次开发只需按改动范围烧录对应节点：

| 你改动了什么 | 需要烧录哪块板子 |
|---|---|
| 仅改了 **界面 UI、配色、按键、笛卡尔 CLIK、示教/路点、示波器、Web Studio**（`firmware_handheld/src/*`） | **只烧手持端**（USB 或直接通过 Web Studio 网页 OTA 上传 `firmware.bin`） |
| 仅改了 **控制增益、重力参数、摩擦前馈、夹爪控制、看门狗、CAN 协议**（`firmware_base/src/*`） | **只烧底座** |
| 改了 **双板共享头文件**（`espnow_packets.h` 或 `arm_config.h`） | **底座 + 手持端必须同时重烧！**（防止 ESP-NOW 结构体长度不匹配导致丢包） |

---

## 适配你自己的机械臂参数

如果你不是同款 `reBot B601-DM`，或重装了机械臂零点/连杆，按以下 3 处修改即可适配：
1. **电机 ID、方向、偏置与软限位**：修改双板同步的 `arm_config.h` 中 `ARM_JOINTS[7]` 与夹爪标定常量，然后双板重烧。
2. **10 参数重力模型**：
   - 运行 `python3 scripts/sync_from_pc.py path/to/real_gravity_base.json` 生成 C++ 数组贴入 `firmware_base/src/gravity_model.cpp`；
   - 或直接连上 **Web Studio (`http://192.168.4.1`)** 在网页端粘贴 10 个参数，保存重启后自动无线同步至底座 NVS（免重烧）。
3. **URDF 连杆几何**：若臂长不同，同步修改 `firmware_base/src/gravity_model.cpp` 与 `firmware_handheld/src/kinematics_clik.cpp` 中的 `URDF_JOINTS` 与 `P_LINK6_TCP`。

---

## 后续计划 & 致谢

- **Roadmap (v2.0 硬件产品化与体验打磨)**：
  - [x] **M3 物理一致全量动力学前馈 (`C3_m3_full`)**：底座 ESP32 原生 6 轴递归牛顿-欧拉 (RNE) + 共享转子惯量 `Ia·ddq` + 双向负载相关摩擦 + J2/J3 `SettleMicroIntegrator` 破静摩擦回撤 + 动态 TCP 负载惯量 + 低空桌面自动抬臂
  - [x] **Stack-chan 风格 `FACE` 表情页与 30 秒空闲全屏屏保**：实时联动机械臂状态（零重力/回放/超温/急停/离线），任意操作安全唤醒且 `2xK0` 急停始终直通
  - [x] **插件转接底板（Carrier PCB）**：手持端与底座端双层免费打样载板已定型（外置 2 节 18650 5V/2A Type-C 电池包直插供电，零待机功耗）
  - [x] **参数化 3D 打印外壳**：已上传手持端与底座盒全套 `.step` / `.stl` / `.glb` 及 Build123d 源码至 [`hardware/`](hardware/README.md)
  - [ ] **自动息屏省电**：5 分钟无操作自动调暗 `PIN_TFT_BLK` PWM 背光，转动旋钮或按键瞬间唤醒
  - [ ] 补充实机界面截图、外壳装配图与零重力/路点抓放演示 GIF
- **致谢**：
  - 项目设计与示教交互理念致敬 [xiayip/reBot_Arm_HMI](https://github.com/xiayip/reBot_Arm_HMI)。
  - 彩屏图形渲染基于 [LovyanGFX](https://github.com/lovyan03/LovyanGFX)。
- **开源协议**：本项目采用 [MIT License](LICENSE) 开源。
