# Hardware & Enclosure (DM-PocketTeach v2.0 硬件与外壳)

本目录存放 **DM-PocketTeach v2.0** 的全套结构与硬件设计文件：

- **手持终端 3D 打印外壳（下方掌机式）**：[`enclosure/handheld/`](enclosure/handheld/)（`.step` + `.stl` + 参数化源码 [`build_handheld_enclosure.py`](enclosure/build_handheld_enclosure.py)）
- **底座 CAN 桥接盒 3D 打印外壳**：[`enclosure/base/`](enclosure/base/)（`.step` + `.stl` + 参数化源码 [`build_base_enclosure.py`](enclosure/build_base_enclosure.py)）
- **定制转接底板（Carrier PCB）**：嘉立创 EDA 专业版工程（`.epro` / Gerber，均在 `10 × 10 cm` 免费打样范围内）

---

## 1. v2.0 硬件规格与引脚约定（已定型打样）

### 手持转接板（`DM-PocketTeach_Handheld`，`91.0 × 43.0 mm`，4×M3 孔距 `85 × 37 mm`）
- **正面（TopLayer）**：直插 **2.4" ST7789 + EC11 + K0 一体屏模块**（`U1: 1×12P 2.54mm` 排母）。
- **背面（BottomLayer）**：
  - 直插 **ESP32-S3-DevKitC-1 N16R8**（`U2 + U3: 2×22P`，行距 `25.40 mm`，Type-C 朝左、右侧 `X=61.5..72.0 mm` 全层天线净空）。
  - 直插 **GY-BMI160 6 轴 IMU 陀螺仪模块**（`CN1: 1×7P`，I2C 地址 `0x68`：`VIN → +5V`，`3V3 ↔ CS (IMU_3V3)`，`SAO → GND`，`SCL → GPIO 1`，`SDA → GPIO 2`）。
- **供电方式**：外置 **2 节 18650 5V/2A 3000 mAh Type-C 锂电池包**（`19 × 37 × 70 mm`，自带保护板、4 格电量灯与 Type-C 充/放口）。电池线从左下穿出直接插拔 ESP32-S3 左侧 Type-C 口实现 **插上开机、拔下零待机功耗关机**，板上无需额外充电/开关电路。
- **自动息屏省电（v2.0 固件计划）**：复用已有 `PIN_TFT_BLK (GPIO 8)` PWM 背光通道，5 分钟无操作自动调暗，动旋钮立即唤醒。

### 底座转接板（`DM-PocketTeach_Base`，`65.0 × 54.0 mm`，4×M3 孔距 `58 × 47 mm`）
- **全部器件正面直插（TopLayer）**：
  - **30 脚 Type-C 版 ESP32-WROOM-32**（`U1 + U2: 2×15P`，行距 `25.40 mm`，Type-C 朝左、右侧 `X=47..63 mm` 全层天线净空）。
  - **SN65HVD230DR 3.3V CAN 收发模块**（`U5: 1×4P`，`GPIO 21 → TX`，`GPIO 22 → RX`，`3V3 → 3.3V`，`GND → GND`）。
  - **CAN 共地排针**（`U4: 1×2P GND`，丝印标注 `NO 24V!`）。

---

## 2. 3D 打印外壳文件清单与打印参数

两套外壳均基于 **Build123d (OpenCASCADE B-Rep 内核)** 生成，全部零件均通过 B-Rep 合法性检查与流形水密校验（`watertight=True`），且专门面向 **FDM 免支撑打印** 优化：

### 手持端外壳（`97.1 × 89.5 × 37.3 mm`）
| 文件 | 说明 | 推荐打印摆放 | 是否需要支撑 |
|---|---|---|---|
| `handheld_front_shell.stl` | 前壳（含防反光阶梯屏窗、遮挡金色 FPC、EC11/K0 孔、掌托防滑槽、6 颗 M3 自攻柱） | **正面朝下平放** | 无需支撑 |
| `handheld_back_shell.stl` | 后壳（含 S3 双 Type-C 槽、电池出线口、右侧直充口、散热格栅、1.8 mm 电池门法兰） | **背面朝下平放** | 无需支撑 |
| `handheld_battery_door.stl` | 背面可拆电池门（含左侧卡舌、4 格电量 LED 窗、右侧 M3 锁紧耳） | **外表面朝下平放** | 无需支撑 |
| `handheld_pcb_spacer_9mm.stl` | 屏幕板与转接板之间的 `9.0 mm` 垫套（**打印 4 颗**，也可用成品 M3×9 尼龙柱替代） | **立放** | 无需支撑 |
| `handheld_assembly.step` | 完整装配件（SolidWorks / FreeCAD / Onshape / Bambu Studio 通用） | — | — |

### 底座盒外壳（`71.0 × 60.0 × 28.2 mm`，含两侧 M3 桌面固定耳宽 `88 mm`）
| 文件 | 说明 | 推荐打印摆放 | 是否需要支撑 |
|---|---|---|---|
| `base_bottom_shell.stl` | 底座下壳（含 4.5 mm 焊脚净空、4 颗 M3 自攻柱、Type-C/CAN/GND 开槽、桌面固定耳） | **底面朝下平放** | 无需支撑 |
| `base_top_lid.stl` | 底座上盖（含 4 颗压板套筒、散热格栅、L 形 CAN 端子与 120 Ω 跳线帽维护窗） | **顶面朝下平放** | 无需支撑 |
| `base_assembly.step` | 完整装配件 | — | — |

### 推荐切片与五金紧固件（适配 M3 自攻丝）
- **材料**：PLA / PETG（推荐 PETG，韧性更好、自攻丝咬合更牢不易裂柱）。
- **层高 / 墙数 / 填充**：`0.20 mm` 层高、**3 圈外墙（Wall Loops = 3）**（保证 Ø2.65 mm 自攻孔周围有足够实心壁厚）、`20%` Gyroid 填充、**无需支撑**。
- **M3 自攻丝清单**：
  - 手持端上半截（4 颗）：**`M3 × 25 ~ 28 mm`**（从后壳沉孔穿过转接板、9 mm 垫套、屏幕板，拧入前壳自攻柱）
  - 手持端下半截掌托（2 颗）：**`M3 × 25 ~ 28 mm`**
  - 手持端电池盖（1 颗）：**`M3 × 6 ~ 8 mm`**
  - 底座盒合盖（4 颗）：**`M3 × 18 ~ 20 mm`**（从顶盖穿过底座 PCB 拧入底壳自攻柱）

---

## 3. PCB 到货后如何 5 秒微调尺寸重出模型？

嘉立创两块板子寄到、焊好排母并把屏幕 / ESP32 / 电池实际插合后，拿尺子量一下实测厚度（比如 `HEADER_GAP_MM` 或 `S3_BACK_HEIGHT_MM`），只需打开对应脚本最顶部的 **【可调参数区】** 改 1 行数字，执行以下命令即可瞬间重新生成全套 `.step`、`.stl` 与校验剖面图：

```bash
# 重新生成手持端外壳
~/.cache/gemcad/venv/bin/python hardware/enclosure/build_handheld_enclosure.py

# 重新生成底座盒外壳
~/.cache/gemcad/venv/bin/python hardware/enclosure/build_base_enclosure.py
```

在 Ubuntu 上可直接用 **Blender**（`File → Import → STL`）或 **Bambu Studio / OrcaSlicer / FreeCAD** 打开 `.stl` / `.step` 查看与切片打印。
