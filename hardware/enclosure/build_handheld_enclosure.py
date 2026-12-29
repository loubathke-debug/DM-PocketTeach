#!/usr/bin/env python3
"""
DM-PocketTeach v2.0 — Handheld Console Enclosure (Bottom-Grip Style)
Parametric B-Rep CAD generator using Build123d (OpenCASCADE kernel).

设计要点：
  1. 方案 A（下方掌机式）：外廓 97.0 × 89.2 × 36.0 mm，整机重心稳、18650 电池远离 Wi-Fi 天线。
  2. 全程支持免支撑 3D 打印（前壳面朝下、后壳背朝下、电池盖平放、垫片立放）。
  3. 适配 M3 自攻丝（预留 Ø2.65 mm FDM 自攻导向孔 + 背壳 M3 沉头通孔）。
  4. 等嘉立创 PCB 到货实测叠层厚度后，只需修改下方【可调参数区】数字，重跑脚本 5 秒刷新 .step / .stl！

运行方式：
  ~/.cache/gemcad/venv/bin/python build_handheld_enclosure.py
"""

from pathlib import Path
import math
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from build123d import (
    Align, Axis, Box, Compound, Cylinder, GeomType, Locations, Mode, Plane,
    Pos, Rot, Vector, BuildPart, BuildSketch, RectangleRounded, SlotOverall,
    extrude, fillet, chamfer, export_step, export_stl
)

# =============================================================================
# 【可调参数区】实测 PCB / 排母到货后，只改这里即可联动刷新全部零件 (单位: mm)
# =============================================================================
# 1. 屏幕一体板 & 手持转接板 (坐标系原点: 屏幕 PCB 左下角正面 Z = 0)
PCB_W               = 91.0     # 屏幕板 / 转接板宽 (X: 0 .. 91)
PCB_H               = 43.0     # 屏幕板 / 转接板高 (Y: 0 .. 43)
PCB_FIT_MARGIN      = 0.65     # 单边装配余量 (适配 91.13 x 43.82 实板 + FDM 收缩)
SCREEN_PCB_T        = 1.6      # 屏幕板板厚
CARRIER_PCB_T       = 1.6      # 嘉立创手持转接板板厚
HEADER_GAP_MM       = 11.2     # 两块板真实排针(2.5mm)+排母(8.5mm)间距 (到货实测后微调)
S3_BACK_HEIGHT_MM   = 16.5     # 转接板背面到 S3 屏蔽罩/Type-C 最高点 (2.5+8.5+1.6+3.5+余量)
BACK_EXTRA_CLEAR_MM = 2.2      # 背面额外安全余量 (同时确保电池顶部与前壳止口留足 >=1.5mm 间隙)

# 2. 正面屏幕、旋钮、按键精确位置 (来自实拍钢尺测量)
LCD_FRAME_Z_MM      = 4.0      # 屏幕白色边框高出屏幕 PCB 正面高度
LCD_CLEAR_Z_MM      = 0.3      # 前壳内壁到屏幕玻璃的安全间隙
LCD_WIN_X0, LCD_WIN_X1 = 8.5, 58.5    # 屏幕显示窗 X (精确遮住 X=59..63.5 金色 FPC 排线!)
LCD_WIN_Y0, LCD_WIN_Y1 = 3.0, 40.0    # 屏幕显示窗 Y
EC11_X, EC11_Y      = 80.0, 33.0      # EC11 旋钮中心
EC11_HOLE_DIA       = 16.8            # Ø15mm 铝帽 + 单边 0.9mm 顺滑间隙
K0_X, K0_Y          = 78.0, 11.5      # K0 轻触键中心
K0_HOLE_DIA         = 8.6             # Ø6mm 按键帽 + 单边 1.3mm 间隙

# 3. 2 节 18650 5V 3000mAh 蓝色锂电池包 (19 x 37 x 70 mm)
BAT_L               = 70.0
BAT_W               = 37.0
BAT_T               = 19.0
BAT_TOL             = 1.2             # 电池仓三向防卡余量

# 4. 外壳壁厚、分模面、M3 自攻丝参数
WALL_XY             = 2.4             # 四周侧壁厚
WALL_FRONT          = 2.2             # 前面板厚
WALL_BACK           = 2.4             # 后背板厚
CORNER_R            = 4.5             # 外壳四角大圆角 (握持不硌手)
LIP_H               = 1.5             # 前后壳子母止口高度
LIP_W               = 1.1             # 子母止口壁厚
LIP_TOL             = 0.25            # FDM 止口配合间隙

M3_SELF_TAP_DIA     = 2.65            # M3 塑料自攻丝底孔 (PLA/PETG 咬合最紧不裂柱)
M3_CLEAR_DIA        = 3.4             # M3 螺丝过孔
M3_HEAD_CBORE_DIA   = 6.2             # M3 螺丝头沉孔直径 (适配 Ø5.5mm 标准螺丝头)
M3_HEAD_CBORE_DEPTH = 2.2             # M3 沉头深度
BOSS_OD             = 6.2             # 螺丝套筒外径
CBORE_BOSS_OD       = 8.8             # 沉孔底座加强外径 (确保沉孔永不切穿套筒，单壳体一体成型!)

# =============================================================================
# 派生尺寸 (自动计算，无需手动改)
# =============================================================================
CAV_X0 = -PCB_FIT_MARGIN
CAV_X1 = PCB_W + PCB_FIT_MARGIN
CAV_Y_TOP = PCB_H + PCB_FIT_MARGIN

DIV_WALL_T = 2.2
DIV_Y1 = -PCB_FIT_MARGIN
DIV_Y0 = DIV_Y1 - DIV_WALL_T

BAT_CAV_W = BAT_L + BAT_TOL           # 71.2
BAT_CAV_H = BAT_W + BAT_TOL           # 38.2
BAT_CAV_T = BAT_T + 1.0               # 20.0
BAT_CAV_X0 = 11.5                     # 左侧留 12.1mm 软弯理线仓
BAT_CAV_X1 = BAT_CAV_X0 + BAT_CAV_W   # 82.7 (右侧留 8.9mm 给下右螺柱+充电口)
BAT_CAV_Y1 = DIV_Y0
BAT_CAV_Y0 = BAT_CAV_Y1 - BAT_CAV_H   # -41.05

OUT_X0 = CAV_X0 - WALL_XY             # -3.05
OUT_X1 = CAV_X1 + WALL_XY             # 94.05  -> 总宽 97.1 mm
OUT_Y0 = BAT_CAV_Y0 - WALL_XY         # -43.45
OUT_Y1 = CAV_Y_TOP + WALL_XY          # 46.05  -> 总高 89.5 mm
OUT_W  = OUT_X1 - OUT_X0
OUT_H  = OUT_Y1 - OUT_Y0
OUT_CX = 0.5 * (OUT_X0 + OUT_X1)
OUT_CY = 0.5 * (OUT_Y0 + OUT_Y1)

# Z 坐标 (Z = 0.0 为屏幕 PCB 正面)
Z_INNER_FRONT = LCD_FRAME_Z_MM + LCD_CLEAR_Z_MM              # +4.3
Z_OUTER_FRONT = Z_INNER_FRONT + WALL_FRONT                   # +6.5
Z_SCREEN_BACK = -SCREEN_PCB_T                                # -1.6
Z_CARRIER_FRONT = Z_SCREEN_BACK - HEADER_GAP_MM              # -10.6
Z_CARRIER_BACK  = Z_CARRIER_FRONT - CARRIER_PCB_T            # -12.2
Z_INNER_BACK    = Z_CARRIER_BACK - S3_BACK_HEIGHT_MM - BACK_EXTRA_CLEAR_MM  # -27.8
Z_OUTER_BACK    = Z_INNER_BACK - WALL_BACK                   # -30.2 (总厚 36.7 mm)
Z_SPLIT         = -6.5                                       # 分模面位于两板排母中段 (止口底在 -8.0mm，电池顶在 -10.4mm，余量充裕)

# 6 颗 M3 螺丝孔位 (上 4 颗严格对齐 85x37mm PCB 孔；下 2 颗夹紧电池掌托区)
PCB_HOLES = [(3.0, 3.0), (88.0, 3.0), (3.0, 40.0), (88.0, 40.0)]
LOW_HOLES = [(3.5, BAT_CAV_Y0 + 3.8), (87.5, BAT_CAV_Y0 + 3.8)]
ALL_HOLES = PCB_HOLES + LOW_HOLES

# 电池门参数 (位于后壳背面下方，可免拆主板取放电池)
DOOR_X0 = BAT_CAV_X0 + 0.5
DOOR_X1 = BAT_CAV_X1 - 0.5
DOOR_Y0 = BAT_CAV_Y0 + 0.5
DOOR_Y1 = BAT_CAV_Y1 - 0.5
DOOR_W  = DOOR_X1 - DOOR_X0
DOOR_H  = DOOR_Y1 - DOOR_Y0
DOOR_CX = 0.5 * (DOOR_X0 + DOOR_X1)
DOOR_CY = 0.5 * (DOOR_Y0 + DOOR_Y1)
DOOR_T  = WALL_BACK
DOOR_CLEAR = 0.30

OUT_DIR = Path(__file__).resolve().parent / "handheld"


def rounded_box(cx: float, cy: float, w: float, h: float, z0: float, z1: float, r: float):
    """在 [z0, z1] 区间拉伸圆角矩形实体。"""
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(z0)):
            with Locations((cx, cy)):
                RectangleRounded(w, h, r)
        extrude(amount=(z1 - z0))
    return bp.part


def make_front_shell():
    """构建前壳 (Z_SPLIT .. Z_OUTER_FRONT)，打印时正面 Z_OUTER_FRONT 朝下零支撑。"""
    # 1. 外壳主壳体
    outer = rounded_box(OUT_CX, OUT_CY, OUT_W, OUT_H, Z_SPLIT, Z_OUTER_FRONT, CORNER_R)

    # 2. 掏空内部腔体 (保留前面板 WALL_FRONT 和四周侧壁 WALL_XY)
    inner_w = OUT_W - 2 * WALL_XY
    inner_h = OUT_H - 2 * WALL_XY
    cavity = rounded_box(OUT_CX, OUT_CY, inner_w, inner_h, Z_SPLIT - 0.1, Z_INNER_FRONT, max(1.5, CORNER_R - WALL_XY))
    shell = outer - cavity

    # 3. 周边子母止口 (下方伸出 LIP_H 且内缩 LIP_TOL；上方在 Z_SPLIT..Z_SPLIT+1.8 做实心过渡桥与外壁融为一体!)
    lip_outer_w = inner_w - 2 * LIP_TOL
    lip_outer_h = inner_h - 2 * LIP_TOL
    lip_inner_w = lip_outer_w - 2 * LIP_W
    lip_inner_h = lip_outer_h - 2 * LIP_W
    lip_tongue = (
        rounded_box(OUT_CX, OUT_CY, lip_outer_w, lip_outer_h, Z_SPLIT - LIP_H, Z_SPLIT + 0.4, max(1.2, CORNER_R - WALL_XY - LIP_TOL))
        - rounded_box(OUT_CX, OUT_CY, lip_inner_w, lip_inner_h, Z_SPLIT - LIP_H - 0.1, Z_SPLIT + 0.5, max(0.8, CORNER_R - WALL_XY - LIP_TOL - LIP_W))
    )
    lip_bridge = (
        rounded_box(OUT_CX, OUT_CY, inner_w + 1.0, inner_h + 1.0, Z_SPLIT, Z_SPLIT + 1.8, max(1.5, CORNER_R - WALL_XY))
        - rounded_box(OUT_CX, OUT_CY, lip_inner_w, lip_inner_h, Z_SPLIT - 0.1, Z_SPLIT + 1.9, max(0.8, CORNER_R - WALL_XY - LIP_TOL - LIP_W))
    )
    lip = lip_tongue + lip_bridge
    # 左侧 Type-C 插拔槽 & 电池出线 U 形槽全段把止口让开 (Y=-20..+40)，绝不夹线也不挡插头!
    lip_cut_left = Pos(OUT_X0 + WALL_XY + 1.5, 10.0, Z_SPLIT - LIP_H - 0.2) * Box(5.0, 60.0, LIP_H + 2.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    lip = lip - lip_cut_left
    shell = shell + lip

    # 4. 上下分区隔筋 (前壳侧小段定位筋，与后壳隔墙对齐)
    div_rib = Pos(OUT_CX + 6.0, 0.5 * (DIV_Y0 + DIV_Y1), Z_SPLIT) * Box(
        inner_w - 14.0, DIV_WALL_T, Z_INNER_FRONT - Z_SPLIT,
        align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    shell = shell + div_rib

    # 5. 上 4 颗 PCB M3 自攻螺丝柱 (从前壳内壁 Z_INNER_FRONT 向下伸至 Z = 0.0，正好托住屏幕 PCB 正面!)
    for (hx, hy) in PCB_HOLES:
        boss = Pos(hx, hy, 0.0) * Cylinder(
            radius=BOSS_OD / 2.0, height=Z_INNER_FRONT + 0.5,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell + boss

    # 6. 下 2 颗电池掌托区 M3 自攻螺丝柱 (从前壳内壁一直向下伸到分模面 Z_SPLIT，给足 10mm 咬合深度!)
    for (hx, hy) in LOW_HOLES:
        boss = Pos(hx, hy, Z_SPLIT) * Cylinder(
            radius=BOSS_OD / 2.0, height=(Z_INNER_FRONT - Z_SPLIT) + 0.5,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell + boss

    # 7. 前面板全部精密开孔
    # 7a. 屏幕显示窗 (内部直孔 + 前面 45° 倒角扩大可视角、视觉高级)
    win_w = LCD_WIN_X1 - LCD_WIN_X0
    win_h = LCD_WIN_Y1 - LCD_WIN_Y0
    win_cx = 0.5 * (LCD_WIN_X0 + LCD_WIN_X1)
    win_cy = 0.5 * (LCD_WIN_Y0 + LCD_WIN_Y1)
    lcd_cut = rounded_box(win_cx, win_cy, win_w, win_h, Z_INNER_FRONT - 0.5, Z_OUTER_FRONT + 0.5, 1.2)
    shell = shell - lcd_cut

    # 屏幕框外侧 1.0mm 台阶式斜倒角 (用圆角大一圈切 0.9mm 浅槽，避免复杂 B-Rep 倒角失败)
    lcd_bevel = rounded_box(win_cx, win_cy, win_w + 1.6, win_h + 1.6, Z_OUTER_FRONT - 0.85, Z_OUTER_FRONT + 0.5, 1.8)
    shell = shell - lcd_bevel

    # 7b. EC11 旋钮过孔 (Ø16.8mm)
    ec11_cut = Pos(EC11_X, EC11_Y, Z_INNER_FRONT - 0.5) * Cylinder(
        radius=EC11_HOLE_DIA / 2.0, height=WALL_FRONT + 1.5,
        align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    shell = shell - ec11_cut

    # 7c. K0 按键过孔 (Ø8.6mm)
    k0_cut = Pos(K0_X, K0_Y, Z_INNER_FRONT - 0.5) * Cylinder(
        radius=K0_HOLE_DIA / 2.0, height=WALL_FRONT + 1.5,
        align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    shell = shell - k0_cut

    # 7d. 下半截掌托正面 5 条防滑装饰浅槽 (深度 0.6mm，正面朝下打印清晰无悬垂)
    for k in range(5):
        gy = BAT_CAV_Y0 + 9.0 + k * 5.5
        groove = Pos(OUT_CX, gy, Z_OUTER_FRONT - 0.6) * Box(
            52.0, 1.6, 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell - groove

    # 8. 钻 6 个 M3 自攻导向底孔 (Ø2.65 mm，止于前表面下 1.2mm，绝不打穿前面板!)
    for (hx, hy) in PCB_HOLES:
        pilot = Pos(hx, hy, -0.2) * Cylinder(
            radius=M3_SELF_TAP_DIA / 2.0, height=(Z_OUTER_FRONT - 1.2) + 0.2,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell - pilot

    for (hx, hy) in LOW_HOLES:
        pilot = Pos(hx, hy, Z_SPLIT - 0.2) * Cylinder(
            radius=M3_SELF_TAP_DIA / 2.0, height=(Z_OUTER_FRONT - 1.2) - Z_SPLIT + 0.2,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell - pilot

    # 9. 前面板四周外轮廓优雅微倒角 (0.8mm，手握圆润且底面打印不翘边)
    top_outer_edges = [
        e for e in shell.edges()
        if abs(e.center().Z - Z_OUTER_FRONT) < 0.05
        and (
            abs(e.center().X - OUT_X0) < 0.2 or abs(e.center().X - OUT_X1) < 0.2
            or abs(e.center().Y - OUT_Y0) < 0.2 or abs(e.center().Y - OUT_Y1) < 0.2
            or (abs(e.center().X - OUT_CX) > OUT_W / 2 - CORNER_R - 0.5 and abs(e.center().Y - OUT_CY) > OUT_H / 2 - CORNER_R - 0.5)
        )
    ]
    if top_outer_edges:
        shell = chamfer(top_outer_edges, 0.8)

    return shell


def make_back_shell():
    """构建后壳 (Z_OUTER_BACK .. Z_SPLIT)，打印时背面 Z_OUTER_BACK 朝下零支撑。"""
    # 1. 主箱体
    outer = rounded_box(OUT_CX, OUT_CY, OUT_W, OUT_H, Z_OUTER_BACK, Z_SPLIT, CORNER_R)
    inner_w = OUT_W - 2 * WALL_XY
    inner_h = OUT_H - 2 * WALL_XY
    cavity = rounded_box(OUT_CX, OUT_CY, inner_w, inner_h, Z_INNER_BACK, Z_SPLIT + 0.5, max(1.5, CORNER_R - WALL_XY))
    shell = outer - cavity

    # 2. 上下分区隔墙 (隔开上半截主板区与下半截电池仓；最左侧留 12mm 宽过线通道)
    div_x0 = BAT_CAV_X0 - 1.5
    div_x1 = CAV_X1 + 0.6
    div_wall = Pos(0.5 * (div_x0 + div_x1), 0.5 * (DIV_Y0 + DIV_Y1), Z_INNER_BACK - 0.4) * Box(
        div_x1 - div_x0, DIV_WALL_T, (Z_SPLIT - Z_INNER_BACK) + 0.4,
        align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    shell = shell + div_wall

    # 3. 电池仓内部 1.8mm 实体支撑法兰 (让可拆电池盖稳稳托在实心台肩上，彻底避免零厚度共面破面!)
    flange_h = 1.8
    door_flange = rounded_box(
        DOOR_CX + 1.8, DOOR_CY, DOOR_W + 7.6, DOOR_H + 3.6,
        Z_INNER_BACK - 0.4, Z_INNER_BACK + flange_h, 2.5
    )
    shell = shell + door_flange

    # 电池仓左右限位档筋 (把 70mm 电池卡稳在 BAT_CAV_X0..BAT_CAV_X1 之间，绝不左右晃动！)
    # 左侧限位筋 (中间留 14mm 宽的电池线出口槽)
    for y_seg in [(BAT_CAV_Y0 - 0.4, BAT_CAV_Y0 + 11.5), (BAT_CAV_Y1 - 11.5, BAT_CAV_Y1 + 0.4)]:
        rib_l = Pos(BAT_CAV_X0 - 1.0, 0.5 * (y_seg[0] + y_seg[1]), Z_INNER_BACK - 0.4) * Box(
            2.2, y_seg[1] - y_seg[0], 19.0,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell + rib_l

    # 右侧限位筋 (中间留 13mm 宽的 Type-C 充电口通道)
    for y_seg in [(BAT_CAV_Y0 - 0.4, BAT_CAV_Y0 + 11.5), (BAT_CAV_Y1 - 11.5, BAT_CAV_Y1 + 0.4)]:
        rib_r = Pos(BAT_CAV_X1 + 1.0, 0.5 * (y_seg[0] + y_seg[1]), Z_INNER_BACK - 0.4) * Box(
            2.2, y_seg[1] - y_seg[0], 19.0,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell + rib_r

    # 4. 上 4 颗 PCB 压紧套筒 + 底部 Ø8.8mm 沉孔加强底座 (彻底防止沉孔切穿套筒、保单壳体!)
    for (hx, hy) in PCB_HOLES:
        base_collar = Pos(hx, hy, Z_OUTER_BACK + 0.2) * Cylinder(
            radius=CBORE_BOSS_OD / 2.0, height=M3_HEAD_CBORE_DEPTH + 2.4,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        sleeve = Pos(hx, hy, Z_INNER_BACK - 0.4) * Cylinder(
            radius=BOSS_OD / 2.0, height=(Z_CARRIER_BACK - Z_INNER_BACK) + 0.4,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell + base_collar + sleeve

    # 5. 下 2 颗掌托合壳螺丝套筒 + 沉孔加强底座 (顶到分模面 Z_SPLIT)
    for (hx, hy) in LOW_HOLES:
        base_collar = Pos(hx, hy, Z_OUTER_BACK + 0.2) * Cylinder(
            radius=CBORE_BOSS_OD / 2.0, height=M3_HEAD_CBORE_DEPTH + 2.4,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        sleeve = Pos(hx, hy, Z_INNER_BACK - 0.4) * Cylinder(
            radius=BOSS_OD / 2.0, height=(Z_SPLIT - Z_INNER_BACK) + 0.4,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell + base_collar + sleeve

    # 6. 电池盖右侧螺丝固定柱 (从支撑法兰向上伸出 7.5mm，拧 1 颗 M3x6 自攻丝锁紧电池盖)
    door_screw_x = DOOR_X1 + 2.8
    door_screw_y = DOOR_CY
    door_boss = Pos(door_screw_x, door_screw_y, Z_INNER_BACK - 0.4) * Cylinder(
        radius=3.2, height=8.5,
        align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    shell = shell + door_boss

    # 7. 钻 6 颗合壳 M3 通孔 + 背面沉头孔 (螺丝头完全埋平!)
    for (hx, hy) in ALL_HOLES:
        thru = Pos(hx, hy, Z_OUTER_BACK - 0.5) * Cylinder(
            radius=M3_CLEAR_DIA / 2.0, height=(Z_SPLIT - Z_OUTER_BACK) + 1.5,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        cbore = Pos(hx, hy, Z_OUTER_BACK - 0.2) * Cylinder(
            radius=M3_HEAD_CBORE_DIA / 2.0, height=M3_HEAD_CBORE_DEPTH + 0.2,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell - thru - cbore

    # 8. 左侧上方：ESP32-S3 双 Type-C「侧+背双面敞开」手指插拔大槽！
    #    - S3 左缘位于 X≈5mm，双 Type-C 位于 Y=13.5..29.5, Z≈-28.5..-24.5
    usbc_side = Pos(OUT_X0 - 0.5, 21.5, Z_OUTER_BACK - 0.5) * Box(
        WALL_XY + 3.0, 26.0, (Z_SPLIT - Z_OUTER_BACK) + 1.0,
        align=(Align.MIN, Align.CENTER, Align.MIN)
    )
    usbc_back_finger = rounded_box(
        OUT_X0 + 5.5, 21.5, 13.0, 26.0,
        Z_OUTER_BACK - 0.5, Z_INNER_BACK + 1.2, 2.5
    )
    shell = shell - usbc_side - usbc_back_finger

    # 左侧下方：全敞开 U 形电池线出线槽 (向上通到分模面 Z_SPLIT，装电池时直接把线卡入)
    bat_cable_slot = Pos(OUT_X0 - 0.5, -13.0, Z_INNER_BACK + 5.0) * Box(
        WALL_XY + 3.0, 9.0, (Z_SPLIT - (Z_INNER_BACK + 5.0)) + 1.0,
        align=(Align.MIN, Align.CENTER, Align.MIN)
    )
    shell = shell - bat_cable_slot

    # 9. 右侧下方：电池 Type-C 充电口直充开窗 (加宽加高适配粗线头，不用取电池即可直充!)
    bat_chg_cut = Pos(OUT_X1 - WALL_XY - 1.0, DOOR_CY, Z_INNER_BACK + 4.0) * Box(
        WALL_XY + 3.0, 15.0, 11.0,
        align=(Align.MIN, Align.CENTER, Align.MIN)
    )
    shell = shell - bat_chg_cut

    # 10. 背面下方：电池仓可拆盖板窗口 + 盖板沉台 (门厚 2.3mm 齐平沉入背板，底部被 1.8mm 法兰稳稳托住!)
    bay_open = rounded_box(
        DOOR_CX, DOOR_CY, DOOR_W - 4.0, DOOR_H - 4.0,
        Z_OUTER_BACK - 0.5, Z_INNER_BACK + flange_h + 0.6, 2.0
    )
    door_recess = rounded_box(
        DOOR_CX + 1.8, DOOR_CY, DOOR_W + 4.2, DOOR_H + 2 * DOOR_CLEAR,
        Z_OUTER_BACK - 0.5, Z_INNER_BACK, 2.2
    )
    shell = shell - bay_open - door_recess

    # 电池盖螺丝柱底孔 (Ø2.65mm M3 自攻)
    door_pilot = Pos(door_screw_x, door_screw_y, Z_INNER_BACK - 0.3) * Cylinder(
        radius=M3_SELF_TAP_DIA / 2.0, height=7.2,
        align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    shell = shell - door_pilot

    # 11. 背面上半截：ESP32-S3 散热条形格栅 (避开右侧 Wi-Fi 天线 X=61..72，保持外观干练)
    for i in range(6):
        vx = 18.0 + i * 6.5
        vent = Pos(vx, 21.5, Z_OUTER_BACK - 0.5) * Box(
            2.4, 22.0, WALL_BACK + 1.2,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell - vent

    # 12. 背面外轮廓微倒角 (0.8mm)
    bot_outer_edges = [
        e for e in shell.edges()
        if abs(e.center().Z - Z_OUTER_BACK) < 0.05
        and (
            abs(e.center().X - OUT_X0) < 0.2 or abs(e.center().X - OUT_X1) < 0.2
            or abs(e.center().Y - OUT_Y0) < 0.2 or abs(e.center().Y - OUT_Y1) < 0.2
            or (abs(e.center().X - OUT_CX) > OUT_W / 2 - CORNER_R - 0.5 and abs(e.center().Y - OUT_CY) > OUT_H / 2 - CORNER_R - 0.5)
        )
    ]
    if bot_outer_edges:
        shell = chamfer(bot_outer_edges, 0.8)

    return shell


def make_battery_door():
    """构建后壳可拆电池盖板 (左侧卡舌 + 右侧 1 颗 M3 螺丝固定 + 4 格电量 LED 观察窗)。"""
    door_screw_x = DOOR_X1 + 2.8
    door_screw_y = DOOR_CY

    # 1. 盖板本体 (含右侧螺丝固定耳，平嵌入后壳沉台)
    plate_w = DOOR_W + 3.6 - 2 * DOOR_CLEAR
    plate_h = DOOR_H - 2 * DOOR_CLEAR
    plate_cx = DOOR_CX + 1.8
    door = rounded_box(plate_cx, DOOR_CY, plate_w, plate_h, Z_OUTER_BACK, Z_OUTER_BACK + DOOR_T - 0.1, 2.0)

    # 2. 左侧防脱卡舌 (斜插卡入后壳内壁，右侧拧紧 1 颗 M3 螺丝就锁死)
    tab = Pos(DOOR_X0 + 1.0, DOOR_CY, Z_OUTER_BACK + DOOR_T - 0.1) * Box(
        3.5, 16.0, 2.0,
        align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    door = door + tab

    # 3. 4 格电量 LED 观察长圆窗 (对应 100%/75%/50%/25% 蓝灯指示条)
    led_win = rounded_box(DOOR_CX, DOOR_CY + 9.0, 18.0, 6.0, Z_OUTER_BACK - 0.5, Z_OUTER_BACK + DOOR_T + 1.0, 2.5)
    door = door - led_win

    # 4. 右侧 M3 过孔 + 沉孔
    s_thru = Pos(door_screw_x, door_screw_y, Z_OUTER_BACK - 0.5) * Cylinder(
        radius=M3_CLEAR_DIA / 2.0, height=DOOR_T + 1.5,
        align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    s_cbore = Pos(door_screw_x, door_screw_y, Z_OUTER_BACK - 0.2) * Cylinder(
        radius=5.8 / 2.0, height=1.2,
        align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    door = door - s_thru - s_cbore

    return door


def make_pcb_spacer():
    """构建屏幕板与转接板之间的 M3x9.0mm 打印垫套 (共打 4 颗，也可直接买 M3x9 尼龙柱替代)。"""
    outer = Cylinder(radius=5.6 / 2.0, height=HEADER_GAP_MM, align=(Align.CENTER, Align.CENTER, Align.MIN))
    inner = Cylinder(radius=M3_CLEAR_DIA / 2.0, height=HEADER_GAP_MM + 0.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return outer - Pos(0, 0, -0.3) * inner


def make_reference_internals():
    """生成内部真实硬件参考占位体 (屏幕板 + 玻璃 + 旋钮 + 按键 + 转接板 + S3 + IMU + 电池)，用于剖面干涉核查。"""
    refs = []
    # 屏幕 PCB + LCD 边框 + EC11 + K0
    refs.append(Pos(0, 0, Z_SCREEN_BACK) * Box(PCB_W, PCB_H, SCREEN_PCB_T, align=(Align.MIN, Align.MIN, Align.MIN)))
    refs.append(Pos(7.5, 2.5, 0.0) * Box(56.0, 38.0, LCD_FRAME_Z_MM, align=(Align.MIN, Align.MIN, Align.MIN)))
    refs.append(Pos(EC11_X, EC11_Y, 0.0) * Cylinder(radius=7.5, height=23.0, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    refs.append(Pos(K0_X, K0_Y, 0.0) * Cylinder(radius=3.0, height=11.0, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    # 嘉立创手持转接板
    refs.append(Pos(0, 0, Z_CARRIER_BACK) * Box(PCB_W, PCB_H, CARRIER_PCB_T, align=(Align.MIN, Align.MIN, Align.MIN)))
    # ESP32-S3-DevKitC-1 (含 2.5mm 排针座 + 8.5mm 排母 = 16.1mm 总高)
    refs.append(Pos(5.0, 7.5, Z_CARRIER_BACK - 16.1) * Box(63.4, 28.0, 16.1, align=(Align.MIN, Align.MIN, Align.MIN)))
    # GY-BMI160 (X=74.5..87.5)
    refs.append(Pos(74.5, 12.5, Z_CARRIER_BACK - 11.0) * Box(13.0, 18.0, 11.0, align=(Align.MIN, Align.MIN, Align.MIN)))
    # 2 节 18650 蓝色电池包 (70 x 37 x 19 mm，稳托在 1.8mm 内法兰之上)
    refs.append(Pos(BAT_CAV_X0 + 0.6, BAT_CAV_Y0 + 0.6, Z_INNER_BACK + 1.9) * Box(BAT_L, BAT_W, BAT_T, align=(Align.MIN, Align.MIN, Align.MIN)))
    return Compound(children=refs)


def render_mesh_views(meshes_with_colors, title: str, out_png: Path):
    """用真实 B-Rep 网格渲染 4 视角阴影视图 (前等轴测、后等轴测、正视图、左视图)。"""
    fig = plt.figure(figsize=(14, 10), dpi=160, facecolor="#141820")
    views = [
        ("Front Isometric (3D)", 28, -55),
        ("Back Isometric (3D)", -28, 125),
        ("Front Elevation (XY)", 90, -90),
        ("Left Side (USB-C / Cable)", 10, 180),
    ]
    light_dir = np.array([0.45, 0.55, 0.70])
    light_dir /= np.linalg.norm(light_dir)

    all_verts = np.vstack([m.vertices for m, _, _ in meshes_with_colors])
    mins, maxs = all_verts.min(axis=0), all_verts.max(axis=0)
    center = 0.5 * (mins + maxs)
    span = float(np.max(maxs - mins)) * 0.58

    for idx, (vtitle, elev, azim) in enumerate(views, 1):
        ax = fig.add_subplot(2, 2, idx, projection="3d", facecolor="#141820")
        for mesh, base_rgb, alpha in meshes_with_colors:
            tris = mesh.triangles
            normals = mesh.face_normals
            shade = 0.38 + 0.62 * np.clip(normals @ light_dir, 0.0, 1.0)
            # Subtle second fill light so back faces remain legible
            shade = np.clip(shade + 0.15 * np.clip(-(normals @ light_dir), 0.0, 1.0), 0.25, 1.0)
            face_colors = np.zeros((len(tris), 4))
            face_colors[:, :3] = np.outer(shade, base_rgb)
            face_colors[:, 3] = alpha
            poly = Poly3DCollection(tris, facecolors=face_colors, edgecolors="none", linewidths=0.0)
            ax.add_collection3d(poly)
        ax.set_xlim(center[0] - span, center[0] + span)
        ax.set_ylim(center[1] - span, center[1] + span)
        ax.set_zlim(center[2] - span, center[2] + span)
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(vtitle, color="#E8EEF5", fontsize=11, pad=6)
        ax.tick_params(colors="#8A95A5", labelsize=7)
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.fill = False
            axis.pane.set_edgecolor("#2A3240")
        ax.set_xlabel("X (mm)", color="#8A95A5", fontsize=8)
        ax.set_ylabel("Y (mm)", color="#8A95A5", fontsize=8)
        ax.set_zlabel("Z (mm)", color="#8A95A5", fontsize=8)

    fig.suptitle(title, color="#FFFFFF", fontsize=14, fontweight="bold", y=0.98)
    plt.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)


def render_cross_sections(part_meshes: dict, out_png: Path):
    """渲染真实几何 XZ / YZ 2D 工程剖视图，核对壁厚、止口、电池间隙与主板堆叠。"""
    fig, axes = plt.subplots(1, 2, figsize=(14, 6), dpi=160, facecolor="#141820")
    slices = [
        (axes[0], "XZ Cross-Section @ Y = 21.5 mm (LCD + Carrier + S3 + IMU)",
         [0, 21.5, 0], [0, 1, 0], (0, 2), "X (mm)", "Z (mm)"),
        (axes[1], "YZ Cross-Section @ X = 45.5 mm (Electronics Upper + Battery Lower)",
         [45.5, 0, 0], [1, 0, 0], (1, 2), "Y (mm)", "Z (mm)"),
    ]
    styles = {
        "front": ("#4ECDC4", 2.0, "Front Shell"),
        "back":  ("#FF9F1C", 2.0, "Back Shell"),
        "door":  ("#A8DADC", 2.0, "Battery Door"),
        "refs":  ("#FF595E", 1.4, "Internal PCBs / S3 / Battery"),
    }
    for ax, stitle, origin, normal, (c0, c1), xl, yl in slices:
        ax.set_facecolor("#1B212C")
        seen = set()
        for key, mesh in part_meshes.items():
            color, lw, label = styles[key]
            sec = mesh.section(plane_origin=origin, plane_normal=normal)
            if sec is None:
                continue
            for entity in sec.entities:
                pts = sec.vertices[entity.points]
                lbl = label if key not in seen else None
                seen.add(key)
                ax.plot(pts[:, c0], pts[:, c1], color=color, linewidth=lw, label=lbl)
        ax.set_aspect("equal", "box")
        ax.grid(True, color="#2D3748", linestyle="--", linewidth=0.5)
        ax.set_title(stitle, color="#FFFFFF", fontsize=11)
        ax.set_xlabel(xl, color="#CBD5E1")
        ax.set_ylabel(yl, color="#CBD5E1")
        ax.tick_params(colors="#94A3B8")
        ax.legend(facecolor="#141820", edgecolor="#334155", labelcolor="#E2E8F0", fontsize=8, loc="best")
        for sp in ax.spines.values():
            sp.set_color("#334155")

    plt.tight_layout()
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    print(f"Building DM-PocketTeach v2.0 Handheld Enclosure ({OUT_W:.1f} x {OUT_H:.1f} x {Z_OUTER_FRONT - Z_OUTER_BACK:.1f} mm)...")

    front = make_front_shell()
    back  = make_back_shell()
    door  = make_battery_door()
    spacer = make_pcb_spacer()
    refs  = make_reference_internals()

    exports = {
        "handheld_front_shell": front,
        "handheld_back_shell": back,
        "handheld_battery_door": door,
        "handheld_pcb_spacer_9mm": spacer,
    }

    loaded = {}
    for name, shape in exports.items():
        valid = shape.is_valid if isinstance(shape.is_valid, bool) else shape.is_valid()
        step_p = OUT_DIR / f"{name}.step"
        stl_p  = OUT_DIR / f"{name}.stl"
        export_step(shape, str(step_p))
        export_stl(shape, str(stl_p), tolerance=0.05, angular_tolerance=0.1)
        m = trimesh.load(str(stl_p))
        bb = m.bounds[1] - m.bounds[0]
        n_bodies = len(m.split(only_watertight=False))
        print(f"  [OK] {name}: valid={valid}, watertight={m.is_watertight}, bodies={n_bodies}, bbox={bb[0]:.2f}x{bb[1]:.2f}x{bb[2]:.2f} mm, vol={m.volume/1000:.2f} cm^3")
        assert valid, f"BRep invalid: {name}"
        assert m.is_watertight, f"STL not watertight: {name}"
        assert n_bodies == 1, f"STL has multiple disconnected shells ({n_bodies}): {name}"
        loaded[name] = m

    # Export full assembly STEP (shells + door) and reference STL for cross-section verification
    asm = Compound(children=[front, back, door])
    export_step(asm, str(OUT_DIR / "handheld_assembly.step"))
    ref_stl = OUT_DIR / "_ref_internals_tmp.stl"
    export_stl(refs, str(ref_stl), tolerance=0.1, angular_tolerance=0.2)
    ref_mesh = trimesh.load(str(ref_stl))
    ref_stl.unlink(missing_ok=True)

    # Render real B-Rep shaded preview + cross sections
    render_mesh_views(
        [
            (loaded["handheld_front_shell"],  np.array([0.24, 0.72, 0.78]), 1.0),
            (loaded["handheld_back_shell"],   np.array([0.22, 0.28, 0.36]), 1.0),
            (loaded["handheld_battery_door"], np.array([0.92, 0.56, 0.18]), 1.0),
        ],
        f"DM-PocketTeach v2.0 Handheld Console ({OUT_W:.1f} x {OUT_H:.1f} x {Z_OUTER_FRONT - Z_OUTER_BACK:.1f} mm)",
        OUT_DIR / "handheld_preview.png",
    )
    render_cross_sections(
        {
            "front": loaded["handheld_front_shell"],
            "back":  loaded["handheld_back_shell"],
            "door":  loaded["handheld_battery_door"],
            "refs":  ref_mesh,
        },
        OUT_DIR / "handheld_sections.png",
    )
    print(f"All handheld CAD files & renders saved to: {OUT_DIR}")


if __name__ == "__main__":
    main()
