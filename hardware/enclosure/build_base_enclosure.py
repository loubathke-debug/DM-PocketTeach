#!/usr/bin/env python3
"""
DM-PocketTeach v2.0 — Base CAN Bridge Enclosure
Parametric B-Rep CAD generator using Build123d (OpenCASCADE kernel).

适配你刚在嘉立创下单的底座转接板：
  - PCB 尺寸：65.0 × 54.0 × 1.6 mm，4× M3 安装孔 @ (3.5, 3.5), (61.5, 3.5), (3.5, 50.5), (61.5, 50.5)
  - 30 脚 ESP32-WROOM-32 Type-C (左侧出 Type-C，右侧 Wi-Fi 天线净空)
  - SN65HVD230DR CAN 模块 @ U5 (底部靠右，顶/前双开维护窗，直插弯插均可直接拧螺丝与插拔 120R 跳线帽!)
  - U4 CAN_GND 2P 排针 @ 左下 (前端开穿线孔)
  - 适配 M3 自攻丝 (Ø2.65mm 导向孔，4 颗 M3x18~20 自攻丝从顶盖贯穿过 PCB 拧入底壳螺柱!)
  - 可选桌面固定耳 (ADD_MOUNT_EARS = True)，免支撑 3D 打印。

运行方式：
  ~/.cache/gemcad/venv/bin/python build_base_enclosure.py
"""

from pathlib import Path
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from build123d import (
    Align, Box, Compound, Cylinder, Locations, Plane, Pos,
    BuildPart, BuildSketch, RectangleRounded, extrude, chamfer,
    export_step, export_stl
)

# =============================================================================
# 【可调参数区】到货实测后只需改这里即可联动刷新 (单位: mm)
# =============================================================================
PCB_W               = 65.0
PCB_H               = 54.0
PCB_T               = 1.6
PCB_FIT_MARGIN      = 0.6
PCB_HOLES           = [(3.5, 3.5), (61.5, 3.5), (3.5, 50.5), (61.5, 50.5)]

UNDER_PCB_CLEAR     = 4.5      # 底壳给排母焊脚预留的净空高度
ABOVE_PCB_CLEAR     = 19.0     # 顶盖内顶到 PCB 正面高度 (排针2.5+排母8.5+PCB1.6+屏蔽罩3.5=16.1mm，留足风道)

WALL_XY             = 2.4
WALL_BOT            = 2.4
WALL_TOP            = 2.2
CORNER_R            = 3.5
LIP_H               = 1.6
LIP_W               = 1.1
LIP_TOL             = 0.25

M3_SELF_TAP_DIA     = 2.65     # M3 自攻丝底孔
M3_CLEAR_DIA        = 3.4
M3_CBORE_DIA        = 6.2
M3_CBORE_DEPTH      = 2.2
BOSS_OD             = 6.2
CBORE_BOSS_OD       = 8.8      # 沉孔加强座外径，保证顶盖沉孔不切穿套筒、单壳体一体成型!

ADD_MOUNT_EARS      = True     # 是否在左右两侧加 2 个 M3 桌面/型材固定耳

# =============================================================================
# 派生坐标 (Z = 0.0 为底座 PCB 底面)
# =============================================================================
CAV_X0 = -PCB_FIT_MARGIN
CAV_X1 = PCB_W + PCB_FIT_MARGIN
CAV_Y0 = -PCB_FIT_MARGIN
CAV_Y1 = PCB_H + PCB_FIT_MARGIN

OUT_X0 = CAV_X0 - WALL_XY      # -3.0
OUT_X1 = CAV_X1 + WALL_XY      # 68.0 -> 总宽 71.0 mm
OUT_Y0 = CAV_Y0 - WALL_XY      # -3.0
OUT_Y1 = CAV_Y1 + WALL_XY      # 57.0 -> 总深 60.0 mm
OUT_W  = OUT_X1 - OUT_X0
OUT_H  = OUT_Y1 - OUT_Y0
OUT_CX = 0.5 * (OUT_X0 + OUT_X1)
OUT_CY = 0.5 * (OUT_Y0 + OUT_Y1)

Z_INNER_BOT = -UNDER_PCB_CLEAR                   # -4.5
Z_OUTER_BOT = Z_INNER_BOT - WALL_BOT             # -6.9
Z_PCB_TOP   = PCB_T                              # +1.6
Z_SPLIT     = 10.0                               # 前后合壳分模面
Z_INNER_TOP = Z_PCB_TOP + ABOVE_PCB_CLEAR        # +19.1
Z_OUTER_TOP = Z_INNER_TOP + WALL_TOP             # +21.3 (总高 28.2 mm)

OUT_DIR = Path(__file__).resolve().parent / "base"


def rounded_box(cx: float, cy: float, w: float, h: float, z0: float, z1: float, r: float):
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(z0)):
            with Locations((cx, cy)):
                RectangleRounded(w, h, r)
        extrude(amount=(z1 - z0))
    return bp.part


def make_base_bottom():
    """构建底座下壳 (Z_OUTER_BOT .. Z_SPLIT)，底面朝下零支撑打印。"""
    outer = rounded_box(OUT_CX, OUT_CY, OUT_W, OUT_H, Z_OUTER_BOT, Z_SPLIT, CORNER_R)
    inner_w = OUT_W - 2 * WALL_XY
    inner_h = OUT_H - 2 * WALL_XY
    cavity = rounded_box(OUT_CX, OUT_CY, inner_w, inner_h, Z_INNER_BOT, Z_SPLIT + 0.5, max(1.2, CORNER_R - WALL_XY))
    shell = outer - cavity

    # 4 个 PCB 支撑螺柱 (托在 Z = 0.0，自带 Ø2.65mm M3 自攻底孔)
    for (hx, hy) in PCB_HOLES:
        boss = Pos(hx, hy, Z_INNER_BOT - 0.2) * Cylinder(
            radius=BOSS_OD / 2.0, height=(0.0 - Z_INNER_BOT) + 0.2,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell + boss

    # 可选左右桌面固定耳 (4mm 厚，带 Ø3.6mm 螺丝孔，方便锁在桌面或 2020 型材上)
    if ADD_MOUNT_EARS:
        ear_w = 10.0
        ear_h = 14.0
        ear_t = 4.0
        for side in (-1, +1):
            ex = (OUT_X0 - ear_w / 2.0 + 1.5) if side == -1 else (OUT_X1 + ear_w / 2.0 - 1.5)
            hx = (OUT_X0 - 4.5) if side == -1 else (OUT_X1 + 4.5)
            ear = rounded_box(ex, OUT_CY, ear_w, ear_h, Z_OUTER_BOT, Z_OUTER_BOT + ear_t, 3.0)
            hole = Pos(hx, OUT_CY, Z_OUTER_BOT - 0.5) * Cylinder(
                radius=3.6 / 2.0, height=ear_t + 1.5,
                align=(Align.CENTER, Align.CENTER, Align.MIN)
            )
            shell = shell + ear - hole

    # 钻 4 个 M3 自攻底孔 (止于底壁上 1.0mm，不打穿底板)
    for (hx, hy) in PCB_HOLES:
        pilot = Pos(hx, hy, Z_OUTER_BOT + 1.0) * Cylinder(
            radius=M3_SELF_TAP_DIA / 2.0, height=(0.0 - (Z_OUTER_BOT + 1.0)) + 0.3,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        shell = shell - pilot

    # 左侧：ESP32-WROOM-32 Type-C 供电/烧录口开槽 (Y=28..44, Z=6..Z_SPLIT+1，上下贯通方便插拔)
    usbc_cut = Pos(OUT_X0 - 0.5, 35.7, 6.5) * Box(
        WALL_XY + 2.0, 15.0, (Z_SPLIT - 6.5) + 1.0,
        align=(Align.MIN, Align.CENTER, Align.MIN)
    )
    shell = shell - usbc_cut

    # 前侧 (Y = OUT_Y0)：SN65HVD230 CAN 端子穿线窗 (X=34..51) + U4 CAN_GND 穿线槽 (X=7..16)
    can_cut = Pos(42.5, OUT_Y0 - 0.5, 2.5) * Box(
        17.0, WALL_XY + 2.0, (Z_SPLIT - 2.5) + 1.0,
        align=(Align.CENTER, Align.MIN, Align.MIN)
    )
    gnd_cut = Pos(11.5, OUT_Y0 - 0.5, 3.5) * Box(
        9.5, WALL_XY + 2.0, (Z_SPLIT - 3.5) + 1.0,
        align=(Align.CENTER, Align.MIN, Align.MIN)
    )
    shell = shell - can_cut - gnd_cut

    # 底面外轮廓微倒角
    bot_edges = [
        e for e in shell.edges()
        if abs(e.center().Z - Z_OUTER_BOT) < 0.05
        and (abs(e.center().Y - OUT_Y0) < 0.2 or abs(e.center().Y - OUT_Y1) < 0.2)
    ]
    if bot_edges:
        shell = chamfer(bot_edges, 0.7)

    return shell


def make_base_lid():
    """构建底座上盖 (Z_SPLIT .. Z_OUTER_TOP)，顶面朝下零支撑打印。"""
    outer = rounded_box(OUT_CX, OUT_CY, OUT_W, OUT_H, Z_SPLIT, Z_OUTER_TOP, CORNER_R)
    inner_w = OUT_W - 2 * WALL_XY
    inner_h = OUT_H - 2 * WALL_XY
    cavity = rounded_box(OUT_CX, OUT_CY, inner_w, inner_h, Z_SPLIT - 0.5, Z_INNER_TOP, max(1.2, CORNER_R - WALL_XY))
    lid = outer - cavity

    # 周边子母止口 (下方嵌入下壳；上方在 Z_SPLIT..Z_SPLIT+1.8 做实心桥接与顶盖外壁完全融合成单壳体!)
    lip_ow = inner_w - 2 * LIP_TOL
    lip_oh = inner_h - 2 * LIP_TOL
    lip_iw = lip_ow - 2 * LIP_W
    lip_ih = lip_oh - 2 * LIP_W
    lip_tongue = (
        rounded_box(OUT_CX, OUT_CY, lip_ow, lip_oh, Z_SPLIT - LIP_H, Z_SPLIT + 0.4, max(1.0, CORNER_R - WALL_XY - LIP_TOL))
        - rounded_box(OUT_CX, OUT_CY, lip_iw, lip_ih, Z_SPLIT - LIP_H - 0.1, Z_SPLIT + 0.5, max(0.6, CORNER_R - WALL_XY - LIP_TOL - LIP_W))
    )
    lip_bridge = (
        rounded_box(OUT_CX, OUT_CY, inner_w + 1.0, inner_h + 1.0, Z_SPLIT, Z_SPLIT + 1.8, max(1.2, CORNER_R - WALL_XY))
        - rounded_box(OUT_CX, OUT_CY, lip_iw, lip_ih, Z_SPLIT - 0.1, Z_SPLIT + 1.9, max(0.6, CORNER_R - WALL_XY - LIP_TOL - LIP_W))
    )
    lip = lip_tongue + lip_bridge
    # 避开左侧 Type-C 和前侧 CAN/GND 开槽
    lip = lip - Pos(OUT_X0 + WALL_XY + 1.5, 35.7, Z_SPLIT - LIP_H - 0.2) * Box(5.0, 18.0, LIP_H + 2.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    lip = lip - Pos(30.0, OUT_Y0 + WALL_XY + 1.5, Z_SPLIT - LIP_H - 0.2) * Box(50.0, 5.0, LIP_H + 2.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    lid = lid + lip

    # 4 根压板套筒 + 顶面 Ø8.8mm 沉孔加强座 (确保沉孔绝不切离套筒，单壳体一体成型!)
    for (hx, hy) in PCB_HOLES:
        top_collar = Pos(hx, hy, Z_OUTER_TOP - (M3_CBORE_DEPTH + 2.4)) * Cylinder(
            radius=CBORE_BOSS_OD / 2.0, height=M3_CBORE_DEPTH + 2.2,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        sleeve = Pos(hx, hy, Z_PCB_TOP) * Cylinder(
            radius=BOSS_OD / 2.0, height=(Z_INNER_TOP - Z_PCB_TOP) + 0.4,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        lid = lid + top_collar + sleeve

    # 4 颗顶面 M3 沉头通孔 (拧 M3x20 自攻丝从顶盖直锁底壳)
    for (hx, hy) in PCB_HOLES:
        thru = Pos(hx, hy, Z_PCB_TOP - 0.5) * Cylinder(
            radius=M3_CLEAR_DIA / 2.0, height=(Z_OUTER_TOP - Z_PCB_TOP) + 1.5,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        cbore = Pos(hx, hy, Z_OUTER_TOP - M3_CBORE_DEPTH) * Cylinder(
            radius=M3_CBORE_DIA / 2.0, height=M3_CBORE_DEPTH + 0.5,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        lid = lid - thru - cbore

    # 左侧 Type-C 窗上半截
    usbc_top = Pos(OUT_X0 - 0.5, 35.7, Z_SPLIT - 0.5) * Box(
        WALL_XY + 2.0, 15.0, 7.5,
        align=(Align.MIN, Align.CENTER, Align.MIN)
    )
    lid = lid - usbc_top

    # 前侧 + 顶面 L 形 CAN 模块开口 (X=34..51, Y=OUT_Y0..13.5)：
    # 无论 SN65HVD230 竖插还是弯插，蓝色 CANH/CANL 螺丝端子和 120R 跳线帽都完全无遮挡、免拆盖拧线!
    can_front_top = Pos(42.5, OUT_Y0 - 0.5, Z_SPLIT - 0.5) * Box(
        17.0, WALL_XY + 2.0, (Z_OUTER_TOP - Z_SPLIT) + 1.0,
        align=(Align.CENTER, Align.MIN, Align.MIN)
    )
    can_roof_win = rounded_box(42.5, 5.5, 17.0, 16.0, Z_INNER_TOP - 0.5, Z_OUTER_TOP + 0.6, 1.5)
    lid = lid - can_front_top - can_roof_win

    # U4 CAN_GND 前侧开口上半截
    gnd_top = Pos(11.5, OUT_Y0 - 0.5, Z_SPLIT - 0.5) * Box(
        9.5, WALL_XY + 2.0, 5.5,
        align=(Align.CENTER, Align.MIN, Align.MIN)
    )
    lid = lid - gnd_top

    # 顶面 ESP32 散热格栅 (避开右半边 Wi-Fi 天线区)
    for i in range(5):
        vx = 14.0 + i * 6.0
        vent = Pos(vx, 36.0, Z_INNER_TOP - 0.5) * Box(
            2.2, 20.0, WALL_TOP + 1.2,
            align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        lid = lid - vent

    # 顶面外轮廓微倒角
    top_edges = [
        e for e in lid.edges()
        if abs(e.center().Z - Z_OUTER_TOP) < 0.05
        and (abs(e.center().X - OUT_X0) < 0.2 or abs(e.center().X - OUT_X1) < 0.2
             or abs(e.center().Y - OUT_Y1) < 0.2)
    ]
    if top_edges:
        lid = chamfer(top_edges, 0.7)

    return lid


def make_base_reference_internals():
    refs = []
    # Base PCB (65 x 54 x 1.6)
    refs.append(Pos(0, 0, 0.0) * Box(PCB_W, PCB_H, PCB_T, align=(Align.MIN, Align.MIN, Align.MIN)))
    # ESP32-WROOM-32 30P (含 2.5mm 排针座 + 8.5mm 排母 = 16.1mm 总高)
    refs.append(Pos(3.0, 21.7, PCB_T) * Box(51.5, 28.0, 16.1, align=(Align.MIN, Align.MIN, Align.MIN)))
    # SN65HVD230DR CAN 模块 @ U5 (直立竖插占位)
    refs.append(Pos(36.0, 1.0, PCB_T) * Box(13.0, 11.0, 22.0, align=(Align.MIN, Align.MIN, Align.MIN)))
    return Compound(children=refs)


def render_preview(meshes_with_colors, title: str, out_png: Path):
    fig = plt.figure(figsize=(13, 9), dpi=160, facecolor="#141820")
    views = [
        ("Top-Front Isometric (CAN + USB-C)", 30, -55),
        ("Top-Rear Isometric", 30, 125),
        ("Top Elevation (XY)", 90, -90),
        ("Front Elevation (CAN / GND Ports)", 10, -90),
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
            shade = np.clip(shade + 0.15 * np.clip(-(normals @ light_dir), 0.0, 1.0), 0.25, 1.0)
            fc = np.zeros((len(tris), 4))
            fc[:, :3] = np.outer(shade, base_rgb)
            fc[:, 3] = alpha
            ax.add_collection3d(Poly3DCollection(tris, facecolors=fc, edgecolors="none", linewidths=0.0))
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


def render_sections(part_meshes: dict, out_png: Path):
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.5), dpi=160, facecolor="#141820")
    slices = [
        (axes[0], "XZ Cross-Section @ Y = 35.7 mm (ESP32-WROOM + USB-C)",
         [0, 35.7, 0], [0, 1, 0], (0, 2), "X (mm)", "Z (mm)"),
        (axes[1], "YZ Cross-Section @ X = 42.5 mm (ESP32 + SN65HVD230 CAN Window)",
         [42.5, 0, 0], [1, 0, 0], (1, 2), "Y (mm)", "Z (mm)"),
    ]
    styles = {
        "bot":  ("#FF9F1C", 2.0, "Base Bottom Tray"),
        "lid":  ("#4ECDC4", 2.0, "Base Top Lid"),
        "refs": ("#FF595E", 1.4, "Base PCB + ESP32 + CAN"),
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
    print(f"Building DM-PocketTeach v2.0 Base Enclosure ({OUT_W:.1f} x {OUT_H:.1f} x {Z_OUTER_TOP - Z_OUTER_BOT:.1f} mm)...")

    bot = make_base_bottom()
    lid = make_base_lid()
    refs = make_base_reference_internals()

    exports = {
        "base_bottom_shell": bot,
        "base_top_lid": lid,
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

    export_step(Compound(children=[bot, lid]), str(OUT_DIR / "base_assembly.step"))
    ref_stl = OUT_DIR / "_ref_base_tmp.stl"
    export_stl(refs, str(ref_stl), tolerance=0.1, angular_tolerance=0.2)
    ref_mesh = trimesh.load(str(ref_stl))
    ref_stl.unlink(missing_ok=True)

    render_preview(
        [
            (loaded["base_bottom_shell"], np.array([0.22, 0.28, 0.36]), 1.0),
            (loaded["base_top_lid"],      np.array([0.24, 0.72, 0.78]), 1.0),
        ],
        f"DM-PocketTeach v2.0 Base CAN Bridge ({OUT_W:.1f} x {OUT_H:.1f} x {Z_OUTER_TOP - Z_OUTER_BOT:.1f} mm)",
        OUT_DIR / "base_preview.png",
    )
    render_sections(
        {
            "bot":  loaded["base_bottom_shell"],
            "lid":  loaded["base_top_lid"],
            "refs": ref_mesh,
        },
        OUT_DIR / "base_sections.png",
    )
    print(f"All base CAD files & renders saved to: {OUT_DIR}")


if __name__ == "__main__":
    main()
