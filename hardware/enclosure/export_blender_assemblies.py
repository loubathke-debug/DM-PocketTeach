#!/usr/bin/env python3
"""
导出可直接一键拖进 Blender 1:1 装配查看的彩色多物体 .glb 文件（以及合体预览 .stl）。
- glTF 2.0 (.glb) 国际标准单位为米 (m)，脚本自动按 0.001 缩放，导入 Blender 即为真实 1:1 尺寸！
- 每个零件和内部参考硬件（屏幕/PCB/S3/陀螺仪/电池/CAN模块）都是独立命名物体，
  在 Blender 右上角大纲视图里点眼睛图标即可随时隐藏外壳、透视内部间隙！
"""

from pathlib import Path
import numpy as np
import trimesh
from build123d import Align, Box, Cylinder, Pos, export_stl

import build_handheld_enclosure as hh
import build_base_enclosure as bs

ROOT = Path(__file__).resolve().parent


def shape_to_trimesh(shape, rgba, scale_m=0.001) -> trimesh.Trimesh:
    tmp = ROOT / "_tmp_export.stl"
    export_stl(shape, str(tmp), tolerance=0.06, angular_tolerance=0.12)
    m = trimesh.load(str(tmp))
    tmp.unlink(missing_ok=True)
    if scale_m != 1.0:
        m.apply_scale(scale_m)
    m.visual = trimesh.visual.ColorVisuals(mesh=m, face_colors=np.tile(rgba, (len(m.faces), 1)))
    return m


def load_stl_colored(path: Path, rgba, scale_m=0.001, translate_mm=None) -> trimesh.Trimesh:
    m = trimesh.load(str(path))
    if translate_mm is not None:
        m.apply_translation(translate_mm)
    if scale_m != 1.0:
        m.apply_scale(scale_m)
    m.visual = trimesh.visual.ColorVisuals(mesh=m, face_colors=np.tile(rgba, (len(m.faces), 1)))
    return m


def center_scene_to_origin(scene: trimesh.Scene):
    """将整机居中到 (0, 0) 且底面贴在 Z = 0，导入 Blender 时刚好落在世界原点正中！"""
    bounds = scene.bounds
    if bounds is None:
        return
    cx = 0.5 * (bounds[0][0] + bounds[1][0])
    cy = 0.5 * (bounds[0][1] + bounds[1][1])
    z0 = bounds[0][2]
    T = np.eye(4)
    T[0, 3] = -cx
    T[1, 3] = -cy
    T[2, 3] = -z0
    scene.apply_transform(T)


def export_handheld_blender():
    d = ROOT / "handheld"
    scene = trimesh.Scene()

    # 1. 外壳零件 (来自已生成的精准 STL)
    scene.add_geometry(load_stl_colored(d / "handheld_front_shell.stl",  [52, 168, 184, 255]), node_name="01_Front_Shell")
    scene.add_geometry(load_stl_colored(d / "handheld_back_shell.stl",   [55, 65, 81, 255]),   node_name="02_Back_Shell")
    scene.add_geometry(load_stl_colored(d / "handheld_battery_door.stl", [234, 138, 42, 255]), node_name="03_Battery_Door")

    # 4 颗 9mm 垫套放到各自真实 M3 孔位 (Z_CARRIER_FRONT = -10.6 .. -1.6)
    for idx, (hx, hy) in enumerate(hh.PCB_HOLES, 1):
        scene.add_geometry(
            load_stl_colored(d / "handheld_pcb_spacer_9mm.stl", [235, 235, 240, 255], translate_mm=[hx, hy, hh.Z_CARRIER_FRONT]),
            node_name=f"04_Spacer_{idx}",
        )

    # 2. 内部硬件参考占位体 (方便在 Blender 隐藏外壳检查间隙!)
    lcd_pcb = Pos(0, 0, hh.Z_SCREEN_BACK) * Box(hh.PCB_W, hh.PCB_H, hh.SCREEN_PCB_T, align=(Align.MIN, Align.MIN, Align.MIN))
    lcd_glass = Pos(7.5, 2.5, 0.0) * Box(56.0, 38.0, hh.LCD_FRAME_Z_MM, align=(Align.MIN, Align.MIN, Align.MIN))
    ec11 = Pos(hh.EC11_X, hh.EC11_Y, 0.0) * Cylinder(radius=7.5, height=23.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    k0 = Pos(hh.K0_X, hh.K0_Y, 0.0) * Cylinder(radius=3.0, height=11.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    carrier = Pos(0, 0, hh.Z_CARRIER_BACK) * Box(hh.PCB_W, hh.PCB_H, hh.CARRIER_PCB_T, align=(Align.MIN, Align.MIN, Align.MIN))
    s3 = Pos(5.0, 7.5, hh.Z_CARRIER_BACK - 16.1) * Box(63.4, 28.0, 16.1, align=(Align.MIN, Align.MIN, Align.MIN))
    imu = Pos(74.5, 12.5, hh.Z_CARRIER_BACK - 11.0) * Box(13.0, 18.0, 11.0, align=(Align.MIN, Align.MIN, Align.MIN))
    bat = Pos(hh.BAT_CAV_X0 + 0.6, hh.BAT_CAV_Y0 + 0.6, hh.Z_INNER_BACK + 1.9) * Box(hh.BAT_L, hh.BAT_W, hh.BAT_T, align=(Align.MIN, Align.MIN, Align.MIN))

    scene.add_geometry(shape_to_trimesh(lcd_pcb,   [26, 75, 140, 255]),   node_name="05_Ref_Screen_PCB")
    scene.add_geometry(shape_to_trimesh(lcd_glass, [20, 22, 26, 255]),    node_name="06_Ref_LCD_Glass")
    scene.add_geometry(shape_to_trimesh(ec11,      [190, 195, 205, 255]), node_name="07_Ref_EC11_Knob")
    scene.add_geometry(shape_to_trimesh(k0,        [35, 35, 40, 255]),    node_name="08_Ref_K0_Button")
    scene.add_geometry(shape_to_trimesh(carrier,   [28, 30, 34, 255]),    node_name="09_Ref_Carrier_PCB_Black")
    scene.add_geometry(shape_to_trimesh(s3,        [160, 168, 178, 255]), node_name="10_Ref_ESP32_S3")
    scene.add_geometry(shape_to_trimesh(imu,       [125, 48, 168, 255]),  node_name="11_Ref_GY_BMI160_Purple")
    scene.add_geometry(shape_to_trimesh(bat,       [28, 115, 232, 255]),  node_name="12_Ref_Battery_18650_Blue")

    center_scene_to_origin(scene)
    glb_path = d / "handheld_assembly_blender.glb"
    scene.export(str(glb_path))

    # 同时输出一个纯外壳合体预览 STL (mm 单位，仅用于整体预览，打印请用分件 STL)
    shells_only = trimesh.util.concatenate([
        trimesh.load(str(d / "handheld_front_shell.stl")),
        trimesh.load(str(d / "handheld_back_shell.stl")),
        trimesh.load(str(d / "handheld_battery_door.stl")),
    ])
    stl_asm_path = d / "handheld_assembly_preview.stl"
    shells_only.export(str(stl_asm_path))
    print(f"[OK] Handheld Blender GLB: {glb_path} ({glb_path.stat().st_size/1024:.1f} KB)")
    print(f"[OK] Handheld Combined STL: {stl_asm_path} ({stl_asm_path.stat().st_size/1024:.1f} KB)")


def export_base_blender():
    d = ROOT / "base"
    scene = trimesh.Scene()

    scene.add_geometry(load_stl_colored(d / "base_bottom_shell.stl", [55, 65, 81, 255]),   node_name="01_Base_Bottom_Shell")
    scene.add_geometry(load_stl_colored(d / "base_top_lid.stl",      [52, 168, 184, 255]), node_name="02_Base_Top_Lid")

    pcb = Pos(0, 0, 0.0) * Box(bs.PCB_W, bs.PCB_H, bs.PCB_T, align=(Align.MIN, Align.MIN, Align.MIN))
    esp = Pos(3.0, 21.7, bs.PCB_T) * Box(51.5, 28.0, 16.1, align=(Align.MIN, Align.MIN, Align.MIN))
    can = Pos(36.0, 1.0, bs.PCB_T) * Box(13.0, 11.0, 22.0, align=(Align.MIN, Align.MIN, Align.MIN))

    scene.add_geometry(shape_to_trimesh(pcb, [25, 115, 65, 255]),   node_name="03_Ref_Base_PCB")
    scene.add_geometry(shape_to_trimesh(esp, [160, 168, 178, 255]), node_name="04_Ref_ESP32_WROOM32")
    scene.add_geometry(shape_to_trimesh(can, [30, 100, 215, 255]),  node_name="05_Ref_SN65HVD230_CAN")

    center_scene_to_origin(scene)
    glb_path = d / "base_assembly_blender.glb"
    scene.export(str(glb_path))

    shells_only = trimesh.util.concatenate([
        trimesh.load(str(d / "base_bottom_shell.stl")),
        trimesh.load(str(d / "base_top_lid.stl")),
    ])
    stl_asm_path = d / "base_assembly_preview.stl"
    shells_only.export(str(stl_asm_path))
    print(f"[OK] Base Blender GLB: {glb_path} ({glb_path.stat().st_size/1024:.1f} KB)")
    print(f"[OK] Base Combined STL: {stl_asm_path} ({stl_asm_path.stat().st_size/1024:.1f} KB)")


if __name__ == "__main__":
    export_handheld_blender()
    export_base_blender()
