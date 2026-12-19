#pragma once
#include "arm_config.h"

// ============================================================
// DM-PocketTeach v1.4 — 6 轴精确 URDF 正运动学 + 加权 SE(3) CLIK
// TCP 偏置 1:1 对齐实机 mit_kinematics_vision.py (P_LINK6_TCP = 0.16822047 m)
// ============================================================

namespace kin {

// 获取第 idx 轴（0..5）在 URDF 模型空间的安全限位 [out_lo, out_hi]
void model_joint_bounds(uint8_t idx, float margin_rad, float& out_lo, float& out_hi);

// 将 6 轴模型关节角安全钳位到软件限位内
void clamp_model_joints(float q_model[NUM_ARM_JOINTS], float margin_rad = 0.03f);

// 计算 teaching_tcp 在 base_link 下的位置 (m) 与可选欧拉角 RPY (rad, XYZ 固定轴)
void fk_pose(const float q_model[NUM_ARM_JOINTS],
             float out_pos_xyz[3],
             float out_rpy_rad[3] = nullptr);

// 计算 TCP 位置与 3x3 行优先旋转矩阵（供 SE(3) 路点测地线插值使用）
void fk_pose_mat(const float q_model[NUM_ARM_JOINTS],
                 float out_pos_xyz[3],
                 float out_R_rowmajor[9]);

void fk_position(const float q_model[NUM_ARM_JOINTS], float out_pos_xyz[3]);

// 计算两个旋转矩阵之间的测地线角距 (rad)
float se3_geodesic_angle(const float R_start[9], const float R_end[9]);

// 沿 SE(3) 测地线 (p_start, R_start) -> (p_end, R_end) 在归一化进度 s in [0,1] 求解一步平滑关节角
bool se3_geodesic_track_step(const float q_curr[NUM_ARM_JOINTS],
                             const float p_start[3],
                             const float R_start[9],
                             const float p_end[3],
                             const float R_end[9],
                             float s,
                             float out_q_next[NUM_ARM_JOINTS],
                             float max_joint_step = 0.08f);

// 根据末端笛卡尔微增量 dp_xyz (m) 与 drot_xyz (rad，世界系旋转向量)，
// 通过加权阻尼最小二乘 + 4 步牛顿微修求解一步安全关节角
bool clik_delta_step(const float q_model[NUM_ARM_JOINTS],
                     const float dp_xyz[3],
                     const float drot_xyz[3],
                     float out_q_next[NUM_ARM_JOINTS],
                     float damping = 0.045f,
                     float max_joint_step = 0.06f);

// 兼容速度接口：v_xyz (m/s), w_xyz (rad/s), dt_s (s)
bool clik_velocity_step(const float q_model[NUM_ARM_JOINTS],
                        const float v_xyz[3],
                        const float w_xyz[3],
                        float dt_s,
                        float out_q_next[NUM_ARM_JOINTS],
                        float damping = 0.045f);

// 抗振 S-Curve + ZVD 标量插值（与底座预设位运动曲线一致，供路点编排关节段使用）
void scurve_zvd_eval(float t_s, float dur_s, float& out_s, float& out_ds);

}  // namespace kin
