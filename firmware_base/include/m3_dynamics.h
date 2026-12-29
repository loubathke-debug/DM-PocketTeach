#pragma once
#ifndef DM_POCKET_TEACH_M3_DYNAMICS_H
#define DM_POCKET_TEACH_M3_DYNAMICS_H

// ============================================================
// DM-PocketTeach v2.0 — 封板 M3 物理一致动力学与负载摩擦引擎
// 1:1 移植自 uni_arm_dynamics_platform:
//   * m3_frozen_bundle.json (rebot-w1d5-physical-m3-frozen-v1)
//   * m3_fast_feedforward.py (C3_m3_full + SettleMicroIntegrator + payload_tcp)
//
// 特点:
//   * 纯 C++17 float 6 轴递归牛顿-欧拉 (RNE) + 共享转子惯量 Ia*ddq
//   * 动态 TCP 负载质量/球体惯量 (Patch 2: teaching_tcp = link_6 + (0,0,0.16822047))
//   * 零堆分配、ESP32 240 MHz 单拍实测 < 50 us
//   * 严守期望轨迹铁律：前馈严格仅使用 (q_d, dq_d, ddq_d)，绝不吃带噪 dq_act
// ============================================================

#include <cstdint>
#include "arm_config.h"

namespace m3 {

// 封板 M3 辨识参数（来自 m3_frozen_bundle.json）
constexpr float M3_ALPHA_FRIC = 0.85f;
constexpr float M3_V_EPS      = 0.04f;
constexpr float M3_PAYLOAD_RADIUS_M = 0.025f;

constexpr float M3_IA6[NUM_ARM_JOINTS] = {
    0.059797838f, 0.059797838f, 0.059797838f,
    0.005676668f, 0.005676668f, 0.005676668f,
};

constexpr float M3_FC0[NUM_ARM_JOINTS] = {
    0.28934081f, 0.32110544f, 0.47878601f,
    0.08972605f, 0.12295775f, 0.07488590f,
};

constexpr float M3_FV[NUM_ARM_JOINTS] = {
    0.28201532f, 0.11153619f, 0.17159330f,
    0.00058892f, 0.00151418f, 0.03702706f,
};

constexpr float M3_MU_LOAD[NUM_ARM_JOINTS] = {
    0.0f, 0.11256834f, 0.09372455f,
    0.0f, 0.0f,        0.0f,
};

// M3 Frozen 刚体参数精确投影至 10 维重力基参数（残差 < 1.6e-14 Nm）
constexpr float M3_GRAV10_DEFAULT[10] = {
    -0.845501f, -0.031013f,  0.511336f,  0.141781f,  0.014100f,
     0.000861f, -0.004964f,  0.007345f,  0.000039f,  0.157143f,
};

// 正运动学：计算 teaching_tcp 位置 (m)
void compute_tcp_position(const float q_model[NUM_ARM_JOINTS],
                          float out_tcp_xyz[3]);

// 纯重力项 tau_g(q_model, payload_kg)（与 MuJoCo mj_rne(flg_acc=0) 严格一致）
void compute_gravity_model(const float q_model[NUM_ARM_JOINTS],
                           float payload_kg,
                           float out_tau_g_model[NUM_ARM_JOINTS]);

// C2_m3_rigid: M(q)*ddq + C(q,dq)*dq + g(q) + Ia*ddq（含动态 payload_tcp 质量+球体惯量）
void compute_rigid_id_model(const float q_model[NUM_ARM_JOINTS],
                            const float dq_model[NUM_ARM_JOINTS],
                            const float ddq_model[NUM_ARM_JOINTS],
                            float payload_kg,
                            float out_tau_rigid_model[NUM_ARM_JOINTS]);

// C3_m3_full: C2_m3_rigid + alpha_fric * (fc0*tanh(dq/v_eps) + fv*dq + mu_load*|tau_g|*tanh(dq/v_eps))
// 输出已按 SAFE_TORQUE_CLAMP_NM (ARM_JOINTS[i].torque_clamp) 限幅
void compute_c3_feedforward_model(const float q_des_model[NUM_ARM_JOINTS],
                                  const float dq_des_model[NUM_ARM_JOINTS],
                                  const float ddq_des_model[NUM_ARM_JOINTS],
                                  float payload_kg,
                                  float out_tau_c3_model[NUM_ARM_JOINTS],
                                  float out_tau_g_model[NUM_ARM_JOINTS] = nullptr,
                                  float alpha_fric = M3_ALPHA_FRIC,
                                  float v_eps = M3_V_EPS);

// ============================================================
// 补丁 1: SettleMicroIntegrator（仅 J2/J3 停稳条件微积分 + 破静摩擦回撤）
// 1:1 对齐 m3_fast_feedforward.py 经 MuJoCo S1_stress_B 考官标定参数：
//   * 严禁用于 J1 / J4-J6（避免 DM4310 12-bit 测速量化毛刺）
//   * 运动期按 tau=0.35s 指数衰减（杜绝起步点头）
//   * 破静摩擦起动 (|dq_act| >= 0.028) 立即回撤 16% + 冷却 0.12s（压平 Stribeck 跳冲）
//   * 触桌/高外力矩 contact_active 时立即冻结
// ============================================================
struct SettleMicroIntegrator {
    static constexpr float KI_J2             = 180.0f;
    static constexpr float KI_J3             = 160.0f;
    static constexpr float CLAMP_J2_NM       = 1.65f;
    static constexpr float CLAMP_J3_NM       = 1.50f;
    static constexpr float DEADBAND_RAD      = 0.0020f;
    static constexpr float DQ_DES_MAX        = 0.015f;
    static constexpr float DQ_ACT_HOLD       = 0.024f;
    static constexpr float DQ_ACT_BREAKAWAY  = 0.028f;
    static constexpr float BREAKAWAY_PULLBACK = 0.16f;
    static constexpr float COOLDOWN_S        = 0.12f;
    static constexpr float DECAY_TAU_S       = 0.35f;

    float tau_i[NUM_ARM_JOINTS]        = {};
    float cooldown_rem[NUM_ARM_JOINTS] = {};
    bool  was_integrating[NUM_ARM_JOINTS] = {};

    void reset();

    void step(float dt_s,
              const float err_model[NUM_ARM_JOINTS],
              const float dq_des_model[NUM_ARM_JOINTS],
              const float dq_act_model[NUM_ARM_JOINTS],
              bool in_settle_window,
              bool contact_active);
};

}  // namespace m3

#endif  // DM_POCKET_TEACH_M3_DYNAMICS_H
