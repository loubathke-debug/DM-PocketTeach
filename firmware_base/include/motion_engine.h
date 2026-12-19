#pragma once
#include <cstdint>
#include "arm_config.h"
#include "damiao_protocol.h"
#include "espnow_packets.h"

struct ScalarSample {
    float s;
    float ds;
    float dds;
};

struct ThermalSummary {
    uint8_t max_temp_c;
    int8_t  hottest_joint;
    bool    warn_110;
    bool    pause_125;
    bool    estop_140;
};

namespace motion {

ScalarSample min_jerk_scalar(float t, float T);
ScalarSample min_snap_scalar(float t, float T);

// S-Curve + ZVD 零振动导数输入整形器 (匹配 PC 端 f_n=6.0 Hz, zeta=0.08)
ScalarSample scurve_zvd_scalar(float t, float T, float f_n = 6.0f, float zeta = 0.08f);

// 120 Hz C2 五次 Hermite 零波纹插值（与 PC real_mit_grasp_teach.py 6.3 节公式逐项一致）
void quintic_hermite_eval(float q0, float v0, float a0,
                          float q1, float v1, float a1,
                          float t, float h,
                          float& out_q, float& out_v, float& out_a);

// 余弦软启动增益斜坡（消除切模式瞬间力矩阶跃）
void soft_ramp_gains(float elapsed_s, float base_kp, float base_kd,
                     float& out_kp, float& out_kd);

// 三级温度评估：110°C 预警 / 125°C 暂停新任务 / 140°C 急停软降
ThermalSummary evaluate_thermal_state(const JointTelemetry telem[NUM_JOINTS]);

// 全 7 轴安全看门狗 + 外力矩残差碰撞检测 + 方向感知硬限位防护
SafetyTrip check_safety_watchdog(const JointTelemetry telem[NUM_JOINTS],
                                 const float tau_ext_model[NUM_ARM_JOINTS],
                                 bool is_drag_mode,
                                 bool enable_collision_check,
                                 float collision_scale,
                                 int8_t j4_wrap_k,
                                 const float* q_des_raw_opt,
                                 uint32_t now_ms,
                                 uint32_t last_wireless_ms,
                                 bool require_wireless,
                                 int& out_fault_joint);

}  // namespace motion
