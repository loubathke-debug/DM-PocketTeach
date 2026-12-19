#include "motion_engine.h"
#include <algorithm>
#include <cmath>

namespace motion {

constexpr float kPiF = 3.14159265359f;

ScalarSample min_jerk_scalar(float t, float T) {
    if (T <= 1e-4f) return {1.0f, 0.0f, 0.0f};
    float u = std::max(0.0f, std::min(1.0f, t / T));
    float u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u;
    return {
        10.0f * u3 - 15.0f * u4 + 6.0f * u5,
        (30.0f * u2 - 60.0f * u3 + 30.0f * u4) / T,
        (60.0f * u - 180.0f * u2 + 120.0f * u3) / (T * T)
    };
}

ScalarSample min_snap_scalar(float t, float T) {
    if (T <= 1e-4f) return {1.0f, 0.0f, 0.0f};
    float u = std::max(0.0f, std::min(1.0f, t / T));
    float u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u, u6 = u5 * u, u7 = u6 * u;
    return {
        35.0f * u4 - 84.0f * u5 + 70.0f * u6 - 20.0f * u7,
        (140.0f * u3 - 420.0f * u4 + 420.0f * u5 - 140.0f * u6) / T,
        (420.0f * u2 - 1680.0f * u3 + 2100.0f * u4 - 840.0f * u5) / (T * T)
    };
}

ScalarSample scurve_zvd_scalar(float t, float T, float f_n, float zeta) {
    if (T <= 1e-4f) return {1.0f, 0.0f, 0.0f};
    float wd = 2.0f * kPiF * f_n * std::sqrt(std::max(0.01f, 1.0f - zeta * zeta));
    float td = kPiF / wd;  // 半周期延迟 (~0.0836 s @ 6 Hz)
    float K  = std::exp(-zeta * kPiF / std::sqrt(std::max(0.01f, 1.0f - zeta * zeta)));
    float denom = 1.0f + 2.0f * K + K * K;
    float A1 = 1.0f / denom;
    float A2 = (2.0f * K) / denom;
    float A3 = (K * K) / denom;

    float T_base = std::max(0.25f, T - 2.0f * td);
    auto eval_shifted = [&](float ts) -> ScalarSample {
        if (ts <= 0.0f) return {0.0f, 0.0f, 0.0f};
        if (ts >= T_base) return {1.0f, 0.0f, 0.0f};
        return min_jerk_scalar(ts, T_base);
    };

    ScalarSample b1 = eval_shifted(t);
    ScalarSample b2 = eval_shifted(t - td);
    ScalarSample b3 = eval_shifted(t - 2.0f * td);
    return {
        A1 * b1.s   + A2 * b2.s   + A3 * b3.s,
        A1 * b1.ds  + A2 * b2.ds  + A3 * b3.ds,
        A1 * b1.dds + A2 * b2.dds + A3 * b3.dds
    };
}

void quintic_hermite_eval(float q0, float v0, float a0,
                          float q1, float v1, float a1,
                          float t, float h,
                          float& out_q, float& out_v, float& out_a) {
    if (h <= 1e-4f) {
        out_q = q1;
        out_v = v1;
        out_a = a1;
        return;
    }
    float s  = std::max(0.0f, std::min(1.0f, t / h));
    float h2 = h * h;
    float s2 = s * s, s3 = s2 * s, s4 = s3 * s, s5 = s4 * s;
    float D  = q1 - q0;

    float c3 =  10.0f * D - (6.0f * v0 + 4.0f * v1) * h - (1.5f * a0 - 0.5f * a1) * h2;
    float c4 = -15.0f * D + (8.0f * v0 + 7.0f * v1) * h + (1.5f * a0 -        a1) * h2;
    float c5 =   6.0f * D - 3.0f * (v0 + v1) * h        - 0.5f * (a0 -        a1) * h2;

    out_q = q0 + v0 * h * s + 0.5f * a0 * h2 * s2 + c3 * s3 + c4 * s4 + c5 * s5;
    out_v = (v0 * h + a0 * h2 * s + 3.0f * c3 * s2 + 4.0f * c4 * s3 + 5.0f * c5 * s4) / h;
    out_a = (a0 * h2 + 6.0f * c3 * s + 12.0f * c4 * s2 + 20.0f * c5 * s3) / h2;
}

void soft_ramp_gains(float elapsed_s, float base_kp, float base_kd,
                     float& out_kp, float& out_kd) {
    float u = std::max(0.0f, std::min(1.0f, elapsed_s / SOFT_RAMP_DURATION_S));
    float alpha = 0.5f * (1.0f - std::cos(kPiF * u));
    out_kp = base_kp * alpha;
    out_kd = base_kd * (0.40f + 0.60f * alpha);
}

ThermalSummary evaluate_thermal_state(const JointTelemetry telem[NUM_JOINTS]) {
    ThermalSummary s{0, -1, false, false, false};
    for (int i = 0; i < NUM_JOINTS; ++i) {
        if (!telem[i].online) continue;
        uint8_t tmax = std::max(telem[i].temp_mos_c, telem[i].temp_rotor_c);
        if (tmax >= s.max_temp_c) {
            s.max_temp_c    = tmax;
            s.hottest_joint = static_cast<int8_t>(i);
        }
    }
    s.warn_110  = (s.max_temp_c >= TEMP_WARN_C);
    s.pause_125 = (s.max_temp_c >= TEMP_PAUSE_C);
    s.estop_140 = (s.max_temp_c >= TEMP_ESTOP_C);
    return s;
}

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
                                 int& out_fault_joint) {
    out_fault_joint = -1;
    if (require_wireless && (now_ms - last_wireless_ms > WIRELESS_TIMEOUT_MS)) {
        return SafetyTrip::WIRELESS_TIMEOUT;
    }

    const float hard_slack   = is_drag_mode ? 0.12f : 0.035f;
    const float push_vel_thr = is_drag_mode ? 0.75f : 0.25f;

    for (int i = 0; i < NUM_JOINTS; ++i) {
        const auto& tm  = telem[i];
        const auto& cfg = ARM_JOINTS[i];
        if (!tm.online) continue;

        if (tm.err_code != 0x0 && tm.err_code != 0x1) {
            out_fault_joint = i;
            return SafetyTrip::MOTOR_HW_FAULT;
        }
        if (tm.temp_mos_c >= TEMP_ESTOP_C || tm.temp_rotor_c >= TEMP_ESTOP_C) {
            out_fault_joint = i;
            return SafetyTrip::TEMP_OVER_ESTOP;
        }
        float v_lim = is_drag_mode ? cfg.vel_wd_drag : cfg.vel_wd_track;
        if (fabsf(tm.vel_raw) > v_lim) {
            out_fault_joint = i;
            return SafetyTrip::VEL_WATCHDOG;
        }
        if (!is_drag_mode && q_des_raw_opt != nullptr && !cfg.is_gripper && tm.err_code == 0x1) {
            if (fabsf(q_des_raw_opt[i] - tm.q_raw) > MAX_TRACK_ERR_RAD) {
                out_fault_joint = i;
                return SafetyTrip::TRACK_ERR_WATCHDOG;
            }
        }
        // 方向感知机械硬限位保护：仅在超硬限位且继续外推时触发（允许往回拉出限位）
        if (!cfg.is_continuous && !cfg.is_gripper && tm.err_code == 0x1) {
            float lo, hi;
            damiao::shifted_raw_bounds(static_cast<uint8_t>(i), cfg.is_wrapped ? j4_wrap_k : 0, lo, hi);
            if ((tm.q_raw < lo - hard_slack && tm.vel_raw < -push_vel_thr) ||
                (tm.q_raw > hi + hard_slack && tm.vel_raw >  push_vel_thr)) {
                out_fault_joint = i;
                return SafetyTrip::HARD_LIMIT_PUSH;
            }
        }
        if (enable_collision_check && !is_drag_mode && i < NUM_ARM_JOINTS &&
            tm.err_code == 0x1 && tau_ext_model != nullptr) {
            float limit = cfg.collision_tau_nm * std::max(0.3f, collision_scale);
            if (fabsf(tau_ext_model[i]) > limit) {
                out_fault_joint = i;
                return SafetyTrip::COLLISION_DETECTED;
            }
        }
    }
    return SafetyTrip::OK;
}

}  // namespace motion
