#include "damiao_protocol.h"
#include <algorithm>
#include <cmath>

namespace damiao {

namespace {

// 将 wrapped 关节的标定 offset 平移整数圈 2*pi，使其基准零点落入原始机械限位中点附近
float aligned_base_offset(const JointConfig& cfg) {
    float off = cfg.offset_rad;
    if (cfg.is_wrapped) {
        float r_mid = 0.5f * (cfg.raw_min + cfg.raw_max);
        float k_base = std::round((r_mid - off) / TWO_PI_F);
        off += k_base * TWO_PI_F;
    }
    return off;
}

uint8_t sanitize_temp_c(uint8_t raw_byte) {
    // 达妙反馈偶发 0xFF (-1°C 补码噪声)，>200 视为无效归零，防止误触发 140°C 超温急停
    return (raw_byte > 200U) ? 0U : raw_byte;
}

}  // namespace

uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits) {
    if (!std::isfinite(x)) x = 0.5f * (x_min + x_max);
    if (x < x_min) x = x_min;
    if (x > x_max) x = x_max;
    float span = x_max - x_min;
    float norm = (x - x_min) * static_cast<float>((1U << bits) - 1U) / span;
    return static_cast<uint16_t>(std::lround(norm));
}

float uint_to_float(uint16_t x_int, float x_min, float x_max, uint8_t bits) {
    float span = x_max - x_min;
    return static_cast<float>(x_int) * span / static_cast<float>((1U << bits) - 1U) + x_min;
}

int8_t compute_wrap_branch_k(uint8_t idx, float q_raw) {
    if (idx >= NUM_JOINTS || !ARM_JOINTS[idx].is_wrapped) return 0;
    const auto& cfg = ARM_JOINTS[idx];
    float r_mid = 0.5f * (cfg.raw_min + cfg.raw_max);
    long k = std::lround((q_raw - r_mid) / TWO_PI_F);
    if (k < -2) k = -2;
    if (k >  2) k =  2;
    return static_cast<int8_t>(k);
}

void shifted_raw_bounds(uint8_t idx, int8_t wrap_k, float& out_lo, float& out_hi) {
    const auto& cfg = ARM_JOINTS[idx];
    float shift = cfg.is_wrapped ? (static_cast<float>(wrap_k) * TWO_PI_F) : 0.0f;
    out_lo = cfg.raw_min + shift;
    out_hi = cfg.raw_max + shift;
}

void model_joint_bounds(uint8_t idx, float margin_rad, float& out_lo, float& out_hi) {
    const auto& cfg = ARM_JOINTS[idx];
    if (cfg.is_continuous) {
        out_lo = -2.85f;
        out_hi = +2.85f;
        return;
    }
    if (cfg.is_gripper) {
        out_lo = 0.0f;
        out_hi = GRIPPER_MAX_OPEN_RAD;
        return;
    }
    float off = aligned_base_offset(cfg);
    float m1 = static_cast<float>(cfg.direction) * (cfg.raw_min - off);
    float m2 = static_cast<float>(cfg.direction) * (cfg.raw_max - off);
    out_lo = std::min(m1, m2) + margin_rad;
    out_hi = std::max(m1, m2) - margin_rad;
}

float clamp_raw_target(uint8_t idx, float q_raw, int8_t wrap_k, float margin_rad) {
    const auto& cfg = ARM_JOINTS[idx];
    if (!std::isfinite(q_raw)) return cfg.offset_rad;
    if (cfg.is_continuous) {
        float lim = cfg.p_max - 0.1f;
        return std::max(-lim, std::min(lim, q_raw));
    }
    if (cfg.is_gripper) {
        return std::max(-cfg.p_max + 0.05f, std::min(cfg.p_max - 0.05f, q_raw));
    }
    float lo, hi;
    shifted_raw_bounds(idx, wrap_k, lo, hi);
    lo += margin_rad;
    hi -= margin_rad;
    return std::max(lo, std::min(hi, q_raw));
}

float raw_to_model(uint8_t idx, float q_raw, int8_t wrap_k) {
    const auto& cfg = ARM_JOINTS[idx];
    float off = aligned_base_offset(cfg);
    if (cfg.is_wrapped) {
        off += static_cast<float>(wrap_k) * TWO_PI_F;
    }
    return static_cast<float>(cfg.direction) * (q_raw - off);
}

float model_to_raw(uint8_t idx, float q_model, int8_t wrap_k) {
    const auto& cfg = ARM_JOINTS[idx];
    float off = aligned_base_offset(cfg);
    if (cfg.is_wrapped) {
        off += static_cast<float>(wrap_k) * TWO_PI_F;
    }
    return off + static_cast<float>(cfg.direction) * q_model;
}

int decode_feedback(uint32_t rx_can_id, const uint8_t data[8], uint32_t now_ms,
                    JointTelemetry& out_telem, int8_t j4_wrap_k) {
    int idx = -1;
    for (int i = 0; i < NUM_JOINTS; ++i) {
        if (ARM_JOINTS[i].rx_master_id == rx_can_id) {
            idx = i;
            break;
        }
    }
    if (idx < 0) return -1;

    const auto& cfg = ARM_JOINTS[idx];
    uint8_t sid = static_cast<uint8_t>(cfg.tx_id_mit & 0x0F);

    // 严格过滤 0x33(读寄存器)/0x55(写寄存器) 应答帧，防止将应答字节误解码为 -12.5 rad 跳变位置！
    if (data[0] == sid && data[1] == 0x00 && (data[2] == 0x33 || data[2] == 0x55)) {
        return -1;
    }
    if ((data[0] & 0x0F) != sid) {
        return -1;
    }

    uint8_t  err   = (data[0] >> 4) & 0x0F;
    uint16_t p_int = (static_cast<uint16_t>(data[1]) << 8) | data[2];
    uint16_t v_int = (static_cast<uint16_t>(data[3]) << 4) | (data[4] >> 4);
    uint16_t t_int = (static_cast<uint16_t>(data[4] & 0x0F) << 8) | data[5];

    float q_raw = uint_to_float(p_int, -cfg.p_max, cfg.p_max, 16);

    out_telem.online       = true;
    out_telem.err_code     = err;
    out_telem.q_raw        = q_raw;
    out_telem.q_model      = raw_to_model(static_cast<uint8_t>(idx), q_raw,
                                          cfg.is_wrapped ? j4_wrap_k : 0);
    out_telem.vel_raw      = uint_to_float(v_int, -cfg.v_max, cfg.v_max, 12);
    out_telem.torque_raw   = uint_to_float(t_int, -cfg.t_max, cfg.t_max, 12);
    out_telem.temp_mos_c   = sanitize_temp_c(data[6]);
    out_telem.temp_rotor_c = sanitize_temp_c(data[7]);
    out_telem.last_rx_ms   = now_ms;
    return idx;
}

bool validate_can_tx(uint16_t can_id, const uint8_t data[8]) {
    if (can_id == 0x7FF) {
        uint8_t sid  = data[0];
        uint8_t zero = data[1];
        uint8_t cmd  = data[2];
        uint8_t reg  = data[3];
        if (sid < 1 || sid > NUM_JOINTS || zero != 0) return false;

        // 允许 0xCC 状态刷新（1~7号均允许）
        if (cmd == 0xCC) {
            return data[3] == 0 && data[4] == 0 && data[5] == 0 && data[6] == 0 && data[7] == 0;
        }
        // 允许 0x55 写 RAM RID=10(CTRL_MODE) = 1(MIT) 或 2(POS_VEL)，严格仅限 1~6 号！绝不写 7 号与 Flash(0xAA)
        if (cmd == 0x55 && reg == 0x0A && sid >= 1 && sid <= NUM_ARM_JOINTS) {
            uint32_t mode_val = static_cast<uint32_t>(data[4]) |
                                (static_cast<uint32_t>(data[5]) << 8) |
                                (static_cast<uint32_t>(data[6]) << 16) |
                                (static_cast<uint32_t>(data[7]) << 24);
            return (mode_val == 1U || mode_val == 2U);
        }
        return false;
    }

    if (can_id >= 0x01 && can_id <= NUM_JOINTS) {
        bool is_special = true;
        for (int i = 0; i < 7; ++i) {
            if (data[i] != 0xFF) { is_special = false; break; }
        }
        if (is_special) {
            // 仅允许 0xFC 使能 / 0xFD 失能 / 0xFB 清错，硬拦截 0xFE 写零点
            return (data[7] == 0xFC || data[7] == 0xFD || data[7] == 0xFB);
        }
        return true;  // 正常 MIT 控制帧
    }
    return false;
}

bool pack_safe_special_cmd(uint8_t cmd_byte, uint8_t out_data[8]) {
    if (cmd_byte != 0xFC && cmd_byte != 0xFD && cmd_byte != 0xFB) {
        return false;
    }
    for (int i = 0; i < 7; ++i) out_data[i] = 0xFF;
    out_data[7] = cmd_byte;
    return true;
}

void pack_refresh_cmd(uint16_t motor_tx_id, uint8_t out_data[8]) {
    out_data[0] = static_cast<uint8_t>(motor_tx_id & 0xFF);
    out_data[1] = static_cast<uint8_t>((motor_tx_id >> 8) & 0xFF);
    out_data[2] = 0xCC;
    out_data[3] = 0x00;
    out_data[4] = 0x00;
    out_data[5] = 0x00;
    out_data[6] = 0x00;
    out_data[7] = 0x00;
}

bool pack_ram_ctrl_mode_cmd(uint16_t motor_tx_id, uint32_t mode_val, uint8_t out_data[8]) {
    if (motor_tx_id < 1 || motor_tx_id > NUM_ARM_JOINTS) return false;
    if (mode_val != 1U && mode_val != 2U) return false;
    out_data[0] = static_cast<uint8_t>(motor_tx_id & 0xFF);
    out_data[1] = 0x00;
    out_data[2] = 0x55;
    out_data[3] = 0x0A;  // RID = 10 (CTRL_MODE)
    out_data[4] = static_cast<uint8_t>(mode_val & 0xFF);
    out_data[5] = 0x00;
    out_data[6] = 0x00;
    out_data[7] = 0x00;
    return true;
}

void pack_mit_cmd(const JointConfig& cfg, float p_des_raw, float v_des_raw,
                  float kp, float kd, float t_ff_raw, uint8_t out_data[8],
                  int8_t wrap_k) {
    if (!std::isfinite(p_des_raw)) p_des_raw = 0.0f;
    if (!std::isfinite(v_des_raw)) v_des_raw = 0.0f;
    if (!std::isfinite(kp))        kp = 0.0f;
    if (!std::isfinite(kd))        kd = 0.0f;
    if (!std::isfinite(t_ff_raw))  t_ff_raw = 0.0f;

    if (!cfg.is_continuous && !cfg.is_gripper) {
        float shift = cfg.is_wrapped ? (static_cast<float>(wrap_k) * TWO_PI_F) : 0.0f;
        float lo = cfg.raw_min + shift + TARGET_MARGIN_RAD;
        float hi = cfg.raw_max + shift - TARGET_MARGIN_RAD;
        p_des_raw = std::max(lo, std::min(hi, p_des_raw));
    }
    t_ff_raw = std::max(-cfg.torque_clamp, std::min(cfg.torque_clamp, t_ff_raw));

    uint16_t p_int  = float_to_uint(p_des_raw, -cfg.p_max, cfg.p_max, 16);
    uint16_t v_int  = float_to_uint(v_des_raw, -cfg.v_max, cfg.v_max, 12);
    uint16_t kp_int = float_to_uint(kp, 0.0f, 500.0f, 12);
    uint16_t kd_int = float_to_uint(kd, 0.0f, 5.0f, 12);
    uint16_t t_int  = float_to_uint(t_ff_raw, -cfg.t_max, cfg.t_max, 12);

    out_data[0] = (p_int >> 8) & 0xFF;
    out_data[1] = p_int & 0xFF;
    out_data[2] = (v_int >> 4) & 0xFF;
    out_data[3] = ((v_int & 0x0F) << 4) | ((kp_int >> 8) & 0x0F);
    out_data[4] = kp_int & 0xFF;
    out_data[5] = (kd_int >> 4) & 0xFF;
    out_data[6] = ((kd_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F);
    out_data[7] = t_int & 0xFF;
}

const char* err_code_str(uint8_t err_code) {
    switch (err_code) {
        case 0x0: return "DIS ";
        case 0x1: return "ON  ";
        case 0x8: return "OV  ";
        case 0x9: return "UV  ";
        case 0xA: return "OC  ";
        case 0xB: return "TMOS";
        case 0xC: return "TROT";
        case 0xD: return "LOST";
        case 0xE: return "OVLD";
        default:  return "ERR ";
    }
}

}  // namespace damiao
