#pragma once
#include <cstdint>
#include "arm_config.h"

struct JointTelemetry {
    bool     online       = false;
    uint8_t  err_code     = 0;
    float    q_raw        = 0.0f;
    float    q_model      = 0.0f;
    float    vel_raw      = 0.0f;
    float    torque_raw   = 0.0f;
    uint8_t  temp_mos_c   = 0;
    uint8_t  temp_rotor_c = 0;
    uint32_t last_rx_ms   = 0;
};

namespace damiao {

constexpr float PI_F     = 3.14159265359f;
constexpr float TWO_PI_F = 6.28318530718f;

uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits);
float    uint_to_float(uint16_t x_int, float x_min, float x_max, uint8_t bits);

// 计算跨圈关节（如 J4）上电 2*pi 分支偏移圈数 k
int8_t compute_wrap_branch_k(uint8_t idx, float q_raw);

// 获取考虑 2*pi 分支偏移后的关节原始角软限位 [out_lo, out_hi]
void shifted_raw_bounds(uint8_t idx, int8_t wrap_k, float& out_lo, float& out_hi);

// 获取模型空间安全限位 [out_lo, out_hi]（已内缩 margin）
void model_joint_bounds(uint8_t idx, float margin_rad, float& out_lo, float& out_hi);

// 将原始角钳位到（含分支平移的）安全原始限位内
float clamp_raw_target(uint8_t idx, float q_raw, int8_t wrap_k, float margin_rad = TARGET_MARGIN_RAD);

// 连续可逆的 raw <-> model 映射（wrap_k 用于锁定 J4 上电 2*pi 分支）
float raw_to_model(uint8_t idx, float q_raw, int8_t wrap_k = 0);
float model_to_raw(uint8_t idx, float q_model, int8_t wrap_k = 0);

// 解码达妙状态反馈帧（自动过滤 0x33/0x55 寄存器应答帧，滤除 >200°C 温度噪点）
int decode_feedback(uint32_t rx_can_id, const uint8_t data[8], uint32_t now_ms,
                    JointTelemetry& out_telem, int8_t j4_wrap_k = 0);

// 严格 CAN 出站安全白名单（硬拦截 0xFE 设零点、0xAA 写 Flash、改 7 号模式及非法寄存器）
bool validate_can_tx(uint16_t can_id, const uint8_t data[8]);

// 仅允许 0xFC 使能 / 0xFD 失能 / 0xFB 清错
bool pack_safe_special_cmd(uint8_t cmd_byte, uint8_t out_data[8]);

// 0x7FF 0xCC 无副作用状态刷新帧（不改变电机力矩/控制目标）
void pack_refresh_cmd(uint16_t motor_tx_id, uint8_t out_data[8]);

// 0x7FF 0x55 仅写 J1~J6 临时 RAM RID=10 = 1(MIT) 或 2(POS_VEL)，严禁用于 J7
bool pack_ram_ctrl_mode_cmd(uint16_t motor_tx_id, uint32_t mode_val, uint8_t out_data[8]);
inline bool pack_ram_mit_mode_cmd(uint16_t motor_tx_id, uint8_t out_data[8]) {
    return pack_ram_ctrl_mode_cmd(motor_tx_id, 1U, out_data);
}

void pack_mit_cmd(const JointConfig& cfg, float p_des_raw, float v_des_raw,
                  float kp, float kd, float t_ff_raw, uint8_t out_data[8],
                  int8_t wrap_k = 0);

const char* err_code_str(uint8_t err_code);

}  // namespace damiao
