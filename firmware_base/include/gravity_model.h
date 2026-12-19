#pragma once
#include <cstdint>
#include "arm_config.h"

namespace gravity {

// 允许通过 ESP-NOW ConfigPacket 热更新 10 个实机重力基参数
void set_gravity_params(const float params[10]);
void get_gravity_params(float out_params[10]);

// 正运动学计算 TCP 位置 (m)
void compute_tcp_position(const float q_model[NUM_ARM_JOINTS],
                          float out_tcp_xyz[3]);

// 10 参数重力回归（不含临时附加负载）
void compute_gravity_model(const float q_model[NUM_ARM_JOINTS],
                           float out_tau_g_model[NUM_ARM_JOINTS]);

// 10 参数重力回归 + 末端 TCP 临时附加负载质量补偿 (payload_kg in [0, 0.5])
void compute_gravity_with_payload_model(const float q_model[NUM_ARM_JOINTS],
                                        float payload_kg,
                                        float out_tau_g_model[NUM_ARM_JOINTS]);

void compute_drag_feedforward_raw(const float q_model[NUM_ARM_JOINTS],
                                  const float q_raw[NUM_ARM_JOINTS],
                                  float scale,
                                  int8_t j4_wrap_k,
                                  float out_tff_raw[NUM_ARM_JOINTS],
                                  float out_wall_raw[NUM_ARM_JOINTS] = nullptr,
                                  float payload_kg = 0.0f);

// 无传感器外力矩残差估计：tau_ext_model = dir * tau_meas_raw - tau_g_model(with payload)
void compute_external_torque_residual(const float q_model[NUM_ARM_JOINTS],
                                      const float tau_meas_raw[NUM_ARM_JOINTS],
                                      float out_tau_ext_model[NUM_ARM_JOINTS],
                                      float payload_kg = 0.0f);

}  // namespace gravity
