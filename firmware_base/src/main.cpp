#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_mac.h>
#include <Preferences.h>
#include <driver/twai.h>
#include <cmath>
#include <algorithm>
#include "arm_config.h"
#include "damiao_protocol.h"
#include "gravity_model.h"
#include "m3_dynamics.h"
#include "motion_engine.h"
#include "espnow_packets.h"
#include "gripper_mit.hpp"

constexpr gpio_num_t PIN_CAN_TX = GPIO_NUM_21;
constexpr gpio_num_t PIN_CAN_RX = GPIO_NUM_22;

// 120 Hz 固定周期控制环（匹配 PC real_mit_grasp_teach.py）
constexpr uint32_t CTRL_PERIOD_US = 8333;

static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint8_t  g_handheld_mac[6]     = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static bool     g_handheld_paired     = false;

// 跨核自旋锁 ESP-NOW 邮箱（杜绝 WiFi 回调直接改写控制状态或写 NVS）
// 关键防丢机制：单次边沿事件标志 (CMD_ONESHOT_FLAG_MASK) 与 preset_id 做 OR/保底累积，
// 防止 30Hz 心跳包在主循环消费前覆盖 E-STOP / 使能 / 夹爪抓取等瞬态命令！
static portMUX_TYPE  g_rx_mux              = portMUX_INITIALIZER_UNLOCKED;
static CommandPacket g_rx_cmd_buf{};
static uint16_t      g_rx_cmd_accum_flags  = 0;
static uint8_t       g_rx_cmd_accum_preset = 0;
static uint8_t       g_rx_cmd_accum_sjoint = 0;
static uint8_t       g_rx_cmd_mac[6]       = {};
static bool          g_rx_cmd_pend         = false;
static ConfigPacket  g_rx_cfg_buf{};
static bool          g_rx_cfg_pend         = false;

// 末端临时负载与 TCP Z 读数（支持 NVS 持久化 + 无线热同步）
static uint16_t g_payload_g       = 0;
static float    g_tcp_z_m         = 0.20f;
static uint32_t g_last_arm_tgt_ms = 0;

// 关节遥测与 J4 2*pi 分支锁定状态
static JointTelemetry g_telem[NUM_JOINTS];
static int8_t         g_j4_wrap_k         = 0;
static bool           g_j4_branch_locked  = false;
static float          g_tau_ext[NUM_ARM_JOINTS]      = {};
static float          g_q_hold_raw[NUM_ARM_JOINTS]   = {};
static float          g_v_hold_raw[NUM_ARM_JOINTS]   = {};
static float          g_q_smooth_raw[NUM_ARM_JOINTS]  = {};
static float          g_v_smooth_raw[NUM_ARM_JOINTS]  = {};
static float          g_ddq_des_model[NUM_ARM_JOINTS] = {};
static m3::SettleMicroIntegrator g_settle_i;
static float          g_drag_scale        = DEFAULT_TEACH_SCALE;
static float          g_imp_scale         = 1.6f;
static float          g_collision_scale   = 1.0f;
static bool           g_auto_restore_pv   = false;

// 自定义 FOLD 折叠收纳位（NVS 持久化，默认退回 POSE_TAUGHT_HOME，绝不用 [0,0,0,0,0,0] 防扯线）
static float g_fold_pose_model[NUM_ARM_JOINTS] = {
    POSE_TAUGHT_HOME[0], POSE_TAUGHT_HOME[1], POSE_TAUGHT_HOME[2],
    POSE_TAUGHT_HOME[3], POSE_TAUGHT_HOME[4], POSE_TAUGHT_HOME[5]
};
static bool g_fold_saved = false;

// 故障黑匣子（最近 4 条故障：最新在 [0]）
struct FaultRecord {
    uint8_t  code;
    int8_t   joint;
    uint32_t ts_ms;
};
static FaultRecord g_fault_hist[FAULT_HIST_CAP] = {};
static uint8_t     g_fault_hist_count           = 0;

// 7 号夹爪：1:1 对齐 PC 验证版 MitGripperController
static MitGripperController g_grip_ctrl;
static float g_grip_last_req = -1.0f;

// 主控状态与统计
static BaseMode       g_mode            = BaseMode::LISTEN_ONLY;
static SafetyTrip     g_trip            = SafetyTrip::OK;
static int            g_fault_joint     = -1;
static ThermalSummary g_thermal{0, -1, false, false, false};
static uint32_t       g_ramp_start_ms   = 0;
static uint32_t       g_grace_until_ms  = 0;
static uint32_t       g_last_cmd_ms     = 0;
static uint32_t       g_last_pc_tx_ms   = 0;
static uint32_t       g_rx_sec          = 0;
static uint32_t       g_ctrl_sec        = 0;
static uint16_t       g_can_rx_hz       = 0;
static uint16_t       g_ctrl_hz         = 0;
static uint16_t       g_telem_seq       = 0;
static uint32_t       g_last_hz_ms      = 0;
static uint32_t       g_last_telem_ms   = 0;
static uint32_t       g_last_poll_ms    = 0;
static uint32_t       g_next_ctrl_us    = 0;
static uint32_t       g_last_ctrl_us    = 0;
static uint8_t        g_wd_streak       = 0;
static uint8_t        g_track_streak    = 0;

// 非阻塞模式切换状态机：
// 0=空闲, 1=等发全7轴 0xFC, 2=等发单轴 0xFC, 3=失能后等恢复 J1-J6 RAM POS_VEL(2)
static uint8_t  g_seq_stage = 0;
static uint8_t  g_seq_joint = 0;
static uint32_t g_seq_t0_ms = 0;

// 预设位 S-Curve + ZVD 平滑过渡状态
static bool     g_preset_active = false;
static uint32_t g_preset_t0_ms  = 0;
static float    g_preset_dur_s  = 2.6f;
static float    g_preset_q0[NUM_ARM_JOINTS] = {};
static float    g_preset_q1[NUM_ARM_JOINTS] = {};

static Preferences g_prefs;

static void send_can_frame(uint16_t id, const uint8_t data[8]) {
    if (!damiao::validate_can_tx(id, data)) {
        Serial.printf("[CAN BLOCKED!] id=0x%03X data=%02X %02X %02X %02X\n",
                      id, data[0], data[1], data[2], data[3]);
        return;
    }
#if BASE_ALLOW_CAN_TX
    twai_message_t tx{};
    tx.identifier       = id;
    tx.data_length_code = 8;
    memcpy(tx.data, data, 8);
    twai_transmit(&tx, pdMS_TO_TICKS(1));
#else
    (void)id; (void)data;
#endif
}

static bool all_arm_joints_enabled() {
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        if (!g_telem[i].online || g_telem[i].err_code != 0x1) return false;
    }
    return true;
}

static void capture_hold_pose() {
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        int8_t wk = ARM_JOINTS[i].is_wrapped ? g_j4_wrap_k : 0;
        float qr = damiao::clamp_raw_target(static_cast<uint8_t>(i), g_telem[i].q_raw, wk);
        g_q_hold_raw[i]   = qr;
        g_v_hold_raw[i]   = 0.0f;
        g_q_smooth_raw[i]  = g_telem[i].q_raw;
        g_v_smooth_raw[i]  = 0.0f;
        g_ddq_des_model[i] = 0.0f;
    }
    g_settle_i.reset();
    g_ramp_start_ms  = millis();
    g_track_streak   = 0;
}

static void push_fault_history(SafetyTrip trip, int fault_joint, uint32_t now) {
    if (trip == SafetyTrip::OK) return;
    for (int i = FAULT_HIST_CAP - 1; i > 0; --i) {
        g_fault_hist[i] = g_fault_hist[i - 1];
    }
    g_fault_hist[0] = {static_cast<uint8_t>(trip), static_cast<int8_t>(fault_joint), now};
    if (g_fault_hist_count < FAULT_HIST_CAP) g_fault_hist_count++;
}

static void register_peer(const uint8_t mac[6]) {
    if (esp_now_is_peer_exist(mac)) return;
    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
}

static void trigger_soft_estop(SafetyTrip trip, int fault_joint, const char* tag) {
    bool is_new = (g_trip == SafetyTrip::OK);
    if (is_new || trip == SafetyTrip::USER_ESTOP) {
        g_trip        = trip;
        g_fault_joint = fault_joint;
        if (is_new) push_fault_history(trip, fault_joint, millis());
    }
    g_mode           = BaseMode::SOFT_ESTOP;
    g_preset_active  = false;
    g_seq_stage      = 0;
    g_settle_i.reset();
    g_grip_ctrl.setCompliant();
    g_grip_last_req  = -1.0f;
    Serial.printf("[ESTOP:%s] code=%d joint=%d tmax=%uC j4_k=%d open=%.3f\n",
                  tag, static_cast<int>(g_trip), g_fault_joint,
                  static_cast<unsigned>(g_thermal.max_temp_c),
                  static_cast<int>(g_j4_wrap_k),
                  g_grip_ctrl.getOpenRad());
}

static void save_fold_pose_nvs(const float q_model[NUM_ARM_JOINTS]) {
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        if (std::isfinite(q_model[i])) g_fold_pose_model[i] = q_model[i];
    }
    g_fold_saved = true;
    g_prefs.begin("dm_base", false);
    g_prefs.putBytes("fold6", g_fold_pose_model, sizeof(g_fold_pose_model));
    g_prefs.end();
    Serial.printf("[FOLD] Saved custom fold pose: %.3f %.3f %.3f %.3f %.3f %.3f\n",
                  g_fold_pose_model[0], g_fold_pose_model[1], g_fold_pose_model[2],
                  g_fold_pose_model[3], g_fold_pose_model[4], g_fold_pose_model[5]);
}

static void process_cmd_packet(const CommandPacket& cmd, const uint8_t* src_mac, uint32_t now) {
    g_last_cmd_ms = now;
    if (!g_handheld_paired) {
        memcpy(g_handheld_mac, src_mac, 6);
        register_peer(g_handheld_mac);
        g_handheld_paired = true;
        Serial.printf("[ESPNOW] Auto-paired handheld %02X:%02X:%02X:%02X:%02X:%02X\n",
                      src_mac[0], src_mac[1], src_mac[2], src_mac[3], src_mac[4], src_mac[5]);
    }

    if (cmd.flags & CMD_FLAG_ESTOP) {
        trigger_soft_estop(SafetyTrip::USER_ESTOP, -1, "USER");
        return;
    }

    uint8_t sbuf[8];
    if (cmd.flags & CMD_FLAG_CLEAR_ERR) {
        if (damiao::pack_safe_special_cmd(0xFB, sbuf)) {
            for (int i = 0; i < NUM_JOINTS; ++i) send_can_frame(ARM_JOINTS[i].tx_id_mit, sbuf);
        }
    }
    if (cmd.flags & CMD_FLAG_RESET_ESTOP) {
        g_trip          = SafetyTrip::OK;
        g_fault_joint   = -1;
        g_wd_streak     = 0;
        g_track_streak  = 0;
        g_mode          = BaseMode::LISTEN_ONLY;
        g_preset_active = false;
        g_grip_ctrl.setCompliant();
        g_grip_last_req = -1.0f;
        capture_hold_pose();
        return;
    }
    if (g_trip != SafetyTrip::OK) return;

    // 保存当前物理姿态为自定义 FOLD 折叠收纳位（任何非急停态下均可保存，包括失能手摆好姿态后保存！）
    if (cmd.flags & CMD_FLAG_SAVE_FOLD) {
        float cur[NUM_ARM_JOINTS];
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) cur[i] = g_telem[i].q_model;
        save_fold_pose_nvs(cur);
    }

    // 单关节独立使能/失能（CMD_FLAG_SINGLE_JOINT）
    if ((cmd.flags & CMD_FLAG_SINGLE_JOINT) && cmd.single_joint_idx < NUM_JOINTS) {
        uint8_t j = cmd.single_joint_idx;
        if (cmd.flags & CMD_FLAG_DISABLE) {
            if (j < NUM_ARM_JOINTS) {
                g_mode          = BaseMode::LISTEN_ONLY;
                g_preset_active = false;
            } else {
                g_grip_ctrl.setCompliant();
            }
            if (damiao::pack_safe_special_cmd(0xFD, sbuf)) {
                send_can_frame(ARM_JOINTS[j].tx_id_mit, sbuf);
            }
            return;
        }
        if (cmd.flags & CMD_FLAG_ENABLE) {
            if (j < NUM_ARM_JOINTS) {
                if (damiao::pack_ram_ctrl_mode_cmd(ARM_JOINTS[j].tx_id_mit, 1U, sbuf)) {
                    send_can_frame(0x7FF, sbuf);
                }
                g_seq_stage = 2;
                g_seq_joint = j;
                g_seq_t0_ms = now;
            } else {
                // J7 绝不发 0x7FF，直接发 0xFC 使能
                if (damiao::pack_safe_special_cmd(0xFC, sbuf)) {
                    send_can_frame(ARM_JOINTS[6].tx_id_mit, sbuf);
                }
            }
            return;
        }
    }

    // 全 7 轴失能（可选失能后自动恢复 J1~J6 RAM 为 POS_VEL(2)）
    if (cmd.flags & CMD_FLAG_DISABLE) {
        g_mode          = BaseMode::LISTEN_ONLY;
        g_preset_active = false;
        g_seq_stage     = 0;
        g_grip_ctrl.setCompliant();
        g_grip_last_req  = -1.0f;
        if (damiao::pack_safe_special_cmd(0xFD, sbuf)) {
            for (int i = 0; i < NUM_JOINTS; ++i) send_can_frame(ARM_JOINTS[i].tx_id_mit, sbuf);
        }
        if ((cmd.flags & CMD_FLAG_RESTORE_POSVEL) || g_auto_restore_pv) {
            g_seq_stage = 3;
            g_seq_t0_ms = now;
        }
        return;
    }

    // 全 7 轴使能（仅 J1~J6 临时写 RAM RID=10=1，绝不写 J7）
    if (cmd.flags & CMD_FLAG_ENABLE) {
        g_mode          = BaseMode::LISTEN_ONLY;
        g_preset_active = false;
        g_grip_ctrl.setCompliant();
        g_grip_last_req  = -1.0f;
        capture_hold_pose();
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
            if (damiao::pack_ram_ctrl_mode_cmd(ARM_JOINTS[i].tx_id_mit, 1U, sbuf)) {
                send_can_frame(0x7FF, sbuf);
            }
        }
        g_seq_stage = 1;
        g_seq_t0_ms = now;
        return;
    }

    bool pc_active = (now - g_last_pc_tx_ms) < PC_HOST_IDLE_TIMEOUT_MS;
    if (pc_active) {
        if (g_mode != BaseMode::LISTEN_ONLY) {
            g_mode          = BaseMode::LISTEN_ONLY;
            g_preset_active = false;
            g_grip_ctrl.setCompliant();
        }
        return;
    }

    g_drag_scale = constrain(cmd.drag_scale, 0.0f, MAX_ALLOWED_GRAV_SCALE);
    if (std::isfinite(cmd.imp_scale) && cmd.imp_scale >= 0.4f) {
        g_imp_scale = constrain(cmd.imp_scale, 0.5f, 3.0f);
    }
    if (cmd.flags & CMD_FLAG_SYNC_PAYLOAD) {
        g_payload_g = std::min<uint16_t>(MAX_PAYLOAD_GRAMS, cmd.payload_g);
    }
    BaseMode target = static_cast<BaseMode>(cmd.req_mode);

    // 二级温度保护 (>= 125°C)：禁止启动新预设/轨迹（但允许回 FOLD 折叠位收臂或维持当前悬停）
    if (g_thermal.pause_125) {
        if (cmd.preset_id >= 1 && cmd.preset_id <= 3) {
            return;
        }
        if (target == BaseMode::TRAJ_PLAY && cmd.preset_id != 4) {
            target = BaseMode::HOLD_POS;
        }
    }

    bool wants_active = (target == BaseMode::HOLD_POS ||
                         target == BaseMode::ZERO_G_DRAG ||
                         target == BaseMode::TRAJ_PLAY ||
                         target == BaseMode::IMP_COMPLIANT);
    if (wants_active && !all_arm_joints_enabled()) {
        g_mode          = BaseMode::LISTEN_ONLY;
        g_preset_active = false;
        return;
    }

    if (target != g_mode) {
        if (target == BaseMode::HOLD_POS || target == BaseMode::TRAJ_PLAY || target == BaseMode::IMP_COMPLIANT) {
            capture_hold_pose();
            g_grace_until_ms = now + 650;
            g_grip_last_req  = -1.0f;
        } else {
            g_grip_ctrl.setCompliant();
            g_grip_last_req = -1.0f;
        }
        g_mode          = target;
        g_preset_active = false;
    }

    // J7 夹爪独立指令处理
    bool grip_allowed = (g_mode == BaseMode::HOLD_POS ||
                         g_mode == BaseMode::TRAJ_PLAY ||
                         g_mode == BaseMode::IMP_COMPLIANT);
    if (g_grip_ctrl.initialized && grip_allowed) {
        if (cmd.flags & CMD_FLAG_SOFT_REL) {
            g_grip_ctrl.triggerSoftRelease();
            g_grip_last_req = g_grip_ctrl.cfg.open_rad;
        } else if (cmd.flags & CMD_FLAG_GRIP_OPEN) {
            g_grip_ctrl.openFull();
            g_grip_last_req = g_grip_ctrl.cfg.open_rad;
        } else if (cmd.flags & CMD_FLAG_GRIP_GRASP) {
            float tlim = (cmd.gripper_torque_lim > 0.05f) ? cmd.gripper_torque_lim : -1.0f;
            g_grip_ctrl.grasp(tlim);
            g_grip_last_req = 0.0f;
        } else if (cmd.flags & CMD_FLAG_USE_GRIP_TGT) {
            float req_open = constrain(cmd.gripper_target_open, 0.0f, g_grip_ctrl.cfg.max_open_rad);
            if (g_grip_last_req < 0.0f || fabsf(req_open - g_grip_last_req) > 0.01f) {
                float tlim = (cmd.gripper_torque_lim > 0.05f) ? cmd.gripper_torque_lim : -1.0f;
                g_grip_ctrl.moveToAperture(req_open, tlim);
                g_grip_last_req = req_open;
            }
        }
    }

    // 预设位：1=OBS, 2=HOME, 3=READY, 4=FOLD(自定义折叠收纳位，绝无 [0,0,0,0,0,0])
    if (cmd.preset_id >= 1 && cmd.preset_id <= 4) {
        const float* dst = (cmd.preset_id == 1) ? POSE_OBSERVE_PARK
                         : (cmd.preset_id == 2) ? POSE_TAUGHT_HOME
                         : (cmd.preset_id == 3) ? POSE_GESTURE_READY
                                                : g_fold_pose_model;
        float max_dq = 0.0f;
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
            g_preset_q0[i] = g_telem[i].q_model;
            g_preset_q1[i] = dst[i];
            max_dq = std::max(max_dq, fabsf(g_preset_q1[i] - g_preset_q0[i]));
        }
        g_preset_dur_s   = std::max(1.8f, std::min(5.0f, max_dq / 0.48f + 0.9f));
        g_preset_t0_ms   = now;
        g_preset_active  = true;
        g_mode           = BaseMode::TRAJ_PLAY;
        capture_hold_pose();
        g_grace_until_ms = now + 650;
    } else if ((cmd.flags & CMD_FLAG_USE_ARM_TGT) &&
               !g_preset_active &&
               (g_mode == BaseMode::HOLD_POS || g_mode == BaseMode::TRAJ_PLAY || g_mode == BaseMode::IMP_COMPLIANT)) {
        // 单包目标步进护栏 (0.12 rad) + 软限位预钳位 + 速度前馈（送入无条件稳定 120Hz 临界阻尼平滑器）
        g_last_arm_tgt_ms = now;
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
            int8_t wk = ARM_JOINTS[i].is_wrapped ? g_j4_wrap_k : 0;
            if (!std::isfinite(cmd.q_target_model[i])) continue;
            float raw_tgt = damiao::model_to_raw(static_cast<uint8_t>(i), cmd.q_target_model[i], wk);
            raw_tgt = damiao::clamp_raw_target(static_cast<uint8_t>(i), raw_tgt, wk);
            float diff = raw_tgt - g_q_hold_raw[i];
            if (fabsf(diff) <= 0.12f) {
                g_q_hold_raw[i] = raw_tgt;
            } else {
                g_q_hold_raw[i] += (diff > 0.0f ? 0.12f : -0.12f);
            }
            if (g_mode == BaseMode::TRAJ_PLAY) {
                float v_m   = std::isfinite(cmd.v_target_model[i]) ? cmd.v_target_model[i] : 0.0f;
                float v_cap = (i < 3) ? 1.8f : 3.5f;
                g_v_hold_raw[i] = constrain(static_cast<float>(ARM_JOINTS[i].direction) * v_m, -v_cap, v_cap);
            } else {
                g_v_hold_raw[i] = 0.0f;
            }
        }
    }
}

static void process_config_packet(const ConfigPacket& cfg) {
    g_prefs.begin("dm_base", false);
    if (cfg.update_mask & 0x01) {
        gravity::set_gravity_params(cfg.grav_params);
        g_prefs.putBytes("grav10_m3", cfg.grav_params, sizeof(float) * 10);
        Serial.println("[CFG] Updated 10 gravity params (grav10_m3) & saved to NVS.");
    }
    if (cfg.update_mask & 0x02) {
        g_collision_scale = constrain(cfg.collision_scale, 0.3f, 3.0f);
        g_prefs.putFloat("coll_sc", g_collision_scale);
        Serial.printf("[CFG] Updated collision scale: %.2f\n", g_collision_scale);
    }
    if (cfg.update_mask & 0x04) {
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
            if (std::isfinite(cfg.fold_pose_model[i])) g_fold_pose_model[i] = cfg.fold_pose_model[i];
        }
        g_fold_saved = true;
        g_prefs.putBytes("fold6", g_fold_pose_model, sizeof(g_fold_pose_model));
        Serial.println("[CFG] Updated custom FOLD pose & saved to NVS.");
    }
    if (cfg.update_mask & 0x08) {
        g_auto_restore_pv = (cfg.auto_restore_posvel != 0);
        g_prefs.putBool("auto_pv", g_auto_restore_pv);
        Serial.printf("[CFG] Updated auto_restore_posvel: %d\n", (int)g_auto_restore_pv);
    }
    if (cfg.update_mask & 0x10) {
        g_payload_g = std::min<uint16_t>(MAX_PAYLOAD_GRAMS, cfg.payload_g);
        g_prefs.putUShort("pay_g", g_payload_g);
        Serial.printf("[CFG] Payload mass: %ug\n", (unsigned)g_payload_g);
    }
    g_prefs.end();
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void on_espnow_recv(const esp_now_recv_info* info, const uint8_t* data, int len) {
    const uint8_t* mac = info->src_addr;
#else
void on_espnow_recv(const uint8_t* mac, const uint8_t* data, int len) {
#endif
    if (len == sizeof(CommandPacket) && data[0] == PKT_MAGIC_CMD) {
        CommandPacket incoming;
        memcpy(&incoming, data, sizeof(CommandPacket));
        portENTER_CRITICAL(&g_rx_mux);
        g_rx_cmd_accum_flags |= (incoming.flags & CMD_ONESHOT_FLAG_MASK);
        if (incoming.preset_id != 0) g_rx_cmd_accum_preset = incoming.preset_id;
        if (incoming.flags & CMD_FLAG_SINGLE_JOINT) g_rx_cmd_accum_sjoint = incoming.single_joint_idx;
        g_rx_cmd_buf = incoming;
        memcpy(g_rx_cmd_mac, mac, 6);
        g_rx_cmd_pend = true;
        portEXIT_CRITICAL(&g_rx_mux);
    } else if (len == sizeof(ConfigPacket) && data[0] == PKT_MAGIC_CONFIG) {
        portENTER_CRITICAL(&g_rx_mux);
        memcpy(&g_rx_cfg_buf, data, sizeof(ConfigPacket));
        g_rx_cfg_pend = true;
        portEXIT_CRITICAL(&g_rx_mux);
    }
}

static void send_soft_estop_frames(const float q_model[NUM_ARM_JOINTS],
                                   const float q_raw[NUM_ARM_JOINTS]) {
    uint8_t frame[8];
    float tau_g[NUM_ARM_JOINTS];
    gravity::compute_gravity_with_payload_model(q_model, g_payload_g * 0.001f, tau_g);
    bool cut_ff = (g_trip == SafetyTrip::MOTOR_HW_FAULT || g_trip == SafetyTrip::TEMP_OVER_ESTOP);
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        int8_t wk = ARM_JOINTS[i].is_wrapped ? g_j4_wrap_k : 0;
        float stop_kd = std::min(5.0f, 0.85f * ARM_JOINTS[i].track_kd);
        float tff = cut_ff ? 0.0f : (0.60f * static_cast<float>(ARM_JOINTS[i].direction) * tau_g[i]);
        damiao::pack_mit_cmd(ARM_JOINTS[i], q_raw[i], 0.0f, 0.0f, stop_kd, tff, frame, wk);
        send_can_frame(ARM_JOINTS[i].tx_id_mit, frame);
    }
    damiao::pack_mit_cmd(ARM_JOINTS[6], g_telem[6].q_raw, 0.0f, 0.0f, 0.08f, 0.0f, frame);
    send_can_frame(ARM_JOINTS[6].tx_id_mit, frame);
}

void setup() {
    Serial.begin(115200);
    delay(250);
    Serial.println("\n=== DM-PocketTeach v2.0 Base Node (ESP32-WROOM-32, 120Hz M3-C3 Full FF) ===");

    g_prefs.begin("dm_base", true);
    if (g_prefs.isKey("grav10_m3")) {
        float saved[10];
        if (g_prefs.getBytes("grav10_m3", saved, sizeof(saved)) == sizeof(saved)) {
            gravity::set_gravity_params(saved);
            Serial.println("[NVS] Loaded custom M3 gravity params.");
        }
    }
    if (g_prefs.isKey("fold6")) {
        float saved_fold[NUM_ARM_JOINTS];
        if (g_prefs.getBytes("fold6", saved_fold, sizeof(saved_fold)) == sizeof(saved_fold)) {
            for (int i = 0; i < NUM_ARM_JOINTS; ++i) g_fold_pose_model[i] = saved_fold[i];
            g_fold_saved = true;
            Serial.println("[NVS] Loaded custom FOLD pose.");
        }
    }
    g_collision_scale = g_prefs.getFloat("coll_sc", 1.0f);
    g_auto_restore_pv = g_prefs.getBool("auto_pv", false);
    g_payload_g       = std::min<uint16_t>(MAX_PAYLOAD_GRAMS, g_prefs.getUShort("pay_g", 0));
    g_prefs.end();

    twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(PIN_CAN_TX, PIN_CAN_RX, TWAI_MODE_NORMAL);
    g_cfg.rx_queue_len = 64;
    g_cfg.tx_queue_len = 32;
    twai_timing_config_t t_cfg = TWAI_TIMING_CONFIG_1MBITS();
    twai_filter_config_t f_cfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&g_cfg, &t_cfg, &f_cfg) == ESP_OK && twai_start() == ESP_OK) {
        Serial.printf("[TWAI] 1Mbps OK (CAN_TX=%d)\n", BASE_ALLOW_CAN_TX);
    } else {
        Serial.println("[TWAI] INIT FAILED!");
    }

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    uint8_t my_mac[6];
    esp_read_mac(my_mac, ESP_MAC_WIFI_STA);
    Serial.printf("[BASE MAC] %02X:%02X:%02X:%02X:%02X:%02X\n",
                  my_mac[0], my_mac[1], my_mac[2], my_mac[3], my_mac[4], my_mac[5]);

    if (esp_now_init() == ESP_OK) {
        esp_now_register_recv_cb(on_espnow_recv);
        register_peer(BROADCAST_MAC);
        Serial.println("[ESPNOW] Ready (auto-discovery active).");
    }

    g_last_ctrl_us = micros();
    g_next_ctrl_us = g_last_ctrl_us + CTRL_PERIOD_US;
    g_last_hz_ms   = millis();
}

void loop() {
    uint32_t now = millis();

    // 1. 高速读取 1 Mbps CAN 反馈帧（全模式实时刷新 J4 分支与 J7 夹爪状态）
    twai_message_t msg;
    while (twai_receive(&msg, 0) == ESP_OK) {
        if (!msg.extd && !msg.rtr && msg.data_length_code == 8) {
            g_rx_sec++;
            JointTelemetry tmp;
            int idx = damiao::decode_feedback(msg.identifier, msg.data, now, tmp, g_j4_wrap_k);
            if (idx >= 0) {
                if (idx == 3 && !g_j4_branch_locked) {
                    g_j4_wrap_k        = damiao::compute_wrap_branch_k(3, tmp.q_raw);
                    g_j4_branch_locked = true;
                    tmp.q_model        = damiao::raw_to_model(3, tmp.q_raw, g_j4_wrap_k);
                    Serial.printf("[J4] Branch locked: q_raw=%.3f wrap_k=%d q_model=%.3f\n",
                                  tmp.q_raw, static_cast<int>(g_j4_wrap_k), tmp.q_model);
                }
                g_telem[idx] = tmp;

                if (idx == 6) {
                    GripperFeedback fb{tmp.q_raw, tmp.vel_raw, tmp.torque_raw, tmp.err_code};
                    bool was_init = g_grip_ctrl.initialized;
                    g_grip_ctrl.acceptFeedback(fb);
                    if (!was_init && g_grip_ctrl.initialized) {
                        Serial.printf("[GRIP] Init OK: raw=%.3f off=%.3f open=%.3f\n",
                                      tmp.q_raw, g_grip_ctrl.raw_offset, g_grip_ctrl.getOpenRad());
                    }
                }
            } else if (msg.identifier >= 0x01 && msg.identifier <= 0x07) {
                g_last_pc_tx_ms = now;
            }
        }
    }

    // 2. 在主线程安全消费 ESP-NOW 邮箱
    CommandPacket cmd_local{};
    uint8_t       cmd_mac[6] = {};
    bool          has_cmd    = false;
    ConfigPacket  cfg_local{};
    bool          has_cfg    = false;

    portENTER_CRITICAL(&g_rx_mux);
    if (g_rx_cmd_pend) {
        cmd_local             = g_rx_cmd_buf;
        cmd_local.flags      |= g_rx_cmd_accum_flags;
        if (cmd_local.preset_id == 0 && g_rx_cmd_accum_preset != 0) {
            cmd_local.preset_id = g_rx_cmd_accum_preset;
        }
        if ((cmd_local.flags & CMD_FLAG_SINGLE_JOINT) && g_rx_cmd_accum_sjoint < NUM_JOINTS) {
            cmd_local.single_joint_idx = g_rx_cmd_accum_sjoint;
        }
        g_rx_cmd_accum_flags  = 0;
        g_rx_cmd_accum_preset = 0;
        g_rx_cmd_accum_sjoint = 0;
        memcpy(cmd_mac, g_rx_cmd_mac, 6);
        g_rx_cmd_pend = false;
        has_cmd       = true;
    }
    if (g_rx_cfg_pend) {
        cfg_local     = g_rx_cfg_buf;
        g_rx_cfg_pend = false;
        has_cfg       = true;
    }
    portEXIT_CRITICAL(&g_rx_mux);

    if (has_cmd) process_cmd_packet(cmd_local, cmd_mac, now);
    if (has_cfg) process_config_packet(cfg_local);

    // 2b. 非阻塞使能/失能恢复状态机
    if (g_seq_stage != 0 && (now - g_seq_t0_ms >= 8)) {
        uint8_t sbuf[8];
        if (g_seq_stage == 1) {
            if (damiao::pack_safe_special_cmd(0xFC, sbuf)) {
                for (int i = 0; i < NUM_JOINTS; ++i) send_can_frame(ARM_JOINTS[i].tx_id_mit, sbuf);
            }
            capture_hold_pose();
        } else if (g_seq_stage == 2 && g_seq_joint < NUM_JOINTS) {
            if (damiao::pack_safe_special_cmd(0xFC, sbuf)) {
                send_can_frame(ARM_JOINTS[g_seq_joint].tx_id_mit, sbuf);
            }
        } else if (g_seq_stage == 3) {
            // 仅确认 1~6 轴均已失能后再写临时 RAM RID=10 = 2 (POS_VEL)
            bool all_dis = true;
            for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
                if (g_telem[i].online && g_telem[i].err_code == 0x1) { all_dis = false; break; }
            }
            if (all_dis) {
                for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
                    if (damiao::pack_ram_ctrl_mode_cmd(ARM_JOINTS[i].tx_id_mit, 2U, sbuf)) {
                        send_can_frame(0x7FF, sbuf);
                    }
                }
                Serial.println("[POS_VEL] Restored J1-J6 RAM to POS_VEL(2) after disable.");
            }
        }
        g_seq_stage = 0;
    }

    // 3. LISTEN_ONLY 50 Hz 无副作用 0xCC 状态刷新
    bool pc_active = (now - g_last_pc_tx_ms) < PC_HOST_IDLE_TIMEOUT_MS;
    if (g_mode == BaseMode::LISTEN_ONLY && !pc_active && g_seq_stage == 0 && (now - g_last_poll_ms >= 20)) {
        g_last_poll_ms = now;
        uint8_t rbuf[8];
        for (int i = 0; i < NUM_JOINTS; ++i) {
            damiao::pack_refresh_cmd(ARM_JOINTS[i].tx_id_mit, rbuf);
            send_can_frame(0x7FF, rbuf);
        }
    }

    // 4. 120 Hz 固定相位动力学、三级温保、看门狗与平滑 MIT 控制环
    uint32_t now_us = micros();
    if (static_cast<int32_t>(now_us - g_next_ctrl_us) >= 0) {
        float dt = static_cast<float>(now_us - g_last_ctrl_us) * 1e-6f;
        dt = std::max(0.002f, std::min(0.025f, dt));
        g_last_ctrl_us = now_us;
        g_next_ctrl_us += CTRL_PERIOD_US;
        if (static_cast<int32_t>(now_us - g_next_ctrl_us) > 25000) {
            g_next_ctrl_us = now_us + CTRL_PERIOD_US;
        }
        g_ctrl_sec++;

        g_thermal = motion::evaluate_thermal_state(g_telem);

        float q_model[NUM_ARM_JOINTS], q_raw[NUM_ARM_JOINTS], tau_meas[NUM_ARM_JOINTS];
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
            q_model[i]  = g_telem[i].q_model;
            q_raw[i]    = g_telem[i].q_raw;
            tau_meas[i] = g_telem[i].torque_raw;
        }
        const float payload_kg = static_cast<float>(g_payload_g) * 0.001f;
        gravity::compute_external_torque_residual(q_model, tau_meas, g_tau_ext, payload_kg);

        float tcp_xyz[3]{};
        gravity::compute_tcp_position(q_model, tcp_xyz);
        g_tcp_z_m = tcp_xyz[2];

        bool actively_controlling = (g_mode == BaseMode::HOLD_POS ||
                                     g_mode == BaseMode::ZERO_G_DRAG ||
                                     g_mode == BaseMode::TRAJ_PLAY ||
                                     g_mode == BaseMode::IMP_COMPLIANT);
        bool in_grace = (now < g_grace_until_ms);
        bool is_soft  = (g_mode == BaseMode::ZERO_G_DRAG || g_mode == BaseMode::IMP_COMPLIANT);

        int wd_joint = -1;
        SafetyTrip wd = motion::check_safety_watchdog(
            g_telem, g_tau_ext,
            is_soft,
            !in_grace && (g_mode == BaseMode::HOLD_POS || g_mode == BaseMode::TRAJ_PLAY),
            g_collision_scale,
            g_j4_wrap_k,
            (!in_grace && (g_mode == BaseMode::HOLD_POS || g_mode == BaseMode::TRAJ_PLAY)) ? g_q_smooth_raw : nullptr,
            now, g_last_cmd_ms,
            actively_controlling && g_handheld_paired,
            wd_joint);

        if (wd != SafetyTrip::OK) {
            bool immediate = (wd == SafetyTrip::MOTOR_HW_FAULT ||
                              wd == SafetyTrip::TEMP_OVER_ESTOP ||
                              wd == SafetyTrip::WIRELESS_TIMEOUT);
            if (immediate || ++g_wd_streak >= 3) {
                trigger_soft_estop(wd, wd_joint, "WD");
            }
        } else {
            g_wd_streak = 0;
        }

        uint8_t frame[8];
        if (g_mode == BaseMode::SOFT_ESTOP) {
            send_soft_estop_frames(q_model, q_raw);
        } else if (g_mode == BaseMode::ZERO_G_DRAG) {
            float tff[NUM_ARM_JOINTS];
            gravity::compute_drag_feedforward_raw(q_model, q_raw, g_drag_scale, g_j4_wrap_k, tff, nullptr, payload_kg);
            for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
                int8_t wk = ARM_JOINTS[i].is_wrapped ? g_j4_wrap_k : 0;
                damiao::pack_mit_cmd(ARM_JOINTS[i], q_raw[i], 0.0f, 0.0f, ARM_JOINTS[i].drag_kd, tff[i], frame, wk);
                send_can_frame(ARM_JOINTS[i].tx_id_mit, frame);
            }
            damiao::pack_mit_cmd(ARM_JOINTS[6], g_telem[6].q_raw, 0.0f, 0.0f, 0.06f, 0.0f, frame);
            send_can_frame(ARM_JOINTS[6].tx_id_mit, frame);
        } else if (g_mode == BaseMode::HOLD_POS || g_mode == BaseMode::TRAJ_PLAY || g_mode == BaseMode::IMP_COMPLIANT) {
            bool is_imp = (g_mode == BaseMode::IMP_COMPLIANT);

            if (g_preset_active) {
                float el = (now - g_preset_t0_ms) * 0.001f;
                auto smp = motion::scurve_zvd_scalar(el, g_preset_dur_s);
                for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
                    int8_t wk = ARM_JOINTS[i].is_wrapped ? g_j4_wrap_k : 0;
                    float qm  = g_preset_q0[i] + (g_preset_q1[i] - g_preset_q0[i]) * smp.s;
                    float qr  = damiao::model_to_raw(static_cast<uint8_t>(i), qm, wk);
                    g_q_hold_raw[i] = damiao::clamp_raw_target(static_cast<uint8_t>(i), qr, wk);
                    g_v_hold_raw[i] = static_cast<float>(ARM_JOINTS[i].direction) *
                                      (g_preset_q1[i] - g_preset_q0[i]) * smp.ds;
                }
                if (el >= g_preset_dur_s) {
                    g_preset_active = false;
                    g_mode          = BaseMode::HOLD_POS;
                    for (int i = 0; i < NUM_ARM_JOINTS; ++i) g_v_hold_raw[i] = 0.0f;
                }
            } else if (g_mode == BaseMode::TRAJ_PLAY && (now - g_last_arm_tgt_ms > 55)) {
                // 无线短暂丢包/停播时速度前馈平滑衰减归零，彻底杜绝过冲与抽搐
                for (int i = 0; i < NUM_ARM_JOINTS; ++i) g_v_hold_raw[i] *= 0.88f;
            }

            // 无条件稳定 120 Hz 临界阻尼速度前馈跟踪器（ζ=1.0 零振铃、-40dB/dec 滤除无线抖动、加速度硬护栏）
            int   track_fault_j = -1;
            float max_track_err = 0.0f;
            float q_des_model[NUM_ARM_JOINTS]  = {};
            float dq_des_model[NUM_ARM_JOINTS] = {};
            float dq_act_model[NUM_ARM_JOINTS] = {};
            float err_model[NUM_ARM_JOINTS]    = {};
            float max_dq_des = 0.0f;

            const float wn = g_preset_active ? 22.0f
                           : (g_mode == BaseMode::TRAJ_PLAY) ? 16.0f
                                                             : 13.5f;
            for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
                int8_t wk   = ARM_JOINTS[i].is_wrapped ? g_j4_wrap_k : 0;
                float dir_f = static_cast<float>(ARM_JOINTS[i].direction);
                float v_old = g_v_smooth_raw[i];
                float vref  = (g_mode == BaseMode::TRAJ_PLAY) ? g_v_hold_raw[i] : 0.0f;
                float acc   = wn * wn * (g_q_hold_raw[i] - g_q_smooth_raw[i])
                            + 2.0f * wn * (vref - g_v_smooth_raw[i]);
                float a_cap = (i < 3) ? 10.0f : 18.0f;
                acc = constrain(acc, -a_cap, a_cap);
                float v_cap = (i < 3) ? 1.8f : 3.5f;
                g_v_smooth_raw[i] = constrain(g_v_smooth_raw[i] + acc * dt, -v_cap, v_cap);
                g_q_smooth_raw[i] = damiao::clamp_raw_target(static_cast<uint8_t>(i),
                                                             g_q_smooth_raw[i] + g_v_smooth_raw[i] * dt, wk);

                // 严格基于期望轨迹提取平滑期望加速度 (不吃带噪 dq_act，EMA 0.35 抑制无线 50Hz 阶跃毛刺)
                float acc_eff_model = dir_f * ((g_v_smooth_raw[i] - v_old) / std::max(dt, 1e-4f));
                g_ddq_des_model[i] += 0.35f * (acc_eff_model - g_ddq_des_model[i]);

                q_des_model[i]  = damiao::raw_to_model(static_cast<uint8_t>(i), g_q_smooth_raw[i], wk);
                dq_des_model[i] = dir_f * g_v_smooth_raw[i];
                dq_act_model[i] = dir_f * g_telem[i].vel_raw;
                err_model[i]    = dir_f * (g_q_smooth_raw[i] - q_raw[i]);
                if (fabsf(dq_des_model[i]) > max_dq_des) max_dq_des = fabsf(dq_des_model[i]);

                float err = fabsf(g_q_smooth_raw[i] - q_raw[i]);
                if (err > max_track_err) { max_track_err = err; track_fault_j = i; }
            }

            // 仅在刚性模式检查硬跟踪熔断（IMP_COMPLIANT 允许手推顺从偏移）
            if (!is_imp && !in_grace && max_track_err > HARD_TRACK_FUSE_RAD) {
                if (max_track_err > 0.50f || ++g_track_streak >= 3) {
                    trigger_soft_estop(SafetyTrip::TRACK_ERR_WATCHDOG, track_fault_j, "TRACK");
                    send_soft_estop_frames(q_model, q_raw);
                }
            } else {
                g_track_streak = 0;
            }

            if (g_mode != BaseMode::SOFT_ESTOP) {
                float ramp_s = (now - g_ramp_start_ms) * 0.001f;

                if (is_imp) {
                    // IMP_COMPLIANT 柔顺阻抗模式：精确 M3 重力 (1.0x) + 轻度被动摩擦辅助 + 软限位墙
                    g_settle_i.step(dt, err_model, dq_des_model, dq_act_model, false, false);
                    float tau_g[NUM_ARM_JOINTS];
                    gravity::compute_gravity_with_payload_model(q_model, payload_kg, tau_g);

                    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
                        int8_t wk = ARM_JOINTS[i].is_wrapped ? g_j4_wrap_k : 0;
                        float imp_kd_sc = std::sqrt(g_imp_scale);
                        float base_kp   = IMP_KP[i] * g_imp_scale;
                        float base_kd   = std::min(5.0f, IMP_KD[i] * imp_kd_sc);
                        float kp, kd;
                        motion::soft_ramp_gains(ramp_s, base_kp, base_kd, kp, kd);

                        float dir_f     = static_cast<float>(ARM_JOINTS[i].direction);
                        float tau_g_raw = dir_f * tau_g[i];
                        float fric_ff   = IMP_FRIC_ASSIST_SCALE * m3::M3_FC0[i] *
                                          std::tanh(g_telem[i].vel_raw / 0.06f);

                        float wall_raw = 0.0f;
                        if (!ARM_JOINTS[i].is_continuous) {
                            float r_lo, r_hi;
                            damiao::shifted_raw_bounds(static_cast<uint8_t>(i), wk, r_lo, r_hi);
                            if (q_raw[i] < r_lo + WALL_MARGIN_RAD) {
                                wall_raw = std::min(WALL_MAX_TORQUE, WALL_STIFFNESS * ((r_lo + WALL_MARGIN_RAD) - q_raw[i]));
                            } else if (q_raw[i] > r_hi - WALL_MARGIN_RAD) {
                                wall_raw = std::max(-WALL_MAX_TORQUE, -WALL_STIFFNESS * (q_raw[i] - (r_hi - WALL_MARGIN_RAD)));
                            }
                        }

                        float lim = ARM_JOINTS[i].torque_clamp;
                        float tff_raw = constrain(tau_g_raw + fric_ff + wall_raw, -lim, lim);
                        damiao::pack_mit_cmd(ARM_JOINTS[i], g_q_smooth_raw[i], 0.0f,
                                             kp, kd, tff_raw, frame, wk);
                        send_can_frame(ARM_JOINTS[i].tx_id_mit, frame);
                    }
                } else {
                    // HOLD_POS / TRAJ_PLAY：1:1 封板 C3_m3_full 逆动力学前馈 + 补丁1 (J2/J3 SettleMicroIntegrator)
                    float tau_c3_model[NUM_ARM_JOINTS];
                    float tau_g_m3[NUM_ARM_JOINTS];
                    m3::compute_c3_feedforward_model(q_des_model, dq_des_model, g_ddq_des_model,
                                                     payload_kg, tau_c3_model, tau_g_m3);

                    // 兼容 Web Studio 自定义 10 参数重力微调（默认与 M3 完全重合，差值为 0）
                    float tau_g_custom[NUM_ARM_JOINTS];
                    gravity::compute_gravity_with_payload_model(q_des_model, payload_kg, tau_g_custom);

                    bool in_settle_win  = !g_preset_active && (max_dq_des < 0.03f);
                    bool contact_active = (fabsf(g_tau_ext[1]) > 2.5f || fabsf(g_tau_ext[2]) > 2.5f);
                    g_settle_i.step(dt, err_model, dq_des_model, dq_act_model, in_settle_win, contact_active);

                    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
                        int8_t wk = ARM_JOINTS[i].is_wrapped ? g_j4_wrap_k : 0;
                        float kp, kd;
                        motion::soft_ramp_gains(ramp_s, ARM_JOINTS[i].track_kp, ARM_JOINTS[i].track_kd, kp, kd);

                        float dir_f     = static_cast<float>(ARM_JOINTS[i].direction);
                        float g_delta   = tau_g_custom[i] - tau_g_m3[i];
                        float lim       = ARM_JOINTS[i].torque_clamp;
                        float tff_model = constrain(tau_c3_model[i] + g_delta + g_settle_i.tau_i[i], -lim, lim);
                        float tff_raw   = dir_f * tff_model;
                        damiao::pack_mit_cmd(ARM_JOINTS[i], g_q_smooth_raw[i], g_v_smooth_raw[i],
                                             kp, kd, tff_raw, frame, wk);
                        send_can_frame(ARM_JOINTS[i].tx_id_mit, frame);
                    }
                }

                if (g_grip_ctrl.initialized) {
                    GripperMitCmd gc = g_grip_ctrl.step(dt);
                    damiao::pack_mit_cmd(ARM_JOINTS[6], gc.p_des_raw, gc.v_des, gc.kp, gc.kd, gc.t_ff, frame);
                    send_can_frame(ARM_JOINTS[6].tx_id_mit, frame);
                }
            }
        }
    }

    // 5. 30 Hz 发送 ESP-NOW 遥测包给手持端（含三级温保 + 故障黑匣子）
    if (now - g_last_telem_ms >= 33) {
        g_last_telem_ms = now;
        TelemetryPacket pkt{};
        pkt.magic          = PKT_MAGIC_TELEM;
        pkt.mode           = static_cast<uint8_t>(g_mode);
        pkt.safety_trip    = static_cast<uint8_t>(g_trip);
        pkt.fault_joint    = static_cast<int8_t>(g_fault_joint);
        pkt.seq            = g_telem_seq++;
        pkt.can_rx_hz      = g_can_rx_hz;
        pkt.ctrl_hz        = g_ctrl_hz;
        pkt.gripper_mode   = static_cast<uint8_t>(g_grip_ctrl.mode);
        pkt.j4_wrap_k      = g_j4_wrap_k;
        pkt.temp_max_c     = g_thermal.max_temp_c;
        pkt.temp_max_joint = g_thermal.hottest_joint;

        uint8_t sf = 0;
        if (pc_active)                     sf |= TELEM_FLAG_PC_ACTIVE;
        if (BASE_ALLOW_CAN_TX)             sf |= TELEM_FLAG_CAN_TX_EN;
        if (g_grip_ctrl.initialized)       sf |= TELEM_FLAG_GRIP_INITED;
        if (g_grip_ctrl.isHoldingObject()) sf |= TELEM_FLAG_GRIP_HOLDING;
        if (g_preset_active)               sf |= TELEM_FLAG_PRESET_RUN;
        if (g_fold_saved)                  sf |= TELEM_FLAG_FOLD_SAVED;
        if (g_thermal.warn_110)            sf |= TELEM_FLAG_TEMP_WARN;
        if (g_thermal.pause_125)           sf |= TELEM_FLAG_TEMP_PAUSE;
        pkt.status_flags = sf;

        for (int i = 0; i < NUM_JOINTS; ++i) {
            bool fresh = g_telem[i].online && (now - g_telem[i].last_rx_ms <= JOINT_STALE_TIMEOUT_MS);
            if (fresh) pkt.online_mask |= (1U << i);
            pkt.err_code[i]   = g_telem[i].err_code;
            pkt.q_model[i]    = (i == 6 && g_grip_ctrl.initialized) ? g_grip_ctrl.getOpenRad() : g_telem[i].q_model;
            pkt.tau_raw[i]    = g_telem[i].torque_raw;
            pkt.temp_rotor[i] = std::max(g_telem[i].temp_mos_c, g_telem[i].temp_rotor_c);
        }
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
            pkt.tau_ext[i] = g_tau_ext[i];
            if (g_mode == BaseMode::HOLD_POS || g_mode == BaseMode::TRAJ_PLAY || g_mode == BaseMode::IMP_COMPLIANT) {
                int8_t wk = ARM_JOINTS[i].is_wrapped ? g_j4_wrap_k : 0;
                pkt.q_des_model[i] = damiao::raw_to_model(static_cast<uint8_t>(i), g_q_smooth_raw[i], wk);
            } else {
                pkt.q_des_model[i] = g_telem[i].q_model;
            }
        }
        pkt.tcp_z_m   = g_tcp_z_m;
        pkt.payload_g = g_payload_g;

        pkt.fault_hist_count = g_fault_hist_count;
        for (int i = 0; i < FAULT_HIST_CAP; ++i) {
            pkt.fault_hist_code[i]  = g_fault_hist[i].code;
            pkt.fault_hist_joint[i] = g_fault_hist[i].joint;
            uint32_t age_s = (i < g_fault_hist_count) ? ((now - g_fault_hist[i].ts_ms) / 1000U) : 0U;
            pkt.fault_hist_age_s[i] = static_cast<uint16_t>(std::min<uint32_t>(65535U, age_s));
        }

        const uint8_t* dst = g_handheld_paired ? g_handheld_mac : BROADCAST_MAC;
        esp_now_send(dst, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
    }

    // 6. 每秒统计 CAN 与控制环频率
    if (now - g_last_hz_ms >= 1000) {
        g_can_rx_hz  = static_cast<uint16_t>(g_rx_sec);
        g_ctrl_hz    = static_cast<uint16_t>(g_ctrl_sec);
        g_rx_sec     = 0;
        g_ctrl_sec   = 0;
        g_last_hz_ms = now;
    }
}
