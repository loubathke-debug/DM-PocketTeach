#pragma once
#ifndef DM_POCKET_TEACH_ESPNOW_PACKETS_H
#define DM_POCKET_TEACH_ESPNOW_PACKETS_H
#include <cstdint>
#include "arm_config.h"

// ============================================================
// DM-PocketTeach v1.4 — 双板 ESP-NOW 无线协议
// 底座 ESP32-WROOM-32 <-> 手持 ESP32-S3
// 支持免填 MAC 自动发现配对，全部包体严格 <= 250 字节
// ============================================================

constexpr uint8_t PKT_MAGIC_TELEM  = 0xD1;
constexpr uint8_t PKT_MAGIC_CMD    = 0xD2;
constexpr uint8_t PKT_MAGIC_CONFIG = 0xD3;

enum class BaseMode : uint8_t {
    LISTEN_ONLY   = 0,  // 只读副屏（PC 上位机在线或等待接管）
    HOLD_POS      = 1,  // 位置保持 + 重力/摩擦前馈 (0.95) + 冻结悬停积分
    ZERO_G_DRAG   = 2,  // 零重力拖动 (0.84) + 关节软限位虚拟墙
    TRAJ_PLAY     = 3,  // 120 Hz 无条件稳定临界阻尼前馈平滑轨迹与路点跟踪
    SOFT_ESTOP    = 4,  // 高阻尼蜂蜜缓降软停（急停/碰撞/失联/超温）
    IMP_COMPLIANT = 5,  // 柔顺阻抗模式 (IMP + GRAV：低刚度手推可弹性回位)
};

enum class SafetyTrip : uint8_t {
    OK                 = 0,
    MOTOR_HW_FAULT     = 1,
    TEMP_OVER_ESTOP    = 2,
    VEL_WATCHDOG       = 3,
    TRACK_ERR_WATCHDOG = 4,
    WIRELESS_TIMEOUT   = 5,
    COLLISION_DETECTED = 6,
    USER_ESTOP         = 7,
    HARD_LIMIT_PUSH    = 8,
};

// CommandPacket::flags 位定义 (uint16_t)
constexpr uint16_t CMD_FLAG_ENABLE         = (1U << 0);   // 使能（全 7 轴或配合 SINGLE_JOINT 单轴）
constexpr uint16_t CMD_FLAG_DISABLE        = (1U << 1);   // 失能（全 7 轴或配合 SINGLE_JOINT 单轴）
constexpr uint16_t CMD_FLAG_CLEAR_ERR      = (1U << 2);   // 清错 0xFB
constexpr uint16_t CMD_FLAG_ESTOP          = (1U << 3);   // 急停软降
constexpr uint16_t CMD_FLAG_RESET_ESTOP    = (1U << 4);   // 复位急停锁存
constexpr uint16_t CMD_FLAG_USE_ARM_TGT    = (1U << 5);   // 下发 J1-J6 目标角 (+ 速度前馈)
constexpr uint16_t CMD_FLAG_USE_GRIP_TGT   = (1U << 6);   // 下发 J7 开度目标
constexpr uint16_t CMD_FLAG_GRIP_OPEN      = (1U << 7);   // J7 一键全开 (5.45 rad, 0.85 Nm)
constexpr uint16_t CMD_FLAG_GRIP_GRASP     = (1U << 8);   // J7 一键柔顺抓握 (0.35 Nm)
constexpr uint16_t CMD_FLAG_SOFT_REL       = (1U << 9);   // J7 三段式软释放
constexpr uint16_t CMD_FLAG_SAVE_FOLD      = (1U << 10);  // 将当前 J1-J6 姿态存为自定义 FOLD 折叠位 (NVS)
constexpr uint16_t CMD_FLAG_RESTORE_POSVEL = (1U << 11);  // 失能后自动将 J1-J6 RAM 恢复回 POS_VEL(2)
constexpr uint16_t CMD_FLAG_SINGLE_JOINT   = (1U << 12);  // 仅对 single_joint_idx (0..6) 执行使能/失能
constexpr uint16_t CMD_FLAG_SYNC_PAYLOAD   = (1U << 13);  // 实时同步末端临时负载质量 payload_g

// 单次边沿事件标志掩码（供底座跨核邮箱 OR 累积，杜绝连发包覆盖丢事件！）
constexpr uint16_t CMD_ONESHOT_FLAG_MASK =
    CMD_FLAG_ENABLE | CMD_FLAG_DISABLE | CMD_FLAG_CLEAR_ERR | CMD_FLAG_ESTOP |
    CMD_FLAG_RESET_ESTOP | CMD_FLAG_GRIP_OPEN | CMD_FLAG_GRIP_GRASP |
    CMD_FLAG_SOFT_REL | CMD_FLAG_SAVE_FOLD | CMD_FLAG_RESTORE_POSVEL |
    CMD_FLAG_SINGLE_JOINT | CMD_FLAG_SYNC_PAYLOAD;

// TelemetryPacket::status_flags 位定义
constexpr uint8_t TELEM_FLAG_PC_ACTIVE    = (1U << 0);
constexpr uint8_t TELEM_FLAG_CAN_TX_EN    = (1U << 1);
constexpr uint8_t TELEM_FLAG_GRIP_INITED  = (1U << 2);
constexpr uint8_t TELEM_FLAG_GRIP_HOLDING = (1U << 3);
constexpr uint8_t TELEM_FLAG_PRESET_RUN   = (1U << 4);
constexpr uint8_t TELEM_FLAG_FOLD_SAVED   = (1U << 5);  // 底座 NVS 已保存自定义 FOLD 折叠位
constexpr uint8_t TELEM_FLAG_TEMP_WARN    = (1U << 6);  // >= 110°C 一级高温预警
constexpr uint8_t TELEM_FLAG_TEMP_PAUSE   = (1U << 7);  // >= 125°C 二级高温暂停新任务

constexpr uint8_t FAULT_HIST_CAP = 4;

#pragma pack(push, 1)
struct TelemetryPacket {
    uint8_t  magic;                           // PKT_MAGIC_TELEM
    uint8_t  mode;                            // BaseMode
    uint8_t  safety_trip;                     // SafetyTrip
    int8_t   fault_joint;                     // -1 或 0..6
    uint16_t seq;
    uint8_t  online_mask;                     // bit0..6 = J1..J7
    uint8_t  status_flags;                    // TELEM_FLAG_*
    uint8_t  gripper_mode;                    // MitGripperController::Mode
    int8_t   j4_wrap_k;                       // J4 上电锁定的 2*pi 分支偏移圈数
    uint8_t  temp_max_c;                      // 全 7 轴最高温 (MOS/转子较大值)
    int8_t   temp_max_joint;                  // 最高温关节索引 (0..6)
    uint8_t  err_code[NUM_JOINTS];            // 高4位状态码
    float    q_model[NUM_JOINTS];             // rad (J7 为实测张开度 0..5.70 rad)
    float    q_des_model[NUM_ARM_JOINTS];     // 底座 120Hz 实际期望模型角 (供掌上示波器)
    float    tau_raw[NUM_JOINTS];             // 电机实测力矩 (Nm)
    float    tau_ext[NUM_ARM_JOINTS];         // 外力矩残差 (Nm)
    uint8_t  temp_rotor[NUM_JOINTS];          // degC
    uint16_t can_rx_hz;
    uint16_t ctrl_hz;                         // 底座控制环实测频率 (目标 120 Hz)
    float    tcp_z_m;                         // 底座实时正运动学 TCP Z (m)
    uint16_t payload_g;                       // 底座当前生效末端附加负载 (g)
    uint8_t  fault_hist_count;                // 黑匣子已记录故障数 (0..4)
    uint8_t  fault_hist_code[FAULT_HIST_CAP]; // 最近 4 条故障码 (最新在 [0])
    int8_t   fault_hist_joint[FAULT_HIST_CAP];// 对应关节 (-1 或 0..6)
    uint16_t fault_hist_age_s[FAULT_HIST_CAP];// 距今秒数
};

struct CommandPacket {
    uint8_t  magic;                           // PKT_MAGIC_CMD
    uint8_t  req_mode;                        // BaseMode
    uint16_t seq;
    uint16_t flags;                           // CMD_FLAG_*
    uint8_t  preset_id;                       // 0=无, 1=OBS, 2=HOME, 3=READY, 4=FOLD(自定义折叠位)
    uint8_t  single_joint_idx;                // 0..6 (仅 CMD_FLAG_SINGLE_JOINT 有效)
    float    drag_scale;                      // 0.0..0.95 (默认 0.84)
    float    imp_scale;                       // 0.5..3.0 (IMP+G 刚度倍率，默认 1.6)
    float    q_target_model[NUM_ARM_JOINTS];  // J1-J6 目标模型角 (rad)
    float    v_target_model[NUM_ARM_JOINTS];  // J1-J6 目标速度前馈 (rad/s)
    float    gripper_target_open;             // J7 目标张开度: 0.0..5.7004 rad
    float    gripper_torque_lim;              // <=0 由底座按开合方向自动选用标定力矩
    uint16_t payload_g;                       // 0..500 g 末端附加负载质量 (CMD_FLAG_SYNC_PAYLOAD 时生效)
};

struct ConfigPacket {
    uint8_t  magic;                           // PKT_MAGIC_CONFIG
    uint16_t seq;
    uint8_t  update_mask;                     // bit0=grav10, bit1=coll, bit2=fold, bit3=autopv, bit4=payload
    float    grav_params[10];                 // 10 个实机重力基参数热更新
    float    collision_scale;                 // 碰撞灵敏度倍率 (0.3..3.0)
    float    fold_pose_model[NUM_ARM_JOINTS]; // 自定义 FOLD 折叠位 (rad)
    uint8_t  auto_restore_posvel;             // 1 = 失能后自动恢复 J1-J6 RAM 为 POS_VEL(2)
    uint16_t payload_g;                       // 末端临时负载质量 (0..500 g)
};
#pragma pack(pop)

static_assert(sizeof(TelemetryPacket) <= 250, "TelemetryPacket > 250B");
static_assert(sizeof(CommandPacket)   <= 250, "CommandPacket > 250B");
static_assert(sizeof(ConfigPacket)    <= 250, "ConfigPacket > 250B");

#endif  // DM_POCKET_TEACH_ESPNOW_PACKETS_H
