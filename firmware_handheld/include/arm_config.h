#pragma once
#ifndef DM_POCKET_TEACH_ARM_CONFIG_H
#define DM_POCKET_TEACH_ARM_CONFIG_H
#include <cstdint>

// ============================================================
// DM-PocketTeach v1.4 — reBot B601-DM 实机 1:1 精确参数表
// 严禁向电机发送 0xFE (写零点)、0xAA (写 Flash) 或修改 7 号模式！
// ============================================================

// 安全总开关：0 = CAN 只读自检模式；1 = 允许发送控制帧
#ifndef BASE_ALLOW_CAN_TX
#define BASE_ALLOW_CAN_TX 0
#endif

constexpr uint8_t NUM_ARM_JOINTS = 6;
constexpr uint8_t NUM_JOINTS     = 7;  // J1..J6 + J7 Gripper

enum class MotorModel : uint8_t {
    DM4340 = 0,
    DM4310 = 1,
};

struct JointConfig {
    const char* name;
    MotorModel  model;
    uint16_t    tx_id_mit;
    uint16_t    tx_id_posvel;
    uint16_t    rx_master_id;
    float       p_max;
    float       v_max;
    float       t_max;
    int8_t      direction;
    float       offset_rad;
    float       raw_min;
    float       raw_max;
    bool        is_wrapped;
    bool        is_continuous;
    bool        is_gripper;
    float       track_kp;
    float       track_kd;
    float       drag_kd;
    float       friction_nm;
    float       torque_clamp;
    float       vel_wd_track;
    float       vel_wd_drag;
    float       collision_tau_nm;  // 无传感器碰撞检测外力矩残差阈值 (Nm)
};

// 120Hz 真机 FFT 标定最优 MIT 增益 + 封板 M3 辨识库仑静摩擦 fc0（对齐 uni_arm_dynamics_platform）：
// - J1-J3 (DM4340): 高阻尼锁死悬臂低频共振
// - J5-J6 (DM4310): 柔化增益消除腕部细碎高频发抖
constexpr JointConfig ARM_JOINTS[NUM_JOINTS] = {
    // name,   model,              tx_m,  tx_pv, rx_id, pmax,  vmax,  tmax, dir, offset,    rmin,     rmax,     wrap,  cont,  grip,  tkp,   tkd,  dkd,  fric,   clamp, vtr,  vdr,  coll
    {"J1",   MotorModel::DM4340, 0x01, 0x101, 0x0B, 12.5f,  8.0f, 28.0f,  +1, -0.0322f, -3.1400f, +1.9659f, false, false, false, 88.0f, 3.50f, 0.45f, 0.2893f,  2.0f, 2.0f, 5.0f, 4.5f},
    {"J2",   MotorModel::DM4340, 0x02, 0x102, 0x0C, 12.5f,  8.0f, 28.0f,  +1, -1.5429f, -1.5700f, +1.1500f, false, false, false, 92.0f, 4.90f, 0.85f, 0.3211f, 14.0f, 2.0f, 5.0f, 6.0f},
    {"J3",   MotorModel::DM4340, 0x03, 0x103, 0x0D, 12.5f,  8.0f, 28.0f,  +1, -1.6535f, -1.8000f, +0.7600f, false, false, false, 90.0f, 4.60f, 0.85f, 0.4788f, 11.0f, 2.0f, 5.0f, 5.0f},
    {"J4",   MotorModel::DM4310, 0x04, 0x104, 0x0E, 12.5f, 30.0f, 10.0f,  +1, +3.1043f, -6.0000f, -1.5700f,  true, false, false, 56.0f, 1.40f, 0.25f, 0.0897f,  2.0f, 4.5f, 9.5f, 2.8f},
    {"J5",   MotorModel::DM4310, 0x05, 0x105, 0x0F, 12.5f, 30.0f, 10.0f,  -1, +0.0711f, -1.8200f, +1.3900f, false, false, false, 58.0f, 1.25f, 0.25f, 0.1230f,  2.5f, 4.5f, 9.5f, 2.5f},
    {"J6",   MotorModel::DM4310, 0x06, 0x106, 0x10, 12.5f, 30.0f, 10.0f,  +1, +1.5613f, -12.500f, +12.500f, false,  true, false, 30.0f, 0.75f, 0.15f, 0.0749f,  1.5f, 4.5f, 9.5f, 2.0f},
    {"GRIP", MotorModel::DM4310, 0x07, 0x000, 0x17, 12.5f, 30.0f, 10.0f,  -1, +7.1056f, +1.4052f, +7.1056f, false, false,  true,  3.0f, 0.22f, 0.06f, 0.1600f,  1.20f, 8.0f, 8.0f, 1.5f},
};

// 重力与摩擦补偿参数（1:1 对齐封板 M3 Frozen: m3_frozen_bundle.json & m3_fast_feedforward.py）
constexpr float DEFAULT_TEACH_SCALE    = 0.90f;
constexpr float DEFAULT_GRAV_SCALE     = 1.00f;
constexpr float MAX_ALLOWED_GRAV_SCALE = 0.95f;
constexpr float FRICTION_FF_SCALE      = 0.85f;
constexpr float FRICTION_VEL_KNEE      = 0.04f;
constexpr float LOAD_FRIC_VEL_EPS      = 0.04f;
constexpr float LOAD_FRIC_MU[NUM_ARM_JOINTS]     = {0.0f, 0.112568f, 0.093725f, 0.0f, 0.0f, 0.0f};
constexpr float TRACK_KI[NUM_ARM_JOINTS]         = {0.0f, 180.0f, 160.0f, 0.0f, 0.0f, 0.0f};
constexpr float TRACK_I_CLAMP[NUM_ARM_JOINTS]    = {0.0f, 1.65f, 1.50f, 0.0f, 0.0f, 0.0f};
constexpr float TRACK_I_DEADBAND_RAD             = 0.0020f;
constexpr float SOFT_RAMP_DURATION_S             = 0.55f;

// IMP + GRAV 柔顺阻抗专用低刚度/轻阻尼参数（轻推即明显让位，松手温柔弹回原位）
constexpr float IMP_KP[NUM_ARM_JOINTS]           = {6.0f, 8.5f, 8.0f, 3.5f, 3.2f, 2.0f};
constexpr float IMP_KD[NUM_ARM_JOINTS]           = {0.75f, 1.15f, 1.10f, 0.35f, 0.30f, 0.20f};
constexpr float IMP_FRIC_ASSIST_SCALE            = 0.45f;

// 拖动模式关节空间虚拟软限位墙
constexpr float WALL_MARGIN_RAD   = 0.06f;
constexpr float WALL_STIFFNESS    = 28.0f;
constexpr float WALL_MAX_TORQUE   = 2.5f;

// 末端临时负载质量补偿上限 (g)，作用于 TCP 质心点（安全不发散）
constexpr uint16_t MAX_PAYLOAD_GRAMS = 500;

// 7 号夹爪实测标定参数（来自 hardware/dynamics/gripper_calibration.json）
constexpr float GRIPPER_FULL_OPEN_RAW    = 1.405165f;
constexpr float GRIPPER_FULL_CLOSE_RAW   = 7.105554f;
constexpr float GRIPPER_MAX_OPEN_RAD     = 5.700389f;
constexpr float GRIPPER_COMMON_OPEN_RAD  = 5.4504f;
constexpr float GRIPPER_OPEN_TORQUE_NM   = 0.85f;
constexpr float GRIPPER_JOG_TORQUE_NM    = 0.55f;
constexpr float GRIPPER_CLOSE_TORQUE_NM  = 0.35f;
constexpr float GRIPPER_SPEED_RAD_S      = 1.60f;
constexpr float RELEASE_UNLOAD_S         = 0.18f;
constexpr float RELEASE_SPEED_RAD_S      = 0.45f;
constexpr float RELEASE_ACCEL_S          = 0.12f;
constexpr float RELEASE_TRAVEL_RAD       = 0.28f;

// 安全看门狗与超时参数
constexpr float    MAX_TRACK_ERR_RAD       = 0.38f;
constexpr float    HARD_TRACK_FUSE_RAD     = 0.35f;
constexpr float    TARGET_MARGIN_RAD       = 0.015f;
constexpr uint8_t  TEMP_WARN_C             = 110;
constexpr uint8_t  TEMP_PAUSE_C            = 125;
constexpr uint8_t  TEMP_ESTOP_C            = 140;
constexpr uint32_t JOINT_STALE_TIMEOUT_MS  = 500;
constexpr uint32_t WIRELESS_TIMEOUT_MS     = 1500;
constexpr uint32_t PC_HOST_IDLE_TIMEOUT_MS = 1500;

// 实机教学预设位（URDF 模型空间 rad，绝不提供 [0,0,0,0,0,0] 防扯线）
constexpr float POSE_OBSERVE_PARK[NUM_ARM_JOINTS]  = {-1.5034f, +0.0429f, +0.0343f, +0.0147f, +0.6248f, -0.0337f};
constexpr float POSE_TAUGHT_HOME[NUM_ARM_JOINTS]   = {-1.4744f, +0.0115f, +0.2071f, +0.1132f, +0.2819f, +0.0296f};
constexpr float POSE_GESTURE_READY[NUM_ARM_JOINTS] = {-1.4200f, +0.1800f, +0.3800f,  0.0000f, +0.2000f,  0.0000f};

#endif  // DM_POCKET_TEACH_ARM_CONFIG_H
