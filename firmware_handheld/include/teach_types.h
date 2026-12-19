#pragma once
#ifndef DM_POCKET_TEACH_TEACH_TYPES_H
#define DM_POCKET_TEACH_TEACH_TYPES_H
#include <cstdint>
#include <cstddef>
#include <algorithm>
#include "arm_config.h"

// ============================================================
// DM-PocketTeach v1.4 — 路点序列数据结构 & 示波器环形缓存（纯 C++17，支持主机单测）
// ============================================================

constexpr size_t MAX_WAYPOINTS = 16;

enum class WptGripAct : uint8_t {
    KEEP     = 0,  // 保持当前夹爪状态
    OPEN     = 1,  // 全张开 (5.45 rad)
    GRASP    = 2,  // 恒力柔顺抓握 (0.35 Nm)
    SOFT_REL = 3,  // 三段式软释放
};

enum class WptSegType : uint8_t {
    JOINT_ZVD = 0,  // 关节空间 S-Curve + ZVD 抑振平滑
    CART_SE3  = 1,  // 笛卡尔空间 SE(3) 测地线直线 + 4 步牛顿微修
};

struct Waypoint {
    float      q[NUM_ARM_JOINTS];
    float      grip_open;
    WptGripAct grip_act;
    WptSegType seg_type;
};

inline const char* wpt_grip_label(WptGripAct a) {
    switch (a) {
        case WptGripAct::KEEP:     return "KEEP";
        case WptGripAct::OPEN:     return "OPEN";
        case WptGripAct::GRASP:    return "GRASP";
        case WptGripAct::SOFT_REL: return "REL";
        default:                   return "KEEP";
    }
}

inline const char* wpt_seg_label(WptSegType s) {
    return (s == WptSegType::CART_SE3) ? "LIN" : "JNT";
}

// 示波器环形缓存（Core 1 写入，Core 0 在自旋锁内极速拷贝单通道 200 点渲染）
constexpr size_t SCOPE_CAP = 200;

enum class ScopeChan : uint8_t {
    POS_DUAL = 0,  // q_act (主) + q_des (对比) [rad]
    ERR_MRAD = 1,  // (q_des - q_act) * 1000 [mrad]
    TAU_EXT  = 2,  // 外力矩残差 [Nm]
};

struct ScopeSample {
    float q_act[NUM_ARM_JOINTS];
    float q_des[NUM_ARM_JOINTS];
    float tau_ext[NUM_ARM_JOINTS];
};

struct ScopeRing {
    ScopeSample buf[SCOPE_CAP]{};
    uint16_t    head  = 0;
    uint16_t    count = 0;

    void clear() {
        head  = 0;
        count = 0;
    }

    void push(const float q_act[NUM_ARM_JOINTS],
              const float q_des[NUM_ARM_JOINTS],
              const float tau_ext[NUM_ARM_JOINTS]) {
        ScopeSample& s = buf[head];
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
            s.q_act[i]   = q_act[i];
            s.q_des[i]   = q_des[i];
            s.tau_ext[i] = tau_ext[i];
        }
        head = static_cast<uint16_t>((head + 1U) % SCOPE_CAP);
        if (count < SCOPE_CAP) count++;
    }

    // 按时间从旧到新提取单轴通道数据（供 Core 0 锁内 2us 极速快照）
    uint16_t extract(uint8_t joint, ScopeChan ch,
                     float out_a[SCOPE_CAP], float out_b[SCOPE_CAP]) const {
        if (joint >= NUM_ARM_JOINTS || count == 0) return 0;
        uint16_t n     = count;
        uint16_t start = (count < SCOPE_CAP) ? 0U : head;
        for (uint16_t k = 0; k < n; ++k) {
            const ScopeSample& s = buf[(start + k) % SCOPE_CAP];
            if (ch == ScopeChan::POS_DUAL) {
                out_a[k] = s.q_act[joint];
                out_b[k] = s.q_des[joint];
            } else if (ch == ScopeChan::ERR_MRAD) {
                out_a[k] = (s.q_des[joint] - s.q_act[joint]) * 1000.0f;
                out_b[k] = 0.0f;
            } else {
                out_a[k] = s.tau_ext[joint];
                out_b[k] = 0.0f;
            }
        }
        return n;
    }
};

#endif  // DM_POCKET_TEACH_TEACH_TYPES_H
