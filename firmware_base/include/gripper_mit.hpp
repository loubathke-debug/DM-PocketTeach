#pragma once
#include <cmath>
#include <cstdint>
#include <algorithm>
#include "arm_config.h"

// ============================================================
// DM-PocketTeach v1.2 — 7 号夹爪同步 MIT 柔顺状态机
// 1:1 复刻真机验证版 real_mit_grasp_teach.py::MitGripperController
// 核心保证：
//   1. 任何模式下收到 0x17 均实时刷新 position/open_pos，绝不滞留上电旧值
//   2. 从 COMPLIANT 切入运动必先同步 p_des = position，杜绝阶跃猛闭
//   3. 双向 lead 限幅 + _guardRaw 终极闸门：|raw_cmd - raw_fb| <= torque/kp
//   4. 正常开合带真实 v_des 前馈；闭爪接触/贴边无条件清零 v_des 与 t_ff 防抖
// ============================================================

struct GripperFeedback {
    float   raw_pos;  // 电机原始角 (rad)
    float   vel;      // 电机角速度 (rad/s)
    float   torque;   // 电机实测力矩 (Nm)
    uint8_t status;   // 达妙状态高4位 (0x0=失能, 0x1=使能)
};

struct GripperMitCmd {
    float p_des_raw;  // 下发到 0x07 的原始目标角 (rad)
    float v_des;      // rad/s
    float kp;         // [0, 500]
    float kd;         // [0, 5]
    float t_ff;       // Nm [-10, 10]
};

struct GripperConfig {
    float p_max            = 12.5f;
    float v_max            = 30.0f;
    float t_max            = 10.0f;

    // 来自 hardware/dynamics/gripper_calibration.json 实测标定
    float close_rad        = GRIPPER_FULL_CLOSE_RAW;
    float max_open_rad     = GRIPPER_MAX_OPEN_RAD;
    float open_rad         = GRIPPER_COMMON_OPEN_RAD;
    int   open_dir         = -1;  // -1 表示原始角减小为张开

    // 真机验证 MIT 柔顺控制参数
    float kp               = 3.0f;
    float kd               = 0.22f;
    float compliant_kd     = 0.06f;
    float friction_ff      = 0.16f;
    float speed_rad_s      = GRIPPER_SPEED_RAD_S;
    float open_torque      = GRIPPER_OPEN_TORQUE_NM;
    float jog_torque       = GRIPPER_JOG_TORQUE_NM;
    float close_torque     = GRIPPER_CLOSE_TORQUE_NM;

    // 到位、接触与三段式软释放参数
    float arrival_rad      = 0.03f;
    float arrival_vel      = 0.08f;
    float contact_max_vel  = 0.30f;
    float contact_min_tau  = 0.10f;
    float contact_min_open = 0.06f;
    float release_unload_s = RELEASE_UNLOAD_S;
    float release_speed    = RELEASE_SPEED_RAD_S;
    float release_accel_s  = RELEASE_ACCEL_S;
    float release_travel   = RELEASE_TRAVEL_RAD;
};

class MitGripperController {
public:
    enum class Mode : uint8_t {
        COMPLIANT  = 0,
        JOG        = 1,
        MOVE_OPEN  = 2,
        GRASP_HOLD = 3,
        REL_UNLOAD = 4,
        REL_MICRO  = 5,
        REL_FULL   = 6,
    };

    GripperConfig cfg;
    Mode    mode            = Mode::COMPLIANT;
    float   position        = 0.0f;  // 连续标定系角 (raw - raw_offset)
    float   raw_position    = 0.0f;  // 最近一帧电机原始角
    float   raw_offset      = 0.0f;  // 固定 2*pi 分支偏移 (raw - position)
    float   open_pos        = 0.0f;  // 当前张开度 (rad): 0=全闭, 5.70=全开
    float   target_pos      = 0.0f;  // 目标连续角
    float   p_des           = 0.0f;  // 斜坡插值当前指令连续角
    float   vel_filt        = 0.0f;
    float   tau_filt        = 0.0f;
    float   max_torque      = GRIPPER_OPEN_TORQUE_NM;
    uint8_t status_code     = 0;
    bool    initialized     = false;
    bool    contact_latched = false;

    float   stage_t         = 0.0f;
    float   rel_err_prev    = 0.0f;
    float   rel_vel_prev    = 0.0f;
    float   rel_ff_prev     = 0.0f;
    float   rel_full_open   = GRIPPER_COMMON_OPEN_RAD;
    float   last_err        = 0.0f;
    float   last_v_des      = 0.0f;
    float   last_t_ff       = 0.0f;

    float clampOpen(float a) const {
        return std::max(0.0f, std::min(cfg.max_open_rad, a));
    }

    float openToContinuous(float aperture) const {
        return cfg.close_rad + static_cast<float>(cfg.open_dir) * clampOpen(aperture);
    }

    float continuousToOpen(float pos) const {
        return (pos - cfg.close_rad) * static_cast<float>(cfg.open_dir);
    }

    float toRaw(float pos) const {
        return pos + raw_offset;
    }

    float getOpenRad() const { return open_pos; }
    float getStrokeMm() const { return clampOpen(open_pos) / cfg.max_open_rad * 47.0f; }

    bool isHoldingObject() const {
        if (mode != Mode::GRASP_HOLD || status_code != 1) return false;
        if (contact_latched) return true;
        return (open_pos >= cfg.contact_min_open) &&
               (std::fabs(vel_filt) <= cfg.contact_max_vel) &&
               (std::fabs(tau_filt) >= cfg.contact_min_tau) &&
               (std::fabs(target_pos - position) > cfg.arrival_rad);
    }

    // 上电首帧收到 0x17 反馈后调用：严格按实测行程对齐 2*pi 分支并锁定当前开度
    bool initialize(const GripperFeedback& fb) {
        constexpr float kTwoPi = 6.28318530718f;
        if (!std::isfinite(fb.raw_pos) || std::fabs(fb.raw_pos) >= cfg.p_max) {
            return false;
        }

        // 优先查找开度严格落入 [-0.15, max_open_rad + 0.15] 的合法分支
        float best_pos  = fb.raw_pos;
        float best_dist = 1e9f;
        bool  found_valid = false;
        float mid = cfg.close_rad + static_cast<float>(cfg.open_dir) * (0.5f * cfg.max_open_rad);

        for (int turns = -2; turns <= 2; ++turns) {
            float cand = fb.raw_pos + static_cast<float>(turns) * kTwoPi;
            if (std::fabs(cand) >= cfg.p_max) continue;
            float ap = continuousToOpen(cand);
            bool valid = (ap >= -0.15f && ap <= cfg.max_open_rad + 0.15f);
            float d = std::fabs(cand - mid);
            if (valid && (!found_valid || d < best_dist)) {
                found_valid = true;
                best_dist = d;
                best_pos = cand;
            } else if (!found_valid && d < best_dist) {
                best_dist = d;
                best_pos = cand;
            }
        }

        position        = best_pos;
        raw_position    = fb.raw_pos;
        raw_offset      = fb.raw_pos - best_pos;  // 满足 raw = pos + raw_offset
        open_pos        = continuousToOpen(position);
        p_des           = position;
        target_pos      = position;
        vel_filt        = std::isfinite(fb.vel) ? fb.vel : 0.0f;
        tau_filt        = std::isfinite(fb.torque) ? fb.torque : 0.0f;
        status_code     = fb.status;
        mode            = Mode::COMPLIANT;
        contact_latched = false;
        last_err        = 0.0f;
        last_v_des      = 0.0f;
        last_t_ff       = 0.0f;
        initialized     = true;
        return true;
    }

    // 必须在任何控制模式下收到 0x17 反馈时调用，保持 open_pos/position 永远新鲜
    void acceptFeedback(const GripperFeedback& fb) {
        if (!initialized) {
            initialize(fb);
            return;
        }
        if (!std::isfinite(fb.raw_pos) || std::fabs(fb.raw_pos) >= cfg.p_max) return;

        // 防止失能期间人工跨圈后重新上电的 2*pi 偏移漂移：仅在未使能且处于 COMPLIANT 时允许重新对齐
        if (fb.status == 0 && mode == Mode::COMPLIANT && std::fabs(fb.raw_pos - raw_position) >= 3.14159f) {
            initialize(fb);
            return;
        }

        raw_position = fb.raw_pos;
        position     = fb.raw_pos - raw_offset;
        open_pos     = continuousToOpen(position);
        if (std::isfinite(fb.vel))    vel_filt = 0.85f * vel_filt + 0.15f * fb.vel;
        if (std::isfinite(fb.torque)) tau_filt = 0.70f * tau_filt + 0.30f * fb.torque;
        status_code  = fb.status;

        if (mode == Mode::COMPLIANT) {
            p_des      = position;
            target_pos = position;
        }
    }

    void setCompliant() {
        mode            = Mode::COMPLIANT;
        contact_latched = false;
        p_des           = position;
        target_pos      = position;
        last_err        = 0.0f;
        last_v_des      = 0.0f;
        last_t_ff       = 0.0f;
    }

    // 点动或轨迹跟踪到任意开度（不触发急骤跳变，方向感知力矩限幅）
    void moveToAperture(float desired_open, float torque_lim = -1.0f) {
        if (!initialized) return;
        float clamped = clampOpen(desired_open);
        float new_target = openToContinuous(clamped);
        bool was_idle = (mode == Mode::COMPLIANT);
        bool opening = ((new_target - position) * static_cast<float>(cfg.open_dir) > 0.0f);

        mode            = Mode::JOG;
        contact_latched = false;
        target_pos      = new_target;
        if (torque_lim > 0.05f) {
            max_torque = std::min(cfg.open_torque, torque_lim);
        } else {
            max_torque = opening ? cfg.jog_torque : cfg.close_torque;
        }
        if (was_idle) {
            p_des = position;
        }
    }

    // 一键全开（使用张开大力矩 0.85 Nm）
    void openFull(float target_open = -1.0f, float torque_lim = -1.0f) {
        if (!initialized) return;
        float ap = clampOpen(target_open >= 0.0f ? target_open : cfg.open_rad);
        float req_pos = openToContinuous(ap);
        bool was_idle = (mode == Mode::COMPLIANT);
        mode            = Mode::MOVE_OPEN;
        contact_latched = false;
        max_torque      = (torque_lim > 0.05f) ? std::min(cfg.open_torque, torque_lim) : cfg.open_torque;
        float remaining = (req_pos - position) * static_cast<float>(cfg.open_dir);
        target_pos      = (remaining > cfg.arrival_rad) ? req_pos : position;
        if (was_idle) p_des = position;
    }

    // 一键柔顺抓握（0.35 Nm 恒力保压，接触自动锁存防抖）
    void grasp(float hold_torque = -1.0f) {
        if (!initialized) return;
        bool was_idle = (mode == Mode::COMPLIANT);
        mode            = Mode::GRASP_HOLD;
        contact_latched = false;
        max_torque      = (hold_torque > 0.05f) ? std::min(cfg.open_torque, hold_torque) : cfg.close_torque;
        target_pos      = cfg.close_rad;
        if (was_idle) p_des = position;
    }

    // 三段式无冲击软释放（仅在抓持受力状态执行卸载+微张，否则平滑全开）
    void triggerSoftRelease(float final_open = -1.0f) {
        if (!initialized) return;
        float full_ap = clampOpen(final_open >= 0.0f ? final_open : cfg.open_rad);
        rel_full_open = full_ap;

        bool holding_load = (mode == Mode::GRASP_HOLD) &&
                            (status_code == 1) &&
                            (std::fabs(vel_filt) <= 0.25f) &&
                            (std::fabs(tau_filt) >= 0.08f) &&
                            (open_pos > 0.02f) &&
                            (open_pos < full_ap - cfg.release_travel - 0.02f);
        if (!holding_load) {
            openFull(full_ap);
            return;
        }
        contact_latched = false;
        stage_t         = 0.0f;
        rel_err_prev    = last_err;
        rel_vel_prev    = last_v_des;
        rel_ff_prev     = last_t_ff;
        target_pos      = position + static_cast<float>(cfg.open_dir) * cfg.release_travel;
        mode            = Mode::REL_UNLOAD;
    }

    GripperMitCmd step(float dt) {
        GripperMitCmd out{};
        if (!initialized) {
            out.p_des_raw = raw_position;
            out.kp = 0.0f;
            out.kd = cfg.compliant_kd;
            return out;
        }
        dt = std::max(0.001f, std::min(0.03f, dt));

        // 电机未使能时退回顺从轻阻尼，防止重新使能瞬间积攒大误差
        if (status_code != 1) {
            p_des = position;
            out.p_des_raw = raw_position;
            out.v_des     = 0.0f;
            out.kp        = 0.0f;
            out.kd        = cfg.compliant_kd;
            out.t_ff      = 0.0f;
            return out;
        }

        if (mode == Mode::COMPLIANT) {
            p_des = position;
            out.p_des_raw = guardRaw(p_des, 0.0f);
            out.v_des     = 0.0f;
            out.kp        = 0.0f;
            out.kd        = cfg.compliant_kd;
            out.t_ff      = 0.0f;
            return out;
        }

        if (mode == Mode::REL_UNLOAD) {
            stage_t += dt;
            float rem = std::max(0.0f, std::min(1.0f, 1.0f - stage_t / std::max(0.02f, cfg.release_unload_s)));
            p_des = position + rem * rel_err_prev;
            float v_des = rem * rel_vel_prev;
            float ff    = rem * rel_ff_prev;
            if (rem <= 0.0f) {
                mode    = Mode::REL_MICRO;
                stage_t = 0.0f;
                p_des   = position;
            }
            out.p_des_raw = guardRaw(p_des, cfg.kp);
            out.v_des     = v_des;
            out.kp        = cfg.kp;
            out.kd        = cfg.kd;
            out.t_ff      = ff;
            return out;
        }

        bool micro   = (mode == Mode::REL_MICRO);
        bool opening = (mode == Mode::MOVE_OPEN || mode == Mode::REL_MICRO || mode == Mode::REL_FULL);

        // 张开模式下若已经越过目标，原地锁定绝不回闭
        if ((mode == Mode::MOVE_OPEN || mode == Mode::REL_FULL) &&
            (target_pos - position) * static_cast<float>(cfg.open_dir) < 0.0f) {
            target_pos = position;
        }

        float speed = cfg.speed_rad_s;
        if (micro) {
            stage_t += dt;
            speed = cfg.release_speed * std::min(1.0f, stage_t / std::max(0.02f, cfg.release_accel_s));
        }

        float lead = max_torque / std::max(0.5f, cfg.kp);
        float err  = target_pos - p_des;
        float max_step = speed * dt;
        float v_des = 0.0f;

        if (std::fabs(err) <= max_step) {
            p_des = target_pos;
            v_des = 0.0f;
        } else {
            float dir = (err > 0.0f) ? 1.0f : -1.0f;
            p_des += dir * max_step;
            v_des  = dir * speed;
        }

        // 核心安全护栏：双向 lead 限幅，绝不允许 p_des 偏离当前实际角超过 torque/kp！
        p_des = std::max(position - lead, std::min(position + lead, p_des));

        if (opening) {
            if ((p_des - position) * static_cast<float>(cfg.open_dir) < 0.0f) {
                p_des = position;
            }
            if (v_des * static_cast<float>(cfg.open_dir) < 0.0f) {
                v_des = 0.0f;
            }
        }

        // 闭爪检测接触锁存
        if (mode == Mode::GRASP_HOLD && !contact_latched) {
            if (std::fabs(vel_filt) <= cfg.contact_max_vel &&
                std::fabs(tau_filt) >= cfg.contact_min_tau &&
                open_pos >= cfg.contact_min_open &&
                std::fabs(p_des - position) >= lead * 0.70f) {
                contact_latched = true;
            }
        }

        // 闭爪遇到阻力（贴边或锁存接触）时无条件把 v_des 与 ff 归零，杜绝自激抖动！
        bool at_lead_clamp = (mode == Mode::GRASP_HOLD || mode == Mode::JOG) &&
                             (std::fabs(p_des - position) >= lead * 0.90f) &&
                             ((target_pos - position) * static_cast<float>(cfg.open_dir) < 0.0f);

        float ff = 0.0f;
        if (at_lead_clamp || (mode == Mode::GRASP_HOLD && contact_latched)) {
            v_des = 0.0f;
            ff    = 0.0f;
        } else if (std::fabs(v_des) > 0.05f) {
            ff = (v_des > 0.0f) ? cfg.friction_ff : -cfg.friction_ff;
            if (micro) ff *= (speed / std::max(0.05f, cfg.release_speed));
        }

        last_err   = p_des - position;
        last_v_des = v_des;
        last_t_ff  = ff;

        // 状态转换检查
        bool arrived = (std::fabs(target_pos - position) <= cfg.arrival_rad) &&
                       (std::fabs(vel_filt) <= cfg.arrival_vel);
        if (mode == Mode::REL_MICRO && arrived) {
            mode       = Mode::REL_FULL;
            max_torque = cfg.open_torque;
            target_pos = openToContinuous(rel_full_open);
            p_des      = position;
        } else if ((mode == Mode::MOVE_OPEN || mode == Mode::REL_FULL) && arrived) {
            mode = Mode::COMPLIANT;
        } else if (mode == Mode::GRASP_HOLD && !contact_latched && arrived) {
            mode = Mode::COMPLIANT;
        }

        out.p_des_raw = guardRaw(p_des, cfg.kp);
        out.v_des     = v_des;
        out.kp        = cfg.kp;
        out.kd        = cfg.kd;
        out.t_ff      = ff;
        return out;
    }

private:
    // 终极安全闸：确保输出到电机的原始目标角永远不会超出 raw_position ± (max_torque / kp)
    float guardRaw(float pos, float kp) const {
        float raw = toRaw(pos);
        float lim = (kp > 0.0f) ? (max_torque / std::max(0.5f, kp)) : 0.0f;
        raw = std::max(raw_position - lim, std::min(raw_position + lim, raw));
        return std::max(-cfg.p_max + 0.05f, std::min(cfg.p_max - 0.05f, raw));
    }
};
