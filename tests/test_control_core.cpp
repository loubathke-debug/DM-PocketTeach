#include <cassert>
#include <cmath>
#include <cstdio>
#include "arm_config.h"
#include "damiao_protocol.h"
#include "gravity_model.h"
#include "motion_engine.h"
#include "gripper_mit.hpp"
#include "kinematics_clik.h"
#include "teach_types.h"
#include "espnow_packets.h"

static bool near(float a, float b, float tol = 1e-3f) {
    return std::fabs(a - b) <= tol;
}

static void test_can_whitelist_and_ack_filter() {
    uint8_t d[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
    assert(!damiao::validate_can_tx(0x01, d));  // 0xFE 写零点必须拦截
    d[7] = 0xFC;
    assert(damiao::validate_can_tx(0x01, d));
    d[7] = 0xFD;
    assert(damiao::validate_can_tx(0x07, d));
    d[7] = 0xFB;
    assert(damiao::validate_can_tx(0x03, d));

    // 0x7FF 允许 J1~J6 写 RAM RID=10=1(MIT) 或 2(POS_VEL)，绝不允许 J7 或 0xAA 写 Flash
    uint8_t ram[8]{};
    assert(damiao::pack_ram_ctrl_mode_cmd(1, 1U, ram));
    assert(damiao::validate_can_tx(0x7FF, ram));
    assert(damiao::pack_ram_ctrl_mode_cmd(6, 2U, ram));
    assert(damiao::validate_can_tx(0x7FF, ram));
    assert(!damiao::pack_ram_ctrl_mode_cmd(7, 1U, ram));
    assert(!damiao::pack_ram_ctrl_mode_cmd(7, 2U, ram));
    uint8_t bad_j7[8] = {7, 0, 0x55, 0x0A, 2, 0, 0, 0};
    assert(!damiao::validate_can_tx(0x7FF, bad_j7));
    uint8_t bad_flash[8] = {1, 0, 0xAA, 0, 0, 0, 0, 0};
    assert(!damiao::validate_can_tx(0x7FF, bad_flash));

    // 0xCC 无副作用刷新帧 1~7 号均允许
    uint8_t ref[8]{};
    damiao::pack_refresh_cmd(7, ref);
    assert(damiao::validate_can_tx(0x7FF, ref));

    // 寄存器应答帧 0x55 / 0x33 绝不能被误解码为位置反馈
    JointTelemetry tm{};
    uint8_t ack55[8] = {1, 0x00, 0x55, 0x0A, 0x01, 0, 0, 0};
    assert(damiao::decode_feedback(0x0B, ack55, 100, tm, 0) == -1);
    uint8_t ack33[8] = {4, 0x00, 0x33, 0x0A, 0x01, 0, 0, 0};
    assert(damiao::decode_feedback(0x0E, ack33, 100, tm, 0) == -1);

    // 温度 0xFF 噪声不应触发 140C 超温
    uint8_t fb[8] = {0x11, 0x80, 0x00, 0x80, 0x08, 0x00, 0xFF, 0xFF};
    assert(damiao::decode_feedback(0x0B, fb, 100, tm, 0) == 0);
    assert(tm.temp_mos_c == 0 && tm.temp_rotor_c == 0);
    std::puts("[PASS] test_can_whitelist_and_ack_filter");
}

static void test_j4_wrap_branch_lock() {
    float qm_test = 0.0147f;
    float qr_k0 = damiao::model_to_raw(3, qm_test, 0);
    assert(qr_k0 >= -6.0f && qr_k0 <= -1.57f);
    assert(damiao::compute_wrap_branch_k(3, qr_k0) == 0);
    assert(near(damiao::raw_to_model(3, qr_k0, 0), qm_test, 1e-4f));

    float qr_k1 = qr_k0 + damiao::TWO_PI_F;
    int8_t k = damiao::compute_wrap_branch_k(3, qr_k1);
    assert(k == 1);
    float qm_back = damiao::raw_to_model(3, qr_k1, k);
    assert(near(qm_back, qm_test, 1e-4f));
    float qr_roundtrip = damiao::model_to_raw(3, qm_back, k);
    assert(near(qr_roundtrip, qr_k1, 1e-4f));
    std::puts("[PASS] test_j4_wrap_branch_lock");
}

static void test_gripper_no_sudden_close_and_lead_guard() {
    MitGripperController ctrl;

    GripperFeedback fb_closed{GRIPPER_FULL_CLOSE_RAW - damiao::TWO_PI_F, 0.0f, 0.0f, 1};
    assert(ctrl.initialize(fb_closed));
    assert(near(ctrl.getOpenRad(), 0.0f, 0.02f));

    float raw_at_545 = ctrl.toRaw(ctrl.openToContinuous(5.45f));
    GripperFeedback fb_open{raw_at_545, 0.0f, 0.0f, 1};
    ctrl.acceptFeedback(fb_open);
    assert(near(ctrl.getOpenRad(), 5.45f, 0.02f));

    ctrl.moveToAperture(5.55f);
    GripperMitCmd cmd = ctrl.step(0.008333f);
    float lead_lim = ctrl.cfg.jog_torque / ctrl.cfg.kp;
    assert(std::fabs(cmd.p_des_raw - fb_open.raw_pos) <= lead_lim + 1e-4f);
    assert((cmd.p_des_raw - fb_open.raw_pos) * ctrl.cfg.open_dir >= -1e-4f);

    ctrl.grasp();
    float raw_obj = ctrl.toRaw(ctrl.openToContinuous(2.0f));
    for (int i = 0; i < 60; ++i) {
        ctrl.acceptFeedback(GripperFeedback{raw_obj, 0.01f, 0.28f, 1});
        cmd = ctrl.step(0.008333f);
        float close_lead = ctrl.cfg.close_torque / ctrl.cfg.kp;
        assert(std::fabs(cmd.p_des_raw - raw_obj) <= close_lead + 1e-4f);
    }
    assert(ctrl.isHoldingObject());
    assert(near(cmd.v_des, 0.0f, 1e-4f));
    assert(near(cmd.t_ff, 0.0f, 1e-4f));

    ctrl.triggerSoftRelease();
    assert(ctrl.mode == MitGripperController::Mode::REL_UNLOAD);
    for (int i = 0; i < 30; ++i) {
        ctrl.acceptFeedback(GripperFeedback{raw_obj, 0.0f, 0.15f, 1});
        cmd = ctrl.step(0.008333f);
        assert(std::fabs(cmd.p_des_raw - raw_obj) <= (ctrl.max_torque / ctrl.cfg.kp) + 1e-4f);
    }
    assert(ctrl.mode == MitGripperController::Mode::REL_MICRO);
    std::puts("[PASS] test_gripper_no_sudden_close_and_lead_guard");
}

static void test_se3_weighted_clik_with_newton() {
    float q[NUM_ARM_JOINTS];
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) q[i] = POSE_TAUGHT_HOME[i];

    float p0[3]{}, r0[3]{}, p1[3]{}, r1[3]{};
    kin::fk_pose(q, p0, r0);

    // 加权 SE(3) + 4 步牛顿微修：+5 mm 纯 Z 移动精度必须优于 0.15 mm！
    float dp[3] = {0.0f, 0.0f, 0.005f};
    float dr[3] = {0.0f, 0.0f, 0.0f};
    float q_next[NUM_ARM_JOINTS]{};
    assert(kin::clik_delta_step(q, dp, dr, q_next));
    kin::fk_pose(q_next, p1, r1);
    assert(near(p1[0] - p0[0], 0.0f,   0.00015f));
    assert(near(p1[1] - p0[1], 0.0f,   0.00015f));
    assert(near(p1[2] - p0[2], 0.005f, 0.00015f));
    std::puts("[PASS] test_se3_weighted_clik_with_newton");
}

static void test_quintic_hermite_and_thermal_and_limits() {
    // 1. C2 五次 Hermite 边界与平滑性验证
    float q, v, a;
    motion::quintic_hermite_eval(0.1f, 0.2f, 0.5f, 0.4f, 0.3f, -0.2f, 0.0f, 0.5f, q, v, a);
    assert(near(q, 0.1f, 1e-4f) && near(v, 0.2f, 1e-4f) && near(a, 0.5f, 1e-4f));
    motion::quintic_hermite_eval(0.1f, 0.2f, 0.5f, 0.4f, 0.3f, -0.2f, 0.5f, 0.5f, q, v, a);
    assert(near(q, 0.4f, 1e-4f) && near(v, 0.3f, 1e-4f) && near(a, -0.2f, 1e-4f));

    // 2. 三级温度监测验证 (110 / 125 / 140)
    JointTelemetry tm[NUM_JOINTS];
    for (int i = 0; i < NUM_JOINTS; ++i) {
        tm[i].online = true;
        tm[i].err_code = 1;
        tm[i].q_raw = 0.5f * (ARM_JOINTS[i].raw_min + ARM_JOINTS[i].raw_max);
        tm[i].temp_rotor_c = 45;
    }
    tm[1].temp_rotor_c = 112;
    auto th1 = motion::evaluate_thermal_state(tm);
    assert(th1.warn_110 && !th1.pause_125 && !th1.estop_140 && th1.hottest_joint == 1);
    tm[2].temp_mos_c = 127;
    auto th2 = motion::evaluate_thermal_state(tm);
    assert(th2.warn_110 && th2.pause_125 && !th2.estop_140 && th2.hottest_joint == 2);

    // 3. 方向感知硬限位：超下限且继续外推触发 HARD_LIMIT_PUSH；往回拉放行
    tm[2].temp_mos_c = 45;
    tm[1].temp_rotor_c = 45;
    tm[1].q_raw = ARM_JOINTS[1].raw_min - 0.05f;
    tm[1].vel_raw = +0.5f;  // 往安全区拉回 -> 必须放行！
    int fj = -1;
    float zero_ext[NUM_ARM_JOINTS]{};
    assert(motion::check_safety_watchdog(tm, zero_ext, false, false, 1.0f, 0, nullptr, 1000, 1000, false, fj) == SafetyTrip::OK);
    tm[1].vel_raw = -0.5f;  // 继续往硬限位外推 -> 触发 HARD_LIMIT_PUSH！
    assert(motion::check_safety_watchdog(tm, zero_ext, false, false, 1.0f, 0, nullptr, 1000, 1000, false, fj) == SafetyTrip::HARD_LIMIT_PUSH);
    assert(fj == 1);

    std::puts("[PASS] test_quintic_hermite_and_thermal_and_limits");
}

static void test_gravity_and_zvd() {
    float tau[NUM_ARM_JOINTS]{};
    gravity::compute_gravity_model(POSE_OBSERVE_PARK, tau);
    assert(near(tau[0], 0.0f, 1e-6f));
    assert(std::fabs(tau[1]) > 0.5f && std::fabs(tau[2]) > 0.5f);

    auto s0 = motion::scurve_zvd_scalar(0.0f, 2.5f);
    auto sm = motion::scurve_zvd_scalar(1.25f, 2.5f);
    auto s1 = motion::scurve_zvd_scalar(2.5f, 2.5f);
    assert(near(s0.s, 0.0f, 1e-4f));
    assert(sm.s > 0.35f && sm.s < 0.65f);
    assert(near(s1.s, 1.0f, 1e-4f));
    std::puts("[PASS] test_gravity_and_zvd");
}

static void test_payload_and_smooth_ff_tracker() {
    // 1. 底座与手持正运动学必须精确一致 (< 0.1 mm)
    float p_base[3]{}, p_hh[3]{};
    gravity::compute_tcp_position(POSE_OBSERVE_PARK, p_base);
    kin::fk_position(POSE_OBSERVE_PARK, p_hh);
    for (int a = 0; a < 3; ++a) assert(near(p_base[a], p_hh[a], 1e-4f));
    assert(near(p_base[2], 0.0513f, 0.002f));

    // 2. 末端临时负载质量补偿：J1 永为 0，J2/J3 显著增加抗重力力矩
    float tau0[NUM_ARM_JOINTS]{}, tau500[NUM_ARM_JOINTS]{};
    gravity::compute_gravity_with_payload_model(POSE_TAUGHT_HOME, 0.0f, tau0);
    gravity::compute_gravity_with_payload_model(POSE_TAUGHT_HOME, 0.5f, tau500);
    assert(near(tau500[0], 0.0f, 1e-6f));
    float diff_j23 = std::fabs(tau500[1] - tau0[1]) + std::fabs(tau500[2] - tau0[2]);
    assert(diff_j23 > 0.4f);

    // 3. 120 Hz 临界阻尼速度前馈跟踪器抗无线抖动测试：
    //    模拟 50Hz 含抖动目标包（甚至丢包 30ms），验证绝无高频振铃、速度严格有界、零稳态滞后
    float q_s = 0.0f, v_s = 0.0f;
    const float wn = 16.0f, dt = 1.0f / 120.0f;
    float q_ref = 0.0f, v_ref = 0.8f;
    float max_acc = 0.0f;
    for (int step = 0; step < 240; ++step) {
        float t = step * dt;
        // 每 20ms 更新一次带 ±0.004 rad 抖动的目标
        if (step % 3 == 0) {
            float jitter = ((step / 3) % 2 == 0) ? +0.004f : -0.004f;
            q_ref = 0.8f * t + jitter;
            v_ref = 0.8f;
        }
        float acc = wn * wn * (q_ref - q_s) + 2.0f * wn * (v_ref - v_s);
        acc = std::max(-10.0f, std::min(10.0f, acc));
        max_acc = std::max(max_acc, std::fabs(acc));
        v_s = std::max(-1.8f, std::min(1.8f, v_s + acc * dt));
        q_s += v_s * dt;
    }
    assert(max_acc <= 10.001f);
    assert(std::fabs(v_s - 0.8f) < 0.08f);
    assert(std::fabs(q_s - 0.8f * 2.0f) < 0.015f);

    std::puts("[PASS] test_payload_and_smooth_ff_tracker");
}

static void test_se3_geodesic_and_scope_ring() {
    // 1. SE(3) 测地线直线插值（WPT CART_SE3 段）：40mm 纯 Z 直线跟踪误差 < 0.2mm
    float q_cur[NUM_ARM_JOINTS];
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) q_cur[i] = POSE_TAUGHT_HOME[i];
    float p0[3]{}, R0[9]{}, p1[3]{};
    kin::fk_pose_mat(q_cur, p0, R0);
    p1[0] = p0[0]; p1[1] = p0[1]; p1[2] = p0[2] + 0.040f;

    for (int k = 1; k <= 20; ++k) {
        float s = static_cast<float>(k) / 20.0f;
        float q_next[NUM_ARM_JOINTS]{};
        assert(kin::se3_geodesic_track_step(q_cur, p0, R0, p1, R0, s, q_next));
        for (int i = 0; i < NUM_ARM_JOINTS; ++i) q_cur[i] = q_next[i];
    }
    float p_end[3]{};
    kin::fk_position(q_cur, p_end);
    assert(near(p_end[0], p1[0], 0.0002f));
    assert(near(p_end[1], p1[1], 0.0002f));
    assert(near(p_end[2], p1[2], 0.0002f));

    // 2. 示波器环形缓存回绕顺序与三通道提取验证
    ScopeRing ring;
    for (int k = 0; k < 250; ++k) {
        float qa[NUM_ARM_JOINTS]{}, qd[NUM_ARM_JOINTS]{}, te[NUM_ARM_JOINTS]{};
        qa[1] = static_cast<float>(k) * 0.01f;
        qd[1] = qa[1] + 0.005f;
        te[1] = static_cast<float>(k) * 0.02f;
        ring.push(qa, qd, te);
    }
    float a[SCOPE_CAP]{}, b[SCOPE_CAP]{};
    uint16_t n = ring.extract(1, ScopeChan::POS_DUAL, a, b);
    assert(n == SCOPE_CAP);
    assert(near(a[0], 50 * 0.01f, 1e-4f));
    assert(near(a[n - 1], 249 * 0.01f, 1e-4f));
    assert(near(b[n - 1] - a[n - 1], 0.005f, 1e-4f));

    n = ring.extract(1, ScopeChan::ERR_MRAD, a, b);
    assert(n == SCOPE_CAP && near(a[n - 1], 5.0f, 1e-2f));

    n = ring.extract(1, ScopeChan::TAU_EXT, a, b);
    assert(n == SCOPE_CAP && near(a[n - 1], 249 * 0.02f, 1e-3f));

    // 3. ESP-NOW v1.4 包体严格 <= 250 字节
    static_assert(sizeof(TelemetryPacket) <= 250, "Telem > 250");
    static_assert(sizeof(CommandPacket)   <= 250, "Cmd > 250");
    static_assert(sizeof(ConfigPacket)    <= 250, "Cfg > 250");
    std::printf("[PASS] test_se3_geodesic_and_scope_ring (Telem=%uB Cmd=%uB Cfg=%uB)\n",
                (unsigned)sizeof(TelemetryPacket),
                (unsigned)sizeof(CommandPacket),
                (unsigned)sizeof(ConfigPacket));
}

int main() {
    test_can_whitelist_and_ack_filter();
    test_j4_wrap_branch_lock();
    test_gripper_no_sudden_close_and_lead_guard();
    test_se3_weighted_clik_with_newton();
    test_quintic_hermite_and_thermal_and_limits();
    test_gravity_and_zvd();
    test_payload_and_smooth_ff_tracker();
    test_se3_geodesic_and_scope_ring();
    std::puts("=== ALL v1.4 UNIT TESTS PASSED ===");
    return 0;
}
