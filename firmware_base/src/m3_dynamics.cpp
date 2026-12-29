#include "m3_dynamics.h"
#include <algorithm>
#include <cmath>

namespace m3 {

namespace {

struct Vec3 { float x, y, z; };
struct Mat3 { float m[3][3]; };

inline Vec3 v_add(const Vec3& a, const Vec3& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Vec3 v_scale(const Vec3& a, float s) {
    return {a.x * s, a.y * s, a.z * s};
}

inline Vec3 v_cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

inline float v_dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 mat_vec(const Mat3& R, const Vec3& v) {
    return {R.m[0][0] * v.x + R.m[0][1] * v.y + R.m[0][2] * v.z,
            R.m[1][0] * v.x + R.m[1][1] * v.y + R.m[1][2] * v.z,
            R.m[2][0] * v.x + R.m[2][1] * v.y + R.m[2][2] * v.z};
}

inline Vec3 matT_vec(const Mat3& R, const Vec3& v) {
    return {R.m[0][0] * v.x + R.m[1][0] * v.y + R.m[2][0] * v.z,
            R.m[0][1] * v.x + R.m[1][1] * v.y + R.m[2][1] * v.z,
            R.m[0][2] * v.x + R.m[1][2] * v.y + R.m[2][2] * v.z};
}

inline Mat3 mat_mul(const Mat3& A, const Mat3& B) {
    Mat3 C{};
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            C.m[r][c] = A.m[r][0] * B.m[0][c] +
                        A.m[r][1] * B.m[1][c] +
                        A.m[r][2] * B.m[2][c];
        }
    }
    return C;
}

inline Mat3 rpy_to_mat3(float r, float p, float y) {
    float cr = cosf(r), sr = sinf(r);
    float cp = cosf(p), sp = sinf(p);
    float cy = cosf(y), sy = sinf(y);
    Mat3 R;
    R.m[0][0] = cy * cp;  R.m[0][1] = cy * sp * sr - sy * cr;  R.m[0][2] = cy * sp * cr + sy * sr;
    R.m[1][0] = sy * cp;  R.m[1][1] = sy * sp * sr + cy * cr;  R.m[1][2] = sy * sp * cr - cy * sr;
    R.m[2][0] = -sp;      R.m[2][1] = cp * sr;                 R.m[2][2] = cp * cr;
    return R;
}

inline Mat3 rot_z(float q, float axis_sign) {
    float a = q * axis_sign;
    float c = cosf(a), s = sinf(a);
    Mat3 R{};
    R.m[0][0] =  c; R.m[0][1] = -s; R.m[0][2] = 0.0f;
    R.m[1][0] =  s; R.m[1][1] =  c; R.m[1][2] = 0.0f;
    R.m[2][0] = 0.0f; R.m[2][1] = 0.0f; R.m[2][2] = 1.0f;
    return R;
}

struct UrdfJoint {
    Vec3  xyz;
    float roll, pitch, yaw;
    float axis_z;
};

// 与 b601_m3_calibrated.xml / robot_cad_prior.urdf 严格逐字一致
constexpr UrdfJoint URDF_JOINTS[NUM_ARM_JOINTS] = {
    {{ 0.00019927f, -0.0018770f,  0.10675f    },  0.0f,     0.0f, 0.0f,     +1.0f},
    {{ 0.0f,         0.0f,        0.0f        }, -1.5708f,  0.0f, 0.0f,     +1.0f},
    {{-0.25f,        0.0f,        0.0f        }, -3.1416f,  0.0f, 0.0f,     +1.0f},
    {{-0.00071398f,  0.071768f,  -0.00087296f },  1.5708f,  0.0f, 1.5708f,  +1.0f},
    {{ 0.00023228f, -0.0022353f,  0.252f      }, -1.5708f,  0.0f, 0.0f,     -1.0f},
    {{-0.00023228f, -0.061253f,   0.0014853f  },  1.5708f,  0.0f, 0.0f,     +1.0f},
};

// teaching_tcp 在 link_6 坐标系下的精确坐标 (0.02301465 + 0.16020582 - 0.015 = 0.16822047 m)
constexpr Vec3 P_LINK6_TCP{0.0f, 0.0f, 0.16822047f};

struct LinkInertialOrigin {
    float m;
    Vec3  h;       // m * com (about link frame origin)
    float ixx, ixy, ixz, iyy, iyz, izz;  // inertia tensor about link frame origin
};

// 封板 M3 60 维物理一致刚体参数 pi60（来自 m3_frozen_bundle.json）
constexpr LinkInertialOrigin M3_LINKS[NUM_ARM_JOINTS] = {
    // link_1
    { 0.55000000f, { 0.00000000f,  0.00000000f,  0.00000000f},
      0.00150002f,  0.00000000f,  0.00000000f,  0.00150002f,  0.00000000f,  0.00148260f },
    // link_2
    { 1.19442677f, {-0.15177293f, -0.03101320f, -0.00013075f},
      0.00209919f, -0.00032673f, -0.00001573f,  0.03022447f, -0.00000422f,  0.03215425f },
    // link_3
    { 0.54541074f, { 0.01507526f, -0.01822792f,  0.00154587f},
      0.00165673f,  0.00058187f, -0.00001534f,  0.00139567f, -0.00003953f,  0.00120106f },
    // link_4
    { 0.67962019f, { 0.01373956f,  0.00082980f,  0.10728235f},
      0.01991314f, -0.00006046f, -0.00047877f,  0.02107833f, -0.00002712f,  0.00150247f },
    // link_5
    { 0.55888042f, {-0.00473426f, -0.01534434f,  0.00202295f},
      0.00128686f,  0.00005612f,  0.00006072f,  0.00060467f,  0.00006680f,  0.00130907f },
    // link_6 (空载；动态 payload_tcp 运行时经平行轴定理精确叠加)
    { 0.99099961f, { 0.00734498f,  0.00003894f,  0.08109718f},
      0.01131071f,  0.00003120f, -0.00005972f,  0.01111719f, -0.00104855f,  0.00143109f },
};

inline Vec3 sym_inertia_mul(const LinkInertialOrigin& L, const Vec3& v) {
    return {
        L.ixx * v.x + L.ixy * v.y + L.ixz * v.z,
        L.ixy * v.x + L.iyy * v.y + L.iyz * v.z,
        L.ixz * v.x + L.iyz * v.y + L.izz * v.z
    };
}

inline float clamp_payload_kg(float payload_kg) {
    if (!std::isfinite(payload_kg) || payload_kg <= 0.0f) return 0.0f;
    constexpr float kMaxKg = static_cast<float>(MAX_PAYLOAD_GRAMS) * 0.001f;
    return (payload_kg > kMaxKg) ? kMaxKg : payload_kg;
}

inline LinkInertialOrigin link6_with_payload(float payload_kg) {
    LinkInertialOrigin L = M3_LINKS[5];
    float m_pay = clamp_payload_kg(payload_kg);
    if (m_pay > 1e-6f) {
        const float zt  = P_LINK6_TCP.z;
        const float zt2 = zt * zt;
        const float i_sph = 0.4f * m_pay * M3_PAYLOAD_RADIUS_M * M3_PAYLOAD_RADIUS_M;
        L.m   += m_pay;
        L.h.z += m_pay * zt;
        L.ixx += i_sph + m_pay * zt2;
        L.iyy += i_sph + m_pay * zt2;
        L.izz += i_sph;
    }
    return L;
}

// 预计算每个关节的固定旋转矩阵（避免热路径反复算固定 RPY 三角函数）
const Mat3 URDF_R_FIXED[NUM_ARM_JOINTS] = {
    rpy_to_mat3(URDF_JOINTS[0].roll, URDF_JOINTS[0].pitch, URDF_JOINTS[0].yaw),
    rpy_to_mat3(URDF_JOINTS[1].roll, URDF_JOINTS[1].pitch, URDF_JOINTS[1].yaw),
    rpy_to_mat3(URDF_JOINTS[2].roll, URDF_JOINTS[2].pitch, URDF_JOINTS[2].yaw),
    rpy_to_mat3(URDF_JOINTS[3].roll, URDF_JOINTS[3].pitch, URDF_JOINTS[3].yaw),
    rpy_to_mat3(URDF_JOINTS[4].roll, URDF_JOINTS[4].pitch, URDF_JOINTS[4].yaw),
    rpy_to_mat3(URDF_JOINTS[5].roll, URDF_JOINTS[5].pitch, URDF_JOINTS[5].yaw),
};

}  // namespace

void compute_tcp_position(const float q_model[NUM_ARM_JOINTS],
                          float out_tcp_xyz[3]) {
    Mat3 R_prev{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    Vec3 p_prev{0.0f, 0.0f, 0.0f};
    for (int j = 0; j < NUM_ARM_JOINTS; ++j) {
        Vec3 step = mat_vec(R_prev, URDF_JOINTS[j].xyz);
        p_prev = v_add(p_prev, step);
        Mat3 R_rel = mat_mul(URDF_R_FIXED[j], rot_z(q_model[j], URDF_JOINTS[j].axis_z));
        R_prev = mat_mul(R_prev, R_rel);
    }
    Vec3 ee = v_add(p_prev, mat_vec(R_prev, P_LINK6_TCP));
    out_tcp_xyz[0] = ee.x;
    out_tcp_xyz[1] = ee.y;
    out_tcp_xyz[2] = ee.z;
}

void compute_gravity_model(const float q_model[NUM_ARM_JOINTS],
                           float payload_kg,
                           float out_tau_g_model[NUM_ARM_JOINTS]) {
    Mat3 R_rel[NUM_ARM_JOINTS];
    Vec3 a_lin[NUM_ARM_JOINTS];

    // 前向传递仅需重力加速度 g_up = [0, 0, +9.81]
    Vec3 a_prev{0.0f, 0.0f, 9.81f};
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        R_rel[i] = mat_mul(URDF_R_FIXED[i], rot_z(q_model[i], URDF_JOINTS[i].axis_z));
        a_lin[i] = matT_vec(R_rel[i], a_prev);
        a_prev   = a_lin[i];
    }

    // 反向传递重力空间力旋量
    Vec3 f_child{0.0f, 0.0f, 0.0f};
    Vec3 n_child{0.0f, 0.0f, 0.0f};
    for (int i = NUM_ARM_JOINTS - 1; i >= 0; --i) {
        LinkInertialOrigin L = (i == 5) ? link6_with_payload(payload_kg) : M3_LINKS[i];
        Vec3 f_i = v_scale(a_lin[i], L.m);
        Vec3 n_i = v_cross(L.h, a_lin[i]);

        if (i + 1 < NUM_ARM_JOINTS) {
            Vec3 fc_in_i = mat_vec(R_rel[i + 1], f_child);
            Vec3 nc_in_i = v_add(mat_vec(R_rel[i + 1], n_child),
                                 v_cross(URDF_JOINTS[i + 1].xyz, fc_in_i));
            f_i = v_add(f_i, fc_in_i);
            n_i = v_add(n_i, nc_in_i);
        }

        out_tau_g_model[i] = n_i.z * URDF_JOINTS[i].axis_z;
        f_child = f_i;
        n_child = n_i;
    }
    out_tau_g_model[0] = 0.0f;
}

void compute_rigid_id_model(const float q_model[NUM_ARM_JOINTS],
                            const float dq_model[NUM_ARM_JOINTS],
                            const float ddq_model[NUM_ARM_JOINTS],
                            float payload_kg,
                            float out_tau_rigid_model[NUM_ARM_JOINTS]) {
    Mat3 R_rel[NUM_ARM_JOINTS];
    Vec3 omega[NUM_ARM_JOINTS];
    Vec3 alpha[NUM_ARM_JOINTS];
    Vec3 a_lin[NUM_ARM_JOINTS];

    // 1. 前向运动学传递（基座等效向上加速 +9.81 m/s^2 以自动包含重力项）
    Vec3 w_prev{0.0f, 0.0f, 0.0f};
    Vec3 al_prev{0.0f, 0.0f, 0.0f};
    Vec3 a_prev{0.0f, 0.0f, 9.81f};

    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        R_rel[i] = mat_mul(URDF_R_FIXED[i], rot_z(q_model[i], URDF_JOINTS[i].axis_z));
        const Vec3& r_p = URDF_JOINTS[i].xyz;
        const float sz  = URDF_JOINTS[i].axis_z;
        const float dq  = dq_model[i] * sz;
        const float ddq = ddq_model[i] * sz;

        Vec3 w_p_in_i  = matT_vec(R_rel[i], w_prev);
        Vec3 al_p_in_i = matT_vec(R_rel[i], al_prev);
        Vec3 a_orig_p  = v_add(a_prev,
                               v_add(v_cross(al_prev, r_p),
                                     v_cross(w_prev, v_cross(w_prev, r_p))));
        a_lin[i] = matT_vec(R_rel[i], a_orig_p);

        // z_i = [0, 0, 1] * (dq_model[i] * sz)
        omega[i] = {w_p_in_i.x, w_p_in_i.y, w_p_in_i.z + dq};
        // w_p_in_i x [0, 0, dq] = [w_p_in_i.y * dq, -w_p_in_i.x * dq, 0]
        alpha[i] = {
            al_p_in_i.x + w_p_in_i.y * dq,
            al_p_in_i.y - w_p_in_i.x * dq,
            al_p_in_i.z + ddq
        };

        w_prev  = omega[i];
        al_prev = alpha[i];
        a_prev  = a_lin[i];
    }

    // 2. 反向动力学力旋量传递 + 共享电机转子惯量 Ia * ddq
    Vec3 f_child{0.0f, 0.0f, 0.0f};
    Vec3 n_child{0.0f, 0.0f, 0.0f};
    for (int i = NUM_ARM_JOINTS - 1; i >= 0; --i) {
        LinkInertialOrigin L = (i == 5) ? link6_with_payload(payload_kg) : M3_LINKS[i];
        const Vec3& w  = omega[i];
        const Vec3& al = alpha[i];

        // f_i = m * a_i + alpha x h + omega x (omega x h)
        Vec3 f_i = v_add(v_scale(a_lin[i], L.m),
                         v_add(v_cross(al, L.h),
                               v_cross(w, v_cross(w, L.h))));

        // n_i = h x a_i + I * alpha + omega x (I * omega)
        Vec3 Iw  = sym_inertia_mul(L, w);
        Vec3 Ial = sym_inertia_mul(L, al);
        Vec3 n_i = v_add(v_cross(L.h, a_lin[i]),
                         v_add(Ial, v_cross(w, Iw)));

        if (i + 1 < NUM_ARM_JOINTS) {
            Vec3 fc_in_i = mat_vec(R_rel[i + 1], f_child);
            Vec3 nc_in_i = v_add(mat_vec(R_rel[i + 1], n_child),
                                 v_cross(URDF_JOINTS[i + 1].xyz, fc_in_i));
            f_i = v_add(f_i, fc_in_i);
            n_i = v_add(n_i, nc_in_i);
        }

        out_tau_rigid_model[i] = n_i.z * URDF_JOINTS[i].axis_z + M3_IA6[i] * ddq_model[i];
        f_child = f_i;
        n_child = n_i;
    }
}

void compute_c3_feedforward_model(const float q_des_model[NUM_ARM_JOINTS],
                                  const float dq_des_model[NUM_ARM_JOINTS],
                                  const float ddq_des_model[NUM_ARM_JOINTS],
                                  float payload_kg,
                                  float out_tau_c3_model[NUM_ARM_JOINTS],
                                  float out_tau_g_model[NUM_ARM_JOINTS],
                                  float alpha_fric,
                                  float v_eps) {
    float tau_rigid[NUM_ARM_JOINTS];
    float tau_g[NUM_ARM_JOINTS];
    compute_rigid_id_model(q_des_model, dq_des_model, ddq_des_model, payload_kg, tau_rigid);
    compute_gravity_model(q_des_model, payload_kg, tau_g);

    const float inv_veps = 1.0f / std::max(v_eps, 1e-3f);
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        if (out_tau_g_model) out_tau_g_model[i] = tau_g[i];
        float dq   = dq_des_model[i];
        float th   = std::tanh(dq * inv_veps);
        float fric = M3_FC0[i] * th
                   + M3_FV[i] * dq
                   + M3_MU_LOAD[i] * fabsf(tau_g[i]) * th;
        float tot  = tau_rigid[i] + alpha_fric * fric;
        float lim  = ARM_JOINTS[i].torque_clamp;
        out_tau_c3_model[i] = std::max(-lim, std::min(lim, tot));
    }
}

void SettleMicroIntegrator::reset() {
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        tau_i[i]           = 0.0f;
        cooldown_rem[i]    = 0.0f;
        was_integrating[i] = false;
    }
}

void SettleMicroIntegrator::step(float dt_s,
                                 const float err_model[NUM_ARM_JOINTS],
                                 const float dq_des_model[NUM_ARM_JOINTS],
                                 const float dq_act_model[NUM_ARM_JOINTS],
                                 bool in_settle_window,
                                 bool contact_active) {
    if (dt_s < 1e-4f) dt_s = 1e-4f;

    // 强制 J1 / J4-J6 严格归零（杜绝 DM4310 12-bit 测速量化误触发）
    tau_i[0] = tau_i[3] = tau_i[4] = tau_i[5] = 0.0f;

    if (contact_active) {
        was_integrating[1] = was_integrating[2] = false;
        return;
    }

    if (!in_settle_window) {
        float decay = expf(-dt_s / DECAY_TAU_S);
        tau_i[1] *= decay;
        tau_i[2] *= decay;
        cooldown_rem[1] = cooldown_rem[2] = 0.0f;
        was_integrating[1] = was_integrating[2] = false;
        return;
    }

    const float ki_arr[2]    = {KI_J2, KI_J3};
    const float clamp_arr[2] = {CLAMP_J2_NM, CLAMP_J3_NM};
    for (int k = 0; k < 2; ++k) {
        int j = k + 1;  // 仅 J2 (1), J3 (2)
        if (cooldown_rem[j] > 0.0f) {
            cooldown_rem[j] = std::max(0.0f, cooldown_rem[j] - dt_s);
            continue;
        }
        if (fabsf(dq_des_model[j]) >= DQ_DES_MAX) {
            was_integrating[j] = false;
            continue;
        }
        float v_abs = fabsf(dq_act_model[j]);
        if (was_integrating[j] && v_abs >= DQ_ACT_BREAKAWAY && fabsf(tau_i[j]) > 0.05f) {
            tau_i[j] *= (1.0f - BREAKAWAY_PULLBACK);
            cooldown_rem[j]    = COOLDOWN_S;
            was_integrating[j] = false;
            continue;
        }
        float e_j = err_model[j];
        if (v_abs < DQ_ACT_HOLD && fabsf(e_j) > DEADBAND_RAD) {
            float nxt = tau_i[j] + ki_arr[k] * e_j * dt_s;
            tau_i[j] = std::max(-clamp_arr[k], std::min(clamp_arr[k], nxt));
            was_integrating[j] = true;
        } else if (fabsf(e_j) <= DEADBAND_RAD) {
            was_integrating[j] = false;
        }
    }
}

}  // namespace m3
