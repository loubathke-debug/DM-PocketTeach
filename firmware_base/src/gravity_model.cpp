#include "gravity_model.h"
#include "damiao_protocol.h"
#include "m3_dynamics.h"
#include <algorithm>
#include <cmath>

namespace gravity {

namespace {

struct Vec3 { float x, y, z; };
struct Mat3 { float m[3][3]; };

inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

inline float dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 mat_vec(const Mat3& R, const Vec3& v) {
    return {R.m[0][0] * v.x + R.m[0][1] * v.y + R.m[0][2] * v.z,
            R.m[1][0] * v.x + R.m[1][1] * v.y + R.m[1][2] * v.z,
            R.m[2][0] * v.x + R.m[2][1] * v.y + R.m[2][2] * v.z};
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

Mat3 rpy_to_mat3(float r, float p, float y) {
    float cr = cosf(r), sr = sinf(r);
    float cp = cosf(p), sp = sinf(p);
    float cy = cosf(y), sy = sinf(y);
    Mat3 R;
    R.m[0][0] = cy * cp;  R.m[0][1] = cy * sp * sr - sy * cr;  R.m[0][2] = cy * sp * cr + sy * sr;
    R.m[1][0] = sy * cp;  R.m[1][1] = sy * sp * sr + cy * cr;  R.m[1][2] = sy * sp * cr - cy * sr;
    R.m[2][0] = -sp;      R.m[2][1] = cp * sr;                 R.m[2][2] = cp * cr;
    return R;
}

Mat3 rot_z(float q, float axis_sign) {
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

constexpr UrdfJoint URDF_JOINTS[NUM_ARM_JOINTS] = {
    {{ 0.00019927f, -0.0018770f,  0.10675f    },  0.0f,     0.0f, 0.0f,     +1.0f},
    {{ 0.0f,         0.0f,        0.0f        }, -1.5708f,  0.0f, 0.0f,     +1.0f},
    {{-0.25f,        0.0f,        0.0f        }, -3.1416f,  0.0f, 0.0f,     +1.0f},
    {{-0.00071398f,  0.071768f,  -0.00087296f },  1.5708f,  0.0f, 1.5708f,  +1.0f},
    {{ 0.00023228f, -0.0022353f,  0.252f      }, -1.5708f,  0.0f, 0.0f,     -1.0f},
    {{-0.00023228f, -0.061253f,   0.0014853f  },  1.5708f,  0.0f, 0.0f,     +1.0f},
};

constexpr Vec3 P_LINK6_TCP{0.0f, 0.0f, 0.16822047f};

struct BaseParamMeta {
    uint8_t link_idx;
    uint8_t comp_idx;
};

constexpr BaseParamMeta GRAV_META[10] = {
    {1, 1}, {1, 2}, {2, 1}, {2, 2}, {3, 1},
    {3, 2}, {4, 1}, {5, 1}, {5, 2}, {5, 3},
};

// 默认初始化为封板 M3 Frozen 刚体参数的精确 10 维重力基投影（误差 < 1.6e-14 Nm）
static float g_grav_values[10] = {
    m3::M3_GRAV10_DEFAULT[0], m3::M3_GRAV10_DEFAULT[1], m3::M3_GRAV10_DEFAULT[2],
    m3::M3_GRAV10_DEFAULT[3], m3::M3_GRAV10_DEFAULT[4], m3::M3_GRAV10_DEFAULT[5],
    m3::M3_GRAV10_DEFAULT[6], m3::M3_GRAV10_DEFAULT[7], m3::M3_GRAV10_DEFAULT[8],
    m3::M3_GRAV10_DEFAULT[9],
};
static bool g_custom_grav_override = false;

void compute_kin_chain(const float q_model[NUM_ARM_JOINTS],
                       Mat3 R[NUM_ARM_JOINTS],
                       Vec3 p[NUM_ARM_JOINTS],
                       Vec3 z_axis[NUM_ARM_JOINTS],
                       Vec3& p_tcp) {
    Mat3 R_prev{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    Vec3 p_prev{0.0f, 0.0f, 0.0f};

    for (int j = 0; j < NUM_ARM_JOINTS; ++j) {
        Vec3 step = mat_vec(R_prev, URDF_JOINTS[j].xyz);
        p[j] = {p_prev.x + step.x, p_prev.y + step.y, p_prev.z + step.z};
        Mat3 R_fixed = rpy_to_mat3(URDF_JOINTS[j].roll, URDF_JOINTS[j].pitch, URDF_JOINTS[j].yaw);
        Mat3 R_joint = rot_z(q_model[j], URDF_JOINTS[j].axis_z);
        R[j] = mat_mul(mat_mul(R_prev, R_fixed), R_joint);
        float s = URDF_JOINTS[j].axis_z;
        z_axis[j] = {R[j].m[0][2] * s, R[j].m[1][2] * s, R[j].m[2][2] * s};
        R_prev = R[j];
        p_prev = p[j];
    }
    Vec3 ee_step = mat_vec(R_prev, P_LINK6_TCP);
    p_tcp = {p_prev.x + ee_step.x, p_prev.y + ee_step.y, p_prev.z + ee_step.z};
}

}  // namespace

void set_gravity_params(const float params[10]) {
    bool differs = false;
    for (int i = 0; i < 10; ++i) {
        if (std::isfinite(params[i])) {
            g_grav_values[i] = params[i];
            if (fabsf(params[i] - m3::M3_GRAV10_DEFAULT[i]) > 1e-4f) differs = true;
        }
    }
    g_custom_grav_override = differs;
}

void get_gravity_params(float out_params[10]) {
    for (int i = 0; i < 10; ++i) out_params[i] = g_grav_values[i];
}

void compute_tcp_position(const float q_model[NUM_ARM_JOINTS],
                          float out_tcp_xyz[3]) {
    m3::compute_tcp_position(q_model, out_tcp_xyz);
}

void compute_gravity_with_payload_model(const float q_model[NUM_ARM_JOINTS],
                                        float payload_kg,
                                        float out_tau_g_model[NUM_ARM_JOINTS]) {
    if (!g_custom_grav_override) {
        m3::compute_gravity_model(q_model, payload_kg, out_tau_g_model);
        return;
    }
    Mat3 R[NUM_ARM_JOINTS];
    Vec3 p[NUM_ARM_JOINTS], z_axis[NUM_ARM_JOINTS], p_tcp;
    compute_kin_chain(q_model, R, p, z_axis, p_tcp);

    const Vec3 g_up{0.0f, 0.0f, 9.81f};
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) out_tau_g_model[i] = 0.0f;

    for (int k = 0; k < 10; ++k) {
        int j = GRAV_META[k].link_idx;
        int col = GRAV_META[k].comp_idx - 1;
        Vec3 r_vec{R[j].m[0][col], R[j].m[1][col], R[j].m[2][col]};
        Vec3 r_cross_g = cross(r_vec, g_up);
        for (int i = 0; i <= j; ++i) {
            out_tau_g_model[i] += dot(z_axis[i], r_cross_g) * g_grav_values[k];
        }
    }

    float max_kg = static_cast<float>(MAX_PAYLOAD_GRAMS) * 0.001f;
    float m_pay  = std::max(0.0f, std::min(max_kg, std::isfinite(payload_kg) ? payload_kg : 0.0f));
    if (m_pay > 1e-4f) {
        Vec3 f_up{0.0f, 0.0f, m_pay * 9.81f};
        for (int i = 1; i < NUM_ARM_JOINTS; ++i) {
            Vec3 r_i{p_tcp.x - p[i].x, p_tcp.y - p[i].y, p_tcp.z - p[i].z};
            out_tau_g_model[i] += dot(z_axis[i], cross(r_i, f_up));
        }
    }

    out_tau_g_model[0] = 0.0f;
}

void compute_gravity_model(const float q_model[NUM_ARM_JOINTS],
                           float out_tau_g_model[NUM_ARM_JOINTS]) {
    compute_gravity_with_payload_model(q_model, 0.0f, out_tau_g_model);
}

void compute_drag_feedforward_raw(const float q_model[NUM_ARM_JOINTS],
                                  const float q_raw[NUM_ARM_JOINTS],
                                  float scale,
                                  int8_t j4_wrap_k,
                                  float out_tff_raw[NUM_ARM_JOINTS],
                                  float out_wall_raw[NUM_ARM_JOINTS],
                                  float payload_kg) {
    scale = std::max(0.0f, std::min(MAX_ALLOWED_GRAV_SCALE, scale));
    float tau_g_model[NUM_ARM_JOINTS];
    compute_gravity_with_payload_model(q_model, payload_kg, tau_g_model);

    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        const auto& cfg = ARM_JOINTS[i];
        float tau_g_raw = scale * static_cast<float>(cfg.direction) * tau_g_model[i];

        float wall = 0.0f;
        if (!cfg.is_continuous) {
            float r_lo, r_hi;
            damiao::shifted_raw_bounds(static_cast<uint8_t>(i), cfg.is_wrapped ? j4_wrap_k : 0, r_lo, r_hi);
            float lo_trigger = r_lo + WALL_MARGIN_RAD;
            float hi_trigger = r_hi - WALL_MARGIN_RAD;
            if (q_raw[i] < lo_trigger) {
                wall = std::min(WALL_MAX_TORQUE, std::max(0.0f, WALL_STIFFNESS * (lo_trigger - q_raw[i])));
            } else if (q_raw[i] > hi_trigger) {
                wall = std::max(-WALL_MAX_TORQUE, std::min(0.0f, -WALL_STIFFNESS * (q_raw[i] - hi_trigger)));
            }
        }
        if (out_wall_raw) out_wall_raw[i] = wall;
        float total = tau_g_raw + wall;
        out_tff_raw[i] = std::max(-cfg.torque_clamp, std::min(cfg.torque_clamp, total));
    }
}

void compute_external_torque_residual(const float q_model[NUM_ARM_JOINTS],
                                      const float tau_meas_raw[NUM_ARM_JOINTS],
                                      float out_tau_ext_model[NUM_ARM_JOINTS],
                                      float payload_kg) {
    float tau_g_model[NUM_ARM_JOINTS];
    compute_gravity_with_payload_model(q_model, payload_kg, tau_g_model);
    for (int i = 0; i < NUM_ARM_JOINTS; ++i) {
        float tau_meas_model = static_cast<float>(ARM_JOINTS[i].direction) * tau_meas_raw[i];
        out_tau_ext_model[i] = tau_meas_model - tau_g_model[i];
    }
}

}  // namespace gravity
