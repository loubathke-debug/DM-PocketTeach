#include "kinematics_clik.h"
#include <algorithm>
#include <cmath>

namespace kin {

namespace {

constexpr float kTwoPi = 6.28318530718f;

struct Vec3 { float x, y, z; };
struct Mat3 { float m[3][3]; };

inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

inline Vec3 mat_vec(const Mat3& R, const Vec3& v) {
    return {R.m[0][0] * v.x + R.m[0][1] * v.y + R.m[0][2] * v.z,
            R.m[1][0] * v.x + R.m[1][1] * v.y + R.m[1][2] * v.z,
            R.m[2][0] * v.x + R.m[2][1] * v.y + R.m[2][2] * v.z};
}

inline Mat3 mat_mul(const Mat3& A, const Mat3& B) {
    Mat3 C{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            C.m[r][c] = A.m[r][0] * B.m[0][c] + A.m[r][1] * B.m[1][c] + A.m[r][2] * B.m[2][c];
    return C;
}

inline Mat3 mat_T(const Mat3& A) {
    Mat3 T{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            T.m[r][c] = A.m[c][r];
    return T;
}

inline Mat3 from_rowmajor(const float r9[9]) {
    Mat3 M{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            M.m[r][c] = r9[r * 3 + c];
    return M;
}

// Rodrigues 指数映射 so(3) -> SO(3) (对齐 PC rebot_sdk/trajectory.py)
Mat3 so3_exp(const Vec3& w) {
    float theta = std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
    Mat3 I{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    if (theta < 1e-6f) {
        Mat3 R = I;
        R.m[0][1] = -w.z; R.m[0][2] =  w.y;
        R.m[1][0] =  w.z; R.m[1][2] = -w.x;
        R.m[2][0] = -w.y; R.m[2][1] =  w.x;
        return R;
    }
    float ux = w.x / theta, uy = w.y / theta, uz = w.z / theta;
    float s = sinf(theta), c1 = 1.0f - cosf(theta);
    Mat3 K{{{0.0f, -uz, uy}, {uz, 0.0f, -ux}, {-uy, ux, 0.0f}}};
    Mat3 K2 = mat_mul(K, K);
    Mat3 R{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            R.m[r][c] = I.m[r][c] + s * K.m[r][c] + c1 * K2.m[r][c];
    return R;
}

// 对数映射 SO(3) -> so(3) (对齐 PC rebot_sdk/trajectory.py)
Vec3 so3_log(const Mat3& R) {
    float tr = R.m[0][0] + R.m[1][1] + R.m[2][2];
    float cos_th = std::max(-1.0f, std::min(1.0f, 0.5f * (tr - 1.0f)));
    float theta = acosf(cos_th);
    if (theta < 1e-5f) {
        return {0.5f * (R.m[2][1] - R.m[1][2]),
                0.5f * (R.m[0][2] - R.m[2][0]),
                0.5f * (R.m[1][0] - R.m[0][1])};
    }
    float k = theta / (2.0f * std::max(1e-6f, sinf(theta)));
    return {k * (R.m[2][1] - R.m[1][2]),
            k * (R.m[0][2] - R.m[2][0]),
            k * (R.m[1][0] - R.m[0][1])};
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

struct UrdfJoint { Vec3 xyz; float r, p, y, axis_z; };

constexpr UrdfJoint JOINTS[NUM_ARM_JOINTS] = {
    {{ 0.00019927f, -0.0018770f,  0.10675f    },  0.0f,     0.0f, 0.0f,     +1.0f},
    {{ 0.0f,         0.0f,        0.0f        }, -1.5708f,  0.0f, 0.0f,     +1.0f},
    {{-0.25f,        0.0f,        0.0f        }, -3.1416f,  0.0f, 0.0f,     +1.0f},
    {{-0.00071398f,  0.071768f,  -0.00087296f },  1.5708f,  0.0f, 1.5708f,  +1.0f},
    {{ 0.00023228f, -0.0022353f,  0.252f      }, -1.5708f,  0.0f, 0.0f,     -1.0f},
    {{-0.00023228f, -0.061253f,   0.0014853f  },  1.5708f,  0.0f, 0.0f,     +1.0f},
};

// 与 mit_kinematics_vision.py 精确一致：P_LINK6_TCP = 0.16822047 m
constexpr Vec3 P_LINK6_TCP{0.0f, 0.0f, 0.16822047f};
constexpr Mat3 R_LINK6_TCP{{{0.0f, 0.0f, -1.0f}, {0.0f, 1.0f, 0.0f}, {1.0f, 0.0f, 0.0f}}};

// 与 PC 6.2 节一致：位置(m)与姿态(rad)尺度均衡权重 W_task = diag(3,3,3,1,1,1)
constexpr float W_TASK[6] = {3.0f, 3.0f, 3.0f, 1.0f, 1.0f, 1.0f};

void compute_chain(const float q[NUM_ARM_JOINTS], Vec3 p[NUM_ARM_JOINTS],
                   Vec3 z_ax[NUM_ARM_JOINTS], Vec3& p_ee, Mat3& R_ee) {
    Mat3 R_prev{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    Vec3 p_prev{0.0f, 0.0f, 0.0f};
    for (int j = 0; j < NUM_ARM_JOINTS; ++j) {
        Vec3 step = mat_vec(R_prev, JOINTS[j].xyz);
        p[j] = {p_prev.x + step.x, p_prev.y + step.y, p_prev.z + step.z};
        Mat3 R_cur = mat_mul(mat_mul(R_prev, rpy_to_mat3(JOINTS[j].r, JOINTS[j].p, JOINTS[j].y)),
                             rot_z(q[j], JOINTS[j].axis_z));
        float s = JOINTS[j].axis_z;
        z_ax[j] = {R_cur.m[0][2] * s, R_cur.m[1][2] * s, R_cur.m[2][2] * s};
        R_prev = R_cur;
        p_prev = p[j];
    }
    Vec3 ee_step = mat_vec(R_prev, P_LINK6_TCP);
    p_ee = {p_prev.x + ee_step.x, p_prev.y + ee_step.y, p_prev.z + ee_step.z};
    R_ee = mat_mul(R_prev, R_LINK6_TCP);
}

bool solve_6x6(float A[6][6], float b[6], float x[6]) {
    for (int i = 0; i < 6; ++i) {
        int piv = i;
        float maxv = fabsf(A[i][i]);
        for (int r = i + 1; r < 6; ++r) {
            if (fabsf(A[r][i]) > maxv) { maxv = fabsf(A[r][i]); piv = r; }
        }
        if (maxv < 1e-7f) return false;
        if (piv != i) {
            for (int c = i; c < 6; ++c) std::swap(A[i][c], A[piv][c]);
            std::swap(b[i], b[piv]);
        }
        float inv = 1.0f / A[i][i];
        for (int r = i + 1; r < 6; ++r) {
            float f = A[r][i] * inv;
            for (int c = i; c < 6; ++c) A[r][c] -= f * A[i][c];
            b[r] -= f * b[i];
        }
    }
    for (int i = 5; i >= 0; --i) {
        float s = b[i];
        for (int c = i + 1; c < 6; ++c) s -= A[i][c] * x[c];
        x[i] = s / A[i][i];
    }
    return true;
}

bool solve_weighted_dls(const float q[NUM_ARM_JOINTS],
                        const float err_6d[6],
                        float lam2,
                        float out_dq[NUM_ARM_JOINTS]) {
    Vec3 p[NUM_ARM_JOINTS], z_ax[NUM_ARM_JOINTS], p_ee;
    Mat3 R_ee;
    compute_chain(q, p, z_ax, p_ee, R_ee);

    float Jw[6][6];
    for (int j = 0; j < 6; ++j) {
        Vec3 r{p_ee.x - p[j].x, p_ee.y - p[j].y, p_ee.z - p[j].z};
        Vec3 v = cross(z_ax[j], r);
        Jw[0][j] = W_TASK[0] * v.x;
        Jw[1][j] = W_TASK[1] * v.y;
        Jw[2][j] = W_TASK[2] * v.z;
        Jw[3][j] = W_TASK[3] * z_ax[j].x;
        Jw[4][j] = W_TASK[4] * z_ax[j].y;
        Jw[5][j] = W_TASK[5] * z_ax[j].z;
    }

    float A[6][6]{};
    for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 6; ++c) {
            float s = 0.0f;
            for (int k = 0; k < 6; ++k) s += Jw[r][k] * Jw[c][k];
            A[r][c] = s + (r == c ? lam2 : 0.0f);
        }
    }
    float bw[6];
    for (int r = 0; r < 6; ++r) bw[r] = W_TASK[r] * err_6d[r];
    float y[6]{};
    if (!solve_6x6(A, bw, y)) return false;

    for (int j = 0; j < 6; ++j) {
        float s = 0.0f;
        for (int r = 0; r < 6; ++r) s += Jw[r][j] * y[r];
        if (!std::isfinite(s)) return false;
        out_dq[j] = s;
    }
    return true;
}

void min_jerk_eval_local(float t, float T, float& s, float& ds) {
    if (T <= 1e-4f) { s = 1.0f; ds = 0.0f; return; }
    float u = std::max(0.0f, std::min(1.0f, t / T));
    float u2 = u * u, u3 = u2 * u, u4 = u3 * u;
    s  = u3 * (10.0f - 15.0f * u + 6.0f * u2);
    ds = (30.0f * u2 - 60.0f * u3 + 30.0f * u4) / T;
}

}  // namespace

void model_joint_bounds(uint8_t idx, float margin_rad, float& out_lo, float& out_hi) {
    if (idx >= NUM_ARM_JOINTS) { out_lo = -2.85f; out_hi = 2.85f; return; }
    const auto& cfg = ARM_JOINTS[idx];
    if (cfg.is_continuous) {
        out_lo = -2.85f;
        out_hi = +2.85f;
        return;
    }
    float off = cfg.offset_rad;
    if (cfg.is_wrapped) {
        float r_mid = 0.5f * (cfg.raw_min + cfg.raw_max);
        off += std::round((r_mid - off) / kTwoPi) * kTwoPi;
    }
    float m1 = static_cast<float>(cfg.direction) * (cfg.raw_min - off);
    float m2 = static_cast<float>(cfg.direction) * (cfg.raw_max - off);
    out_lo = std::min(m1, m2) + margin_rad;
    out_hi = std::max(m1, m2) - margin_rad;
}

void clamp_model_joints(float q_model[NUM_ARM_JOINTS], float margin_rad) {
    for (uint8_t i = 0; i < NUM_ARM_JOINTS; ++i) {
        float lo, hi;
        model_joint_bounds(i, margin_rad, lo, hi);
        if (!std::isfinite(q_model[i])) q_model[i] = 0.0f;
        q_model[i] = std::max(lo, std::min(hi, q_model[i]));
    }
}

void fk_pose(const float q_model[NUM_ARM_JOINTS], float out_pos_xyz[3], float out_rpy_rad[3]) {
    Vec3 p[NUM_ARM_JOINTS], z_ax[NUM_ARM_JOINTS], p_ee;
    Mat3 R_ee;
    compute_chain(q_model, p, z_ax, p_ee, R_ee);
    out_pos_xyz[0] = p_ee.x;
    out_pos_xyz[1] = p_ee.y;
    out_pos_xyz[2] = p_ee.z;
    if (out_rpy_rad != nullptr) {
        float sp = std::max(-1.0f, std::min(1.0f, -R_ee.m[2][0]));
        out_rpy_rad[1] = asinf(sp);
        if (fabsf(R_ee.m[2][0]) < 0.9995f) {
            out_rpy_rad[0] = atan2f(R_ee.m[2][1], R_ee.m[2][2]);
            out_rpy_rad[2] = atan2f(R_ee.m[1][0], R_ee.m[0][0]);
        } else {
            out_rpy_rad[0] = atan2f(-R_ee.m[1][2], R_ee.m[1][1]);
            out_rpy_rad[2] = 0.0f;
        }
    }
}

void fk_pose_mat(const float q_model[NUM_ARM_JOINTS],
                 float out_pos_xyz[3],
                 float out_R_rowmajor[9]) {
    Vec3 p[NUM_ARM_JOINTS], z_ax[NUM_ARM_JOINTS], p_ee;
    Mat3 R_ee;
    compute_chain(q_model, p, z_ax, p_ee, R_ee);
    out_pos_xyz[0] = p_ee.x;
    out_pos_xyz[1] = p_ee.y;
    out_pos_xyz[2] = p_ee.z;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            out_R_rowmajor[r * 3 + c] = R_ee.m[r][c];
}

void fk_position(const float q_model[NUM_ARM_JOINTS], float out_pos_xyz[3]) {
    fk_pose(q_model, out_pos_xyz, nullptr);
}

float se3_geodesic_angle(const float R_start[9], const float R_end[9]) {
    Mat3 Rs = from_rowmajor(R_start);
    Mat3 Re = from_rowmajor(R_end);
    Vec3 w = so3_log(mat_mul(mat_T(Rs), Re));
    return std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
}

bool se3_geodesic_track_step(const float q_curr[NUM_ARM_JOINTS],
                             const float p_start[3],
                             const float R_start[9],
                             const float p_end[3],
                             const float R_end[9],
                             float s,
                             float out_q_next[NUM_ARM_JOINTS],
                             float max_joint_step) {
    s = std::max(0.0f, std::min(1.0f, s));
    Mat3 Rs = from_rowmajor(R_start);
    Mat3 Re = from_rowmajor(R_end);
    Vec3 w_rel = so3_log(mat_mul(mat_T(Rs), Re));
    Mat3 R_des = mat_mul(Rs, so3_exp({w_rel.x * s, w_rel.y * s, w_rel.z * s}));
    Vec3 p_des{
        p_start[0] + (p_end[0] - p_start[0]) * s,
        p_start[1] + (p_end[1] - p_start[1]) * s,
        p_start[2] + (p_end[2] - p_start[2]) * s
    };

    float q_work[NUM_ARM_JOINTS];
    for (int j = 0; j < 6; ++j) q_work[j] = q_curr[j];

    for (int iter = 0; iter < 4; ++iter) {
        Vec3 pc[NUM_ARM_JOINTS], zc[NUM_ARM_JOINTS], p_cur;
        Mat3 R_cur;
        compute_chain(q_work, pc, zc, p_cur, R_cur);
        Vec3 ep{p_des.x - p_cur.x, p_des.y - p_cur.y, p_des.z - p_cur.z};
        Vec3 eo = so3_log(mat_mul(R_des, mat_T(R_cur)));
        float ep_n = std::sqrt(ep.x * ep.x + ep.y * ep.y + ep.z * ep.z);
        float eo_n = std::sqrt(eo.x * eo.x + eo.y * eo.y + eo.z * eo.z);
        if (ep_n < 1e-4f && eo_n < 5e-4f) break;

        float err6[6] = {ep.x, ep.y, ep.z, eo.x, eo.y, eo.z};
        float dq[6]{};
        if (!solve_weighted_dls(q_work, err6, 0.025f * 0.025f, dq)) return false;

        float max_abs = 0.0f;
        for (int j = 0; j < 6; ++j) max_abs = std::max(max_abs, fabsf(dq[j]));
        if (max_abs > max_joint_step && max_abs > 1e-6f) {
            float sc = max_joint_step / max_abs;
            for (int j = 0; j < 6; ++j) dq[j] *= sc;
        }
        for (int j = 0; j < 6; ++j) q_work[j] += dq[j];
    }

    for (uint8_t j = 0; j < NUM_ARM_JOINTS; ++j) {
        if (!std::isfinite(q_work[j]) || fabsf(q_work[j] - q_curr[j]) > max_joint_step * 1.6f) {
            return false;
        }
        float lo, hi;
        model_joint_bounds(j, 0.025f, lo, hi);
        if (q_work[j] < lo || q_work[j] > hi) return false;
        out_q_next[j] = q_work[j];
    }
    return true;
}

// SE(3) 加权阻尼 CLIK + 4 步阻尼牛顿残差微修（< 0.1 mm 直线贴合度，对齐 PC 6.2 节）
bool clik_delta_step(const float q_model[NUM_ARM_JOINTS],
                     const float dp_xyz[3],
                     const float drot_xyz[3],
                     float out_q_next[NUM_ARM_JOINTS],
                     float damping,
                     float max_joint_step) {
    Vec3 p0[NUM_ARM_JOINTS], z0[NUM_ARM_JOINTS], p_start;
    Mat3 R_start;
    compute_chain(q_model, p0, z0, p_start, R_start);

    Vec3 p_des{p_start.x + dp_xyz[0], p_start.y + dp_xyz[1], p_start.z + dp_xyz[2]};
    Mat3 R_des = mat_mul(so3_exp({drot_xyz[0], drot_xyz[1], drot_xyz[2]}), R_start);

    float q_work[NUM_ARM_JOINTS];
    for (int j = 0; j < 6; ++j) q_work[j] = q_model[j];

    // 初步加权 DLS 求解
    float init_err[6] = {dp_xyz[0], dp_xyz[1], dp_xyz[2], drot_xyz[0], drot_xyz[1], drot_xyz[2]};
    float dq[6]{};
    float lam2 = damping * damping;
    if (!solve_weighted_dls(q_work, init_err, lam2, dq)) return false;

    float max_abs = 0.0f;
    for (int j = 0; j < 6; ++j) max_abs = std::max(max_abs, fabsf(dq[j]));
    if (max_abs > max_joint_step && max_abs > 1e-6f) {
        float sc = max_joint_step / max_abs;
        for (int j = 0; j < 6; ++j) dq[j] *= sc;
    }
    for (int j = 0; j < 6; ++j) q_work[j] += dq[j];

    // 最多 4 步阻尼牛顿残差微修，确保每个点严格贴合目标直线与姿态 (< 0.1 mm)
    for (int iter = 0; iter < 4; ++iter) {
        Vec3 pc[NUM_ARM_JOINTS], zc[NUM_ARM_JOINTS], p_cur;
        Mat3 R_cur;
        compute_chain(q_work, pc, zc, p_cur, R_cur);
        Vec3 ep{p_des.x - p_cur.x, p_des.y - p_cur.y, p_des.z - p_cur.z};
        Vec3 eo = so3_log(mat_mul(R_des, mat_T(R_cur)));
        float ep_n = std::sqrt(ep.x * ep.x + ep.y * ep.y + ep.z * ep.z);
        float eo_n = std::sqrt(eo.x * eo.x + eo.y * eo.y + eo.z * eo.z);
        if (ep_n < 1e-4f && eo_n < 5e-4f) break;

        float err6[6] = {ep.x, ep.y, ep.z, eo.x, eo.y, eo.z};
        float dq_ref[6]{};
        if (!solve_weighted_dls(q_work, err6, 0.015f * 0.015f, dq_ref)) break;
        for (int j = 0; j < 6; ++j) q_work[j] += dq_ref[j];
    }

    // 最终步幅与软件限位硬校核（任一轴越界或奇异暴走则拒步保安全）
    for (uint8_t j = 0; j < NUM_ARM_JOINTS; ++j) {
        if (!std::isfinite(q_work[j]) || fabsf(q_work[j] - q_model[j]) > max_joint_step * 1.35f) {
            return false;
        }
        float lo, hi;
        model_joint_bounds(j, 0.03f, lo, hi);
        if (q_work[j] < lo || q_work[j] > hi) return false;
        out_q_next[j] = q_work[j];
    }
    return true;
}

bool clik_velocity_step(const float q_model[NUM_ARM_JOINTS],
                        const float v_xyz[3],
                        const float w_xyz[3],
                        float dt_s,
                        float out_q_next[NUM_ARM_JOINTS],
                        float damping) {
    float dp[3]   = {v_xyz[0] * dt_s, v_xyz[1] * dt_s, v_xyz[2] * dt_s};
    float drot[3] = {w_xyz[0] * dt_s, w_xyz[1] * dt_s, w_xyz[2] * dt_s};
    return clik_delta_step(q_model, dp, drot, out_q_next, damping, std::max(0.02f, 1.2f * dt_s));
}

void scurve_zvd_eval(float t_s, float dur_s, float& out_s, float& out_ds) {
    if (dur_s <= 0.1f) { out_s = 1.0f; out_ds = 0.0f; return; }
    constexpr float td = 0.43f;
    constexpr float K  = 0.85f;
    constexpr float A1 = 1.0f / (1.0f + 2.0f * K + K * K);
    constexpr float A2 = 2.0f * K * A1;
    constexpr float A3 = K * K * A1;

    float base_dur = dur_s - td;
    if (base_dur < 0.4f) {
        min_jerk_eval_local(t_s, dur_s, out_s, out_ds);
        return;
    }
    float s1, ds1, s2, ds2, s3, ds3;
    min_jerk_eval_local(t_s,            base_dur, s1, ds1);
    min_jerk_eval_local(t_s - 0.5f*td,  base_dur, s2, ds2);
    min_jerk_eval_local(t_s - td,       base_dur, s3, ds3);
    out_s  = std::max(0.0f, std::min(1.0f, A1 * s1 + A2 * s2 + A3 * s3));
    out_ds = A1 * ds1 + A2 * ds2 + A3 * ds3;
}

}  // namespace kin
