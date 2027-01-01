#include "arm_ik.h"
#include "firmware.h"

#include <math.h>
#include <string.h>

/*
 * Calibrated 7-DOF arm kinematics embedded directly from:
 *   - model/reference-9cbb6eb2/step_fk.urdf (SHA256 d02dfe50...)
 *   - mc02_home/fk_calibration.json (16-group STEP calibration)
 *
 * Pure single-precision hardware FPU (1-cycle FMA on Cortex-M7 @ 520 MHz).
 */

static const float LINK_XYZ_MM[ARM_AXES][3] = {
    {   0.0f,            0.0f,          0.0f          }, /* joint1 */
    {   0.0f,            0.0f,          0.0f          }, /* joint2 */
    { 366.1484210526f,  22.0f,        -35.0f          }, /* joint3 */
    { 116.9468421053f, -19.99526316f,  28.0f          }, /* joint4 */
    { -72.20f,           0.0f,         35.0f          }, /* joint5 */
    {-289.84f,           0.0f,          0.0f          }, /* joint6 */
    {   0.0f,            0.0f,        -13.25f         }, /* joint7 */
};

static const float JOINT_AXIS[ARM_AXES][3] = {
    {  0.0f,  0.0f,  1.0f }, /* joint1: +Z */
    {  0.0f, -1.0f,  0.0f }, /* joint2: -Y */
    {  1.0f,  0.0f,  0.0f }, /* joint3: +X */
    {  0.0f, -1.0f,  0.0f }, /* joint4: -Y */
    {  1.0f,  0.0f,  0.0f }, /* joint5: +X */
    {  0.0f,  0.0f, -1.0f }, /* joint6: -Z */
    { -1.0f,  0.0f,  0.0f }, /* joint7: -X */
};

static const float JOINT_LIMIT_LO[ARM_AXES] = {
    -3.141593f, -0.174533f, -3.141593f, -5.759587f, -1.570796f, -0.523599f, -3.141593f
};

static const float JOINT_LIMIT_HI[ARM_AXES] = {
     3.141593f,  3.141593f,  3.141593f,  0.000000f,  1.570796f,  5.759587f,  3.141593f
};

/* Calibrated motor-to-joint parameters from mc02_home/fk_calibration.json */
static const float CAL_DIR[ARM_AXES]       = { -1.0f,  1.0f,  1.0f,  1.0f, -1.0f, -1.0f, -1.0f };
static const float CAL_RATIO[ARM_AXES]     = {  2.0f,  1.0f,  1.0f,  1.0f,  1.0f,  1.0f,  1.0f };
static const float CAL_MOTOR_DEG[ARM_AXES] = {
      83.438875f,
     177.511152f,
      44.668209f,
    -171.373299f,
     -10.584000f,
     108.828000f,
     -60.834856f
};
static const float CAL_JOINT_DEG[ARM_AXES] = {
     169.851733f,
      68.804144f,
     -69.319950f,
    -114.927127f,
      40.005100f,
     136.312587f,
    -112.689356f
};

static const float MOTOR_LIMITS[ARM_AXES] = {
    12.49f, 12.49f, 12.556f, 12.556f,
    20.588113f, 20.588113f, 20.588113f
};

/* Tool rotation R_tcp = Ry(+pi/2) = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]] */
static const float TCP_ROT[3][3] = {
    {  0.0f, 0.0f, 1.0f },
    {  0.0f, 1.0f, 0.0f },
    { -1.0f, 0.0f, 0.0f }
};

volatile ArmIkConfig arm_ik_cfg;
volatile ArmIkStatus arm_ik_status;

static float ik_q_cmd[ARM_AXES];
static float ik_p_des[3];
static float ik_R_des[3][3];
static float ik_lower[ARM_AXES];
static float ik_upper[ARM_AXES];
static bool  ik_ready;

static void mat3_mul(const float A[3][3], const float B[3][3], float C[3][3])
{
    float T[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            T[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
        }
    }
    memcpy(C, T, sizeof(T));
}

static void mat3_mul_bt(const float A[3][3], const float B[3][3], float C[3][3])
{
    float T[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            T[i][j] = A[i][0] * B[j][0] + A[i][1] * B[j][1] + A[i][2] * B[j][2];
        }
    }
    memcpy(C, T, sizeof(T));
}

static void mat3_rodrigues(const float axis[3], float angle, float R[3][3])
{
    float co = cosf(angle);
    float si = sinf(angle);
    float d = 1.0f - co;
    float x = axis[0], y = axis[1], z = axis[2];
    R[0][0] = co + d * x * x;     R[0][1] = d * x * y - si * z; R[0][2] = d * x * z + si * y;
    R[1][0] = d * y * x + si * z; R[1][1] = co + d * y * y;     R[1][2] = d * y * z - si * x;
    R[2][0] = d * z * x - si * y; R[2][1] = d * z * y + si * x; R[2][2] = co + d * z * z;
}

static void rotvec_to_mat3(const float rv[3], float R[3][3])
{
    float theta = sqrtf(rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2]);
    if (theta < 1.0e-6f) {
        R[0][0] = 1.0f;    R[0][1] = -rv[2]; R[0][2] =  rv[1];
        R[1][0] =  rv[2];  R[1][1] =  1.0f;  R[1][2] = -rv[0];
        R[2][0] = -rv[1];  R[2][1] =  rv[0]; R[2][2] =  1.0f;
        return;
    }
    float inv = 1.0f / theta;
    float ax[3] = { rv[0] * inv, rv[1] * inv, rv[2] * inv };
    mat3_rodrigues(ax, theta, R);
}

static void mat3_to_rotvec(const float R[3][3], float rv[3])
{
    /* Numerically accurate SO(3) logarithm using atan2(||w||, tr - 1) for full single-precision accuracy */
    float wx = R[2][1] - R[1][2];
    float wy = R[0][2] - R[2][0];
    float wz = R[1][0] - R[0][1];
    float w_norm = sqrtf(wx * wx + wy * wy + wz * wz);
    float tr = R[0][0] + R[1][1] + R[2][2];
    float theta = atan2f(w_norm, tr - 1.0f);

    if (theta < 1.0e-4f) {
        float k = 0.5f + (theta * theta) * (1.0f / 12.0f);
        rv[0] = k * wx;
        rv[1] = k * wy;
        rv[2] = k * wz;
        return;
    }
    if (theta > 3.14159265f - 1.0e-3f) {
        float xx = 0.5f * (R[0][0] + 1.0f);
        float yy = 0.5f * (R[1][1] + 1.0f);
        float zz = 0.5f * (R[2][2] + 1.0f);
        float ax[3] = {0.0f, 0.0f, 0.0f};
        if (xx >= yy && xx >= zz) {
            ax[0] = sqrtf(xx > 0.0f ? xx : 0.0f);
            if (ax[0] > 1.0e-5f) {
                ax[1] = 0.25f * (R[0][1] + R[1][0]) / ax[0];
                ax[2] = 0.25f * (R[0][2] + R[2][0]) / ax[0];
            }
        } else if (yy >= xx && yy >= zz) {
            ax[1] = sqrtf(yy > 0.0f ? yy : 0.0f);
            if (ax[1] > 1.0e-5f) {
                ax[0] = 0.25f * (R[0][1] + R[1][0]) / ax[1];
                ax[2] = 0.25f * (R[1][2] + R[2][1]) / ax[1];
            }
        } else {
            ax[2] = sqrtf(zz > 0.0f ? zz : 0.0f);
            if (ax[2] > 1.0e-5f) {
                ax[0] = 0.25f * (R[0][2] + R[2][0]) / ax[2];
                ax[1] = 0.25f * (R[1][2] + R[2][1]) / ax[2];
            }
        }
        float nrm = sqrtf(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]);
        if (nrm > 1.0e-6f) {
            float s = theta / nrm;
            rv[0] = ax[0] * s;
            rv[1] = ax[1] * s;
            rv[2] = ax[2] * s;
        } else {
            rv[0] = rv[1] = rv[2] = 0.0f;
        }
        return;
    }

    float s = (w_norm > 1.0e-7f) ? (theta / w_norm) : 0.5f;
    rv[0] = s * wx;
    rv[1] = s * wy;
    rv[2] = s * wz;
}

static void mat3_orthonormalize(float R[3][3])
{
    float x[3] = { R[0][0], R[1][0], R[2][0] };
    float y[3] = { R[0][1], R[1][1], R[2][1] };
    float nx = sqrtf(x[0]*x[0] + x[1]*x[1] + x[2]*x[2]);
    if (nx > 1.0e-7f) { float inv = 1.0f / nx; x[0] *= inv; x[1] *= inv; x[2] *= inv; }
    float dot = x[0]*y[0] + x[1]*y[1] + x[2]*y[2];
    y[0] -= dot * x[0]; y[1] -= dot * x[1]; y[2] -= dot * x[2];
    float ny = sqrtf(y[0]*y[0] + y[1]*y[1] + y[2]*y[2]);
    if (ny > 1.0e-7f) { float inv = 1.0f / ny; y[0] *= inv; y[1] *= inv; y[2] *= inv; }
    float z[3] = {
        x[1]*y[2] - x[2]*y[1],
        x[2]*y[0] - x[0]*y[2],
        x[0]*y[1] - x[1]*y[0]
    };
    for (int i = 0; i < 3; ++i) {
        R[i][0] = x[i];
        R[i][1] = y[i];
        R[i][2] = z[i];
    }
}

/* Cyclic Jacobi eigendecomposition of symmetric 6x6 PSD matrix A = V * diag(evals) * V^T */
static void jacobi_sym6(float A[6][6], float V[6][6], float evals[6])
{
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) {
            V[i][j] = (i == j) ? 1.0f : 0.0f;
        }
    }

    for (int sweep = 0; sweep < 6; ++sweep) {
        float off = 0.0f;
        for (int p = 0; p < 5; ++p) {
            for (int q = p + 1; q < 6; ++q) {
                off += fabsf(A[p][q]);
            }
        }
        if (off < 1.0e-6f) break;

        for (int p = 0; p < 5; ++p) {
            for (int q = p + 1; q < 6; ++q) {
                float apq = A[p][q];
                if (fabsf(apq) < 1.0e-7f) continue;
                float app = A[p][p];
                float aqq = A[q][q];
                float tau = (aqq - app) / (2.0f * apq);
                float t = (tau >= 0.0f) ? (1.0f / (tau + sqrtf(1.0f + tau * tau)))
                                        : (-1.0f / (-tau + sqrtf(1.0f + tau * tau)));
                float c = 1.0f / sqrtf(1.0f + t * t);
                float s = t * c;

                A[p][p] = app - t * apq;
                A[q][q] = aqq + t * apq;
                A[p][q] = 0.0f;
                A[q][p] = 0.0f;

                for (int k = 0; k < 6; ++k) {
                    if (k != p && k != q) {
                        float akp = A[k][p];
                        float akq = A[k][q];
                        A[k][p] = A[p][k] = c * akp - s * akq;
                        A[k][q] = A[q][k] = s * akp + c * akq;
                    }
                    float vkp = V[k][p];
                    float vkq = V[k][q];
                    V[k][p] = c * vkp - s * vkq;
                    V[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }

    for (int i = 0; i < 6; ++i) {
        evals[i] = A[i][i] > 0.0f ? A[i][i] : 0.0f;
    }
}

void arm_ik_init_defaults(void)
{
    arm_ik_cfg.tcp_x_mm        = 75.69f; /* tool_grasp default from fk_calibration.json */
    arm_ik_cfg.linear_mm_s     = 80.0f;
    arm_ik_cfg.angular_deg_s   = 28.0f;
    arm_ik_cfg.max_joint_deg_s = 30.0f;
    arm_ik_cfg.tool_frame_rot  = 0U;
    ik_ready = false;
    arm_ik_status.initialized = 0U;
    arm_ik_status.clamped = 0U;
}

void arm_ik_fk_and_jacobian(const float motor_rad[ARM_AXES], float tcp_x_mm,
                            float tip_p[3], float tip_R[3][3],
                            float J_pos[3][ARM_AXES], float J_rot[3][ARM_AXES],
                            float joint_deg_out[ARM_AXES])
{
    float q_rad[ARM_AXES];
    float scale[ARM_AXES];
    for (unsigned i = 0; i < ARM_AXES; ++i) {
        scale[i] = CAL_DIR[i] / CAL_RATIO[i];
        float q_deg = CAL_JOINT_DEG[i] +
                      CAL_DIR[i] * ((motor_rad[i] / DEG_F) - CAL_MOTOR_DEG[i]) / CAL_RATIO[i];
        if (joint_deg_out) joint_deg_out[i] = q_deg;
        q_rad[i] = q_deg * DEG_F;
    }

    float pos[3] = { 0.0f, 0.0f, 0.0f };
    float basis[3][3] = {
        { 1.0f, 0.0f, 0.0f },
        { 0.0f, 1.0f, 0.0f },
        { 0.0f, 0.0f, 1.0f }
    };
    float joint_p[ARM_AXES][3];
    float joint_v[ARM_AXES][3];

    for (unsigned j = 0; j < ARM_AXES; ++j) {
        const float *off = LINK_XYZ_MM[j];
        for (int r = 0; r < 3; ++r) {
            pos[r] += basis[r][0] * off[0] + basis[r][1] * off[1] + basis[r][2] * off[2];
            joint_p[j][r] = pos[r];
        }
        const float *ax = JOINT_AXIS[j];
        for (int r = 0; r < 3; ++r) {
            float aw = basis[r][0] * ax[0] + basis[r][1] * ax[1] + basis[r][2] * ax[2];
            joint_v[j][r] = aw * scale[j];
        }
        float turn[3][3];
        mat3_rodrigues(ax, q_rad[j], turn);
        mat3_mul(basis, turn, basis);
    }

    for (int r = 0; r < 3; ++r) {
        tip_p[r] = pos[r] + basis[r][0] * tcp_x_mm;
    }
    mat3_mul(basis, TCP_ROT, tip_R);

    for (unsigned j = 0; j < ARM_AXES; ++j) {
        float dp[3] = {
            tip_p[0] - joint_p[j][0],
            tip_p[1] - joint_p[j][1],
            tip_p[2] - joint_p[j][2]
        };
        const float *v = joint_v[j];
        J_pos[0][j] = v[1] * dp[2] - v[2] * dp[1];
        J_pos[1][j] = v[2] * dp[0] - v[0] * dp[2];
        J_pos[2][j] = v[0] * dp[1] - v[1] * dp[0];
        J_rot[0][j] = v[0];
        J_rot[1][j] = v[1];
        J_rot[2][j] = v[2];
    }
}

static float wrap_model_angle(unsigned i, float deg)
{
    float mid = 0.5f * (JOINT_LIMIT_LO[i] + JOINT_LIMIT_HI[i]);
    float rad = deg * DEG_F;
    return mid + remainderf(rad - mid, TAU_F);
}

static void publish_ik_status(const float tip_p[3], const float jdeg[ARM_AXES],
                              float sigma_min, bool clamped)
{
    arm_ik_status.initialized = ik_ready ? 1U : 0U;
    arm_ik_status.clamped = clamped ? 1U : 0U;
    arm_ik_status.sigma_min = sigma_min;
    for (int i = 0; i < 3; ++i) {
        arm_ik_status.tip_xyz_mm[i] = tip_p[i];
        arm_ik_status.des_xyz_mm[i] = ik_p_des[i];
    }
    for (unsigned i = 0; i < ARM_AXES; ++i) {
        arm_ik_status.joint_deg[i] = jdeg[i];
        arm_ik_status.q_cmd[i] = ik_q_cmd[i];
        arm_ik_status.lower[i] = ik_lower[i];
        arm_ik_status.upper[i] = ik_upper[i];
    }
}

void arm_ik_reset(const float motor_rad[ARM_AXES])
{
    for (unsigned i = 0; i < ARM_AXES; ++i) {
        if (!isfinite(motor_rad[i])) return;
        ik_q_cmd[i] = motor_rad[i];
    }

    float J_pos[3][ARM_AXES], J_rot[3][ARM_AXES], jdeg[ARM_AXES];
    arm_ik_fk_and_jacobian(ik_q_cmd, arm_ik_cfg.tcp_x_mm,
                           ik_p_des, ik_R_des, J_pos, J_rot, jdeg);

    for (unsigned i = 0; i < ARM_AXES; ++i) {
        float lo = JOINT_LIMIT_LO[i];
        float hi = JOINT_LIMIT_HI[i];
        float q_mod = wrap_model_angle(i, jdeg[i]);
        if (i == 6U && (hi - lo) >= TAU_F - 1.0e-5f) {
            lo = q_mod - 0.5f * TAU_F;
            hi = q_mod + 0.5f * TAU_F;
        } else {
            if (q_mod < lo) lo = q_mod;
            if (q_mod > hi) hi = q_mod;
        }
        float scale = CAL_DIR[i] * CAL_RATIO[i];
        float a = (lo - q_mod) * scale;
        float b = (hi - q_mod) * scale;
        if (a > b) { float tmp = a; a = b; b = tmp; }
        float lo_m = ik_q_cmd[i] + (a < 0.0f ? a : 0.0f);
        float hi_m = ik_q_cmd[i] + (b > 0.0f ? b : 0.0f);
        float min_lim = -MOTOR_LIMITS[i] + 0.02f;
        float max_lim =  MOTOR_LIMITS[i] - 0.02f;
        if (lo_m < min_lim) lo_m = min_lim;
        if (hi_m > max_lim) hi_m = max_lim;
        if (lo_m > hi_m) lo_m = hi_m = ik_q_cmd[i];
        ik_lower[i] = lo_m;
        ik_upper[i] = hi_m;
    }

    ik_ready = true;
    publish_ik_status(ik_p_des, jdeg, 0.0f, false);
}

bool arm_ik_step(const float v_xyz_mm_s[3], const float w_rad_s[3], float dt_s,
                 const float actual_motor_rad[ARM_AXES], float goal_out[ARM_AXES])
{
    if (!ik_ready) return false;

    float dt = dt_s;
    if (dt < 0.005f) dt = 0.005f;
    if (dt > 0.080f) dt = 0.080f;

    float tcp_x = arm_ik_cfg.tcp_x_mm;
    float max_j_deg_s = arm_ik_cfg.max_joint_deg_s;
    if (max_j_deg_s < 5.0f) max_j_deg_s = 5.0f;
    if (max_j_deg_s > 90.0f) max_j_deg_s = 90.0f;
    bool tool_rot = (arm_ik_cfg.tool_frame_rot != 0U);

    float J_pos[3][ARM_AXES], J_rot[3][ARM_AXES], jdeg[ARM_AXES];
    float cur_p[3], cur_R[3][3];

    if (actual_motor_rad) {
        float max_lag = 10.0f * DEG_F;
        float peak = 0.0f;
        float diff[ARM_AXES];
        for (unsigned i = 0; i < ARM_AXES; ++i) {
            diff[i] = ik_q_cmd[i] - actual_motor_rad[i];
            float ad = fabsf(diff[i]);
            if (ad > peak) peak = ad;
        }
        if (peak > max_lag) {
            float ratio = max_lag / peak;
            for (unsigned i = 0; i < ARM_AXES; ++i) {
                ik_q_cmd[i] = actual_motor_rad[i] + diff[i] * ratio;
            }
            arm_ik_fk_and_jacobian(ik_q_cmd, tcp_x, ik_p_des, ik_R_des, J_pos, J_rot, jdeg);
        }
    }

    float v[3] = { v_xyz_mm_s[0], v_xyz_mm_s[1], v_xyz_mm_s[2] };
    float w[3] = { w_rad_s[0],    w_rad_s[1],    w_rad_s[2] };
    float v_norm = sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
    float w_norm = sqrtf(w[0]*w[0] + w[1]*w[1] + w[2]*w[2]);

    if (v_norm < 1.0e-5f && w_norm < 1.0e-5f) {
        arm_ik_fk_and_jacobian(ik_q_cmd, tcp_x, cur_p, cur_R, J_pos, J_rot, jdeg);
        memcpy(ik_p_des, cur_p, sizeof(cur_p));
        memcpy(ik_R_des, cur_R, sizeof(cur_R));
        for (unsigned i = 0; i < ARM_AXES; ++i) goal_out[i] = ik_q_cmd[i];
        publish_ik_status(cur_p, jdeg, arm_ik_status.sigma_min, false);
        return true;
    }

    float p_next[3] = {
        ik_p_des[0] + v[0] * dt,
        ik_p_des[1] + v[1] * dt,
        ik_p_des[2] + v[2] * dt
    };
    float R_next[3][3];
    if (w_norm > 1.0e-7f) {
        float wdt[3] = { w[0] * dt, w[1] * dt, w[2] * dt };
        float dR[3][3];
        rotvec_to_mat3(wdt, dR);
        if (tool_rot) mat3_mul(ik_R_des, dR, R_next);
        else          mat3_mul(dR, ik_R_des, R_next);
        mat3_orthonormalize(R_next);
    } else {
        memcpy(R_next, ik_R_des, sizeof(R_next));
    }

    arm_ik_fk_and_jacobian(ik_q_cmd, tcp_x, cur_p, cur_R, J_pos, J_rot, jdeg);
    float dp[3] = { p_next[0] - cur_p[0], p_next[1] - cur_p[1], p_next[2] - cur_p[2] };
    float dp_norm = sqrtf(dp[0]*dp[0] + dp[1]*dp[1] + dp[2]*dp[2]);
    if (dp_norm > 25.0f) {
        float s = 25.0f / dp_norm;
        for (int i = 0; i < 3; ++i) p_next[i] = cur_p[i] + dp[i] * s;
    }

    float R_rel[3][3], rv_leash[3];
    mat3_mul_bt(R_next, cur_R, R_rel);
    mat3_to_rotvec(R_rel, rv_leash);
    float rv_norm = sqrtf(rv_leash[0]*rv_leash[0] + rv_leash[1]*rv_leash[1] + rv_leash[2]*rv_leash[2]);
    float max_rot_leash = 15.0f * DEG_F;
    if (rv_norm > max_rot_leash) {
        float s = max_rot_leash / rv_norm;
        float rv_clamped[3] = { rv_leash[0]*s, rv_leash[1]*s, rv_leash[2]*s };
        float R_clamped[3][3];
        rotvec_to_mat3(rv_clamped, R_clamped);
        mat3_mul(R_clamped, cur_R, R_next);
    }
    memcpy(ik_p_des, p_next, sizeof(p_next));
    memcpy(ik_R_des, R_next, sizeof(R_next));

    const float pos_scale = 1.0f / 150.0f;
    const float max_dq = max_j_deg_s * DEG_F * dt;
    float q[ARM_AXES];
    float mid[ARM_AXES], span[ARM_AXES];
    for (unsigned i = 0; i < ARM_AXES; ++i) {
        q[i] = ik_q_cmd[i];
        mid[i] = 0.5f * (ik_lower[i] + ik_upper[i]);
        float sp = 0.5f * (ik_upper[i] - ik_lower[i]);
        span[i] = sp > 0.2f ? sp : 0.2f;
    }

    bool hit_limit = false;
    float last_sigma = 0.0f;

    for (int iter = 0; iter < 2; ++iter) {
        float tip_p[3], tip_R[3][3];
        arm_ik_fk_and_jacobian(q, tcp_x, tip_p, tip_R, J_pos, J_rot, jdeg);

        float e[6];
        e[0] = (ik_p_des[0] - tip_p[0]) * pos_scale;
        e[1] = (ik_p_des[1] - tip_p[1]) * pos_scale;
        e[2] = (ik_p_des[2] - tip_p[2]) * pos_scale;

        float R_err[3][3], rv_err[3];
        mat3_mul_bt(ik_R_des, tip_R, R_err);
        mat3_to_rotvec(R_err, rv_err);
        e[3] = rv_err[0];
        e[4] = rv_err[1];
        e[5] = rv_err[2];

        float J[6][ARM_AXES];
        for (unsigned j = 0; j < ARM_AXES; ++j) {
            J[0][j] = J_pos[0][j] * pos_scale;
            J[1][j] = J_pos[1][j] * pos_scale;
            J[2][j] = J_pos[2][j] * pos_scale;
            J[3][j] = J_rot[0][j];
            J[4][j] = J_rot[1][j];
            J[5][j] = J_rot[2][j];
        }

        bool blocked[ARM_AXES];
        for (unsigned j = 0; j < ARM_AXES; ++j) {
            float g = 0.0f;
            for (int r = 0; r < 6; ++r) g += J[r][j] * e[r];
            blocked[j] = ((q[j] <= ik_lower[j] + 1.0e-5f) && (g < 0.0f)) ||
                         ((q[j] >= ik_upper[j] - 1.0e-5f) && (g > 0.0f));
            if (blocked[j]) {
                for (int r = 0; r < 6; ++r) J[r][j] = 0.0f;
            }
        }

        float A[6][6];
        for (int r = 0; r < 6; ++r) {
            for (int c = r; c < 6; ++c) {
                float s = 0.0f;
                for (unsigned j = 0; j < ARM_AXES; ++j) s += J[r][j] * J[c][j];
                A[r][c] = A[c][r] = s;
            }
        }

        float V[6][6], evals[6];
        jacobi_sym6(A, V, evals);
        float min_ev = evals[0];
        for (int k = 1; k < 6; ++k) {
            if (evals[k] < min_ev) min_ev = evals[k];
        }
        float sigma_min = sqrtf(min_ev > 0.0f ? min_ev : 0.0f);
        last_sigma = sigma_min;

        const float lam_base = 0.04f;
        const float sigma_thresh = 0.10f;
        float lam2 = lam_base * lam_base;
        if (sigma_min < sigma_thresh) {
            float ratio = 1.0f - sigma_min / sigma_thresh;
            float extra = 0.22f * ratio;
            lam2 += extra * extra;
        }

        float inv_ev[6];
        for (int k = 0; k < 6; ++k) inv_ev[k] = 1.0f / (evals[k] + lam2);

        float vt_e[6];
        for (int k = 0; k < 6; ++k) {
            float s = 0.0f;
            for (int r = 0; r < 6; ++r) s += V[r][k] * (0.75f * e[r]);
            vt_e[k] = s * inv_ev[k];
        }
        float y_task[6];
        for (int r = 0; r < 6; ++r) {
            float s = 0.0f;
            for (int k = 0; k < 6; ++k) s += V[r][k] * vt_e[k];
            y_task[r] = s;
        }

        float dq_null_raw[ARM_AXES];
        for (unsigned j = 0; j < ARM_AXES; ++j) {
            dq_null_raw[j] = blocked[j] ? 0.0f : (-0.15f * dt * ((q[j] - mid[j]) / span[j]));
        }
        float j_nr[6];
        for (int r = 0; r < 6; ++r) {
            float s = 0.0f;
            for (unsigned j = 0; j < ARM_AXES; ++j) s += J[r][j] * dq_null_raw[j];
            j_nr[r] = s;
        }
        float vt_nr[6];
        for (int k = 0; k < 6; ++k) {
            float s = 0.0f;
            for (int r = 0; r < 6; ++r) s += V[r][k] * j_nr[r];
            vt_nr[k] = s * inv_ev[k];
        }
        float y_null[6];
        for (int r = 0; r < 6; ++r) {
            float s = 0.0f;
            for (int k = 0; k < 6; ++k) s += V[r][k] * vt_nr[k];
            y_null[r] = s;
        }

        float dq[ARM_AXES];
        float peak_dq = 0.0f;
        for (unsigned j = 0; j < ARM_AXES; ++j) {
            float s = 0.0f;
            for (int r = 0; r < 6; ++r) s += J[r][j] * (y_task[r] - y_null[r]);
            dq[j] = s + dq_null_raw[j];
            float ad = fabsf(dq[j]);
            if (ad > peak_dq) peak_dq = ad;
        }

        float sub_cap = 0.65f * max_dq;
        if (peak_dq > sub_cap && peak_dq > 1.0e-9f) {
            float sc = sub_cap / peak_dq;
            for (unsigned j = 0; j < ARM_AXES; ++j) dq[j] *= sc;
        }

        for (unsigned j = 0; j < ARM_AXES; ++j) {
            float qn = q[j] + dq[j];
            float qc = qn;
            if (qc < ik_lower[j]) qc = ik_lower[j];
            if (qc > ik_upper[j]) qc = ik_upper[j];
            if (fabsf(qn - qc) > 1.0e-6f) hit_limit = true;
            q[j] = qc;
        }
    }

    float peak_tot = 0.0f;
    for (unsigned j = 0; j < ARM_AXES; ++j) {
        float ad = fabsf(q[j] - ik_q_cmd[j]);
        if (ad > peak_tot) peak_tot = ad;
    }
    if (peak_tot > max_dq && peak_tot > 1.0e-9f) {
        float sc = max_dq / peak_tot;
        for (unsigned j = 0; j < ARM_AXES; ++j) {
            float qn = ik_q_cmd[j] + (q[j] - ik_q_cmd[j]) * sc;
            if (qn < ik_lower[j]) qn = ik_lower[j];
            if (qn > ik_upper[j]) qn = ik_upper[j];
            q[j] = qn;
        }
    }

    for (unsigned j = 0; j < ARM_AXES; ++j) {
        if (!isfinite(q[j])) return false;
        ik_q_cmd[j] = q[j];
        goal_out[j] = q[j];
    }

    float final_p[3], final_R[3][3];
    arm_ik_fk_and_jacobian(ik_q_cmd, tcp_x, final_p, final_R, J_pos, J_rot, jdeg);
    float ep[3] = { ik_p_des[0] - final_p[0], ik_p_des[1] - final_p[1], ik_p_des[2] - final_p[2] };
    float err_mm = sqrtf(ep[0]*ep[0] + ep[1]*ep[1] + ep[2]*ep[2]);
    float R_ef[3][3], rv_ef[3];
    mat3_mul_bt(ik_R_des, final_R, R_ef);
    mat3_to_rotvec(R_ef, rv_ef);
    float err_deg = sqrtf(rv_ef[0]*rv_ef[0] + rv_ef[1]*rv_ef[1] + rv_ef[2]*rv_ef[2]) / DEG_F;

    bool clamped = hit_limit || (err_mm > 15.0f) || (err_deg > 10.0f);
    if (clamped) {
        for (int i = 0; i < 3; ++i) ik_p_des[i] = 0.5f * ik_p_des[i] + 0.5f * final_p[i];
        float half_rv[3] = { 0.5f * rv_ef[0], 0.5f * rv_ef[1], 0.5f * rv_ef[2] };
        float R_half[3][3];
        rotvec_to_mat3(half_rv, R_half);
        mat3_mul(R_half, final_R, ik_R_des);
        mat3_orthonormalize(ik_R_des);
    }

    publish_ik_status(final_p, jdeg, last_sigma, clamped);
    return true;
}
