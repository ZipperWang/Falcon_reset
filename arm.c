#include "arm.h"

#include <math.h>
#include <string.h>

/*
 * CAN2 7-Axis Arm Controller (500 Hz, DM J1-J4 + HT J5-J7)
 * Merges proven mc02_home control/safety parameters with onboard 520 MHz 6-DOF CLIK IK.
 * Runs non-blockingly alongside CAN1 Gimbal: a CAN2 fault or offline arm NEVER blocks CAN1.
 */

#define ARM_DT                  (PERIOD_US * 1.0e-6f)
#define J7_TURN                 100000
#define J7_MARGIN               10000
#define DM_HOT_C                90U
#define TRACK_MOVE_RAD          (15.0f * DEG_F)
#define TRACK_HOLD_RAD          (10.0f * DEG_F)
#define TRACK_TICKS_LIMIT       150U
#define TELEOP_MAX_STEP_RAD     (90.0f * DEG_F)

typedef struct {
    float pmax, vmax, tmax;
    float limit, kp, kd, ki;
} ArmMotorCfg;

/* Proven motor ratings & tuned PID parameters from mc02_home/home.c */
static const ArmMotorCfg ACFG[ARM_AXES] = {
    { 12.5f,   30.f, 10.f,  6.0f,  80.f, 2.0f,  60.f }, /* J1: DM-J4310  (2:1 belt) */
    { 12.5f,   45.f, 54.f, 40.0f, 280.f, 5.0f, 240.f }, /* J2: DM-J8009P (direct)   */
    { 12.566f, 40.f, 70.f, 18.0f, 150.f, 3.5f, 120.f }, /* J3: DM-J6216P (direct)   */
    { 12.566f, 40.f, 70.f, 18.0f, 180.f, 4.2f, 150.f }, /* J4: DM-J6216P (direct)   */
    {  0.f,     0.f,  0.f,  6.0f,   0.f, 0.f,    0.f }, /* J5: HTDW-5036 (direct)   */
    {  0.f,     0.f,  0.f,  3.5f,   0.f, 0.f,    0.f }, /* J6: HTDW-4530 (1:1 belt) */
    {  0.f,     0.f,  0.f,  1.0f,   0.f, 0.f,    0.f }, /* J7: HTDW-3532 (direct)   */
};

static const uint8_t POLL_ORDER[ARM_AXES] = { 1, 2, 3, 4, 6, 7, 5 };
static const uint8_t CHECK_REGS[4]        = { 10, 21, 22, 23 };
static const uint8_t STOP_SEQ[3][ARM_AXES] = {
    { 1, 2, 3, 4, 6, 7, 5 },
    { 6, 5, 7, 4, 3, 2, 1 },
    { 7, 6, 5, 1, 2, 3, 4 }
};

volatile ArmController arm;

static int64_t  j7_base;
static uint8_t  ht_first_active[3];
static float    teleop_goal[ARM_AXES];
static float    teleop_vel[ARM_AXES];
static bool     ik_synced;
static uint32_t ik_subtick;
static bool     release_requested;
static uint32_t stop_pass;
static uint32_t stop_idx;
static bool recovery_clear_pending;

static int16_t signed_word(const uint8_t *b)
{
    return (int16_t)(b[0] | ((uint16_t)b[1] << 8));
}

static uint32_t dm_code(float value, float maximum, uint32_t full)
{
    float scaled = (value / maximum + 1.f) * (0.5f * (float)full);
    return (uint32_t)fminf((float)full, fmaxf(0.f, scaled + 0.5f));
}

static uint32_t dm_ucode(float value, float maximum, uint32_t full)
{
    float scaled = (value / maximum) * (float)full;
    return (uint32_t)fminf((float)full, fmaxf(0.f, scaled + 0.5f));
}

static void start_arm_disable(ArmFault cause, uint8_t axis_id, bool is_release)
{
    if (cause != ARM_FAULT_OK && arm.fault == ARM_FAULT_OK) {
        arm.fault = (uint32_t)cause;
        arm.fault_axis = axis_id;
        arm.fault_phase = arm.phase;
    }
    release_requested = is_release && (arm.fault == ARM_FAULT_OK);
    ik_synced = false;
    arm.ik_active = 0U;
    arm.stop_sent = 0U;
    arm.stop_replied = 0U;
    arm.stop_confirmed = 0U;
    stop_pass = 0U;
    stop_idx = 0U;
    arm.phase = ARM_DISABLING;
}

void arm_init(void)
{
    memset((void *)&arm, 0, sizeof(arm));
    memset(ht_first_active, 0, sizeof(ht_first_active));
    memset(teleop_goal, 0, sizeof(teleop_goal));
    memset(teleop_vel, 0, sizeof(teleop_vel));
    j7_base = 0;
    ik_synced = false;
    ik_subtick = 0U;
    release_requested = false;
    stop_pass = 0U;
    stop_idx = 0U;
    recovery_clear_pending = false;
#ifdef MC02_GIMBAL_TRIAL
    start_arm_disable(ARM_FAULT_OK, 0U, true);
#else
    arm.phase = ARM_RECOVER_STOP;
#endif
    arm.fault = ARM_FAULT_OK;
    arm_ik_init_defaults();
}

void arm_request_release(void)
{
    if (arm.phase != ARM_WAITING && arm.phase != ARM_LOCKED && arm.phase != ARM_DISABLING) {
        start_arm_disable(ARM_FAULT_OK, 0U, true);
    }
}

void arm_request_recover(void)
{
#ifndef MC02_GIMBAL_TRIAL
    if (arm.phase == ARM_LOCKED || arm.phase == ARM_WAITING) {
        can2_reinit();
        arm_init();
    }
#endif
}

static void step_arm_disabling(void)
{
    while (stop_pass < 3U) {
        uint8_t id = STOP_SEQ[stop_pass][stop_idx];
        uint32_t bit = 1U << (id - 1U);
        stop_idx++;
        if (stop_idx >= ARM_AXES) {
            stop_idx = 0U;
            stop_pass++;
        }
        if (arm.stop_confirmed & bit) {
            continue;
        }
        uint8_t reply[12] = {0};
        bool replied = false;
        arm.stop_sent |= bit;
        bool confirmed = can2_stop_axis(id, reply, &replied);
        if (replied) arm.stop_replied |= bit;
        if (confirmed) arm.stop_confirmed |= bit;
        /* One stop transaction per 2 ms tick keeps CAN1 Gimbal timing completely clean */
        return;
    }

    if (release_requested) {
        if (arm.stop_confirmed == ARM_DRIVEN_MASK) {
            can2_flush_rx();
            arm.phase = ARM_WAITING;
            arm.step = 0U;
            arm.stable = 0U;
            return;
        }
        arm.fault = ARM_FAULT_RELEASE_FAILED;
        arm.fault_axis = 0U;
        arm.fault_phase = ARM_DISABLING;
    }
    arm.phase = ARM_LOCKED;
}

static void step_arm_ik_and_smoother(RcMode mode)
{
    bool rc_arm_ctrl = (rc.online != 0U) &&
                       (mode == RC_MODE_ARM_DOF1 || mode == RC_MODE_ARM_DOF2);

    float vmax = fminf(90.0f, fmaxf(5.0f, arm_ik_cfg.max_joint_deg_s)) * DEG_F;
    float amax = fmaxf(3.0f * vmax, 60.0f * DEG_F);
    float dv_max = amax * ARM_DT;

    if (rc_arm_ctrl) {
        if (!ik_synced) {
            float cur_ref[ARM_AXES];
            for (unsigned i = 0; i < ARM_AXES; ++i) {
                cur_ref[i] = arm.axis[i].reference;
                teleop_goal[i] = cur_ref[i];
            }
            arm_ik_reset(cur_ref);
            ik_synced = true;
            ik_subtick = 0U;
        }

        /* Run onboard 6-DOF CLIK IK at 100 Hz (every 5 ticks = 10 ms) */
        if (ik_subtick == 0U) {
            float rx = rc_shape_stick(rc.ch[0]);
            float ry = rc_shape_stick(rc.ch[1]);
            float lx = rc_shape_stick(rc.ch[2]);
            float ly = rc_shape_stick(rc.ch[3]);

            float v_lin = fminf(200.0f, fmaxf(10.0f, arm_ik_cfg.linear_mm_s));
            float v_ang = fminf(90.0f, fmaxf(5.0f, arm_ik_cfg.angular_deg_s)) * DEG_F;
            float v_xyz[3] = { 0.0f, 0.0f, 0.0f };
            float w_rad[3] = { 0.0f, 0.0f, 0.0f };

            if (mode == RC_MODE_ARM_DOF1) {
                /* 左上 + 右中: 左杆前后(X)/左右(Y), 右杆俯仰(Pitch)/偏航(Yaw) */
                v_xyz[0] =  ly * v_lin;
                v_xyz[1] = -lx * v_lin;
                v_xyz[2] =  0.0f;
                w_rad[0] =  0.0f;
                w_rad[1] =  ry * v_ang;
                w_rad[2] = -rx * v_ang;
            } else {
                /* 左上 + 右下: 左杆升降(Z)/左右(Y), 右杆俯仰(Pitch)/滚转(Roll) */
                v_xyz[0] =  0.0f;
                v_xyz[1] = -lx * v_lin;
                v_xyz[2] =  ly * v_lin;
                w_rad[0] =  rx * v_ang;
                w_rad[1] =  ry * v_ang;
                w_rad[2] =  0.0f;
            }

            float actual_p[ARM_AXES];
            for (unsigned i = 0; i < ARM_AXES; ++i) actual_p[i] = arm.axis[i].p;

            float new_goal[ARM_AXES];
            uint32_t t0 = board_cycles();
            bool ok = arm_ik_step(v_xyz, w_rad, 0.010f, actual_p, new_goal);
            uint32_t ik_cyc = board_cycles() - t0;
            sys_status.last_ik_cycles = ik_cyc;
            if (ik_cyc > sys_status.max_ik_cycles) sys_status.max_ik_cycles = ik_cyc;

            if (ok) {
                bool valid = true;
                for (unsigned i = 0; i < ARM_AXES; ++i) {
                    float g = new_goal[i];
                    if (!isfinite(g) || fabsf(g - arm.axis[i].reference) > TELEOP_MAX_STEP_RAD) {
                        valid = false; break;
                    }
                    if (i < 4U) {
                        if (fabsf(g) >= ACFG[i].pmax - 0.01f) { valid = false; break; }
                    } else if (i < 6U) {
                        if (fabsf(g * (10000.f / TAU_F)) > 32767.f) { valid = false; break; }
                    } else {
                        float counts = g * ((float)J7_TURN / TAU_F);
                        if (!(counts >= -327680.f && counts <= 327670.f)) { valid = false; break; }
                        int64_t absolute = j7_base + lroundf(counts);
                        if (absolute < INT32_MIN + J7_MARGIN || absolute > INT32_MAX - J7_MARGIN) {
                            valid = false; break;
                        }
                    }
                }
                if (valid) {
                    for (unsigned i = 0; i < ARM_AXES; ++i) teleop_goal[i] = new_goal[i];
                }
            }
        }
        ik_subtick = (ik_subtick + 1U >= 5U) ? 0U : (ik_subtick + 1U);

        /* Smooth 500 Hz velocity/accel-limited tracking toward teleop_goal */
        for (unsigned i = 0; i < ARM_AXES; ++i) {
            volatile ArmAxis *a = &arm.axis[i];
            float v = teleop_vel[i];
            float err = teleop_goal[i] - a->reference;
            float aerr = fabsf(err);
            if (aerr <= 0.5f * amax * ARM_DT * ARM_DT && fabsf(v) <= dv_max) {
                a->reference = teleop_goal[i];
                teleop_vel[i] = 0.0f;
            } else {
                float v_brake = sqrtf(2.0f * amax * aerr);
                float v_lin_t = aerr / (4.0f * ARM_DT);
                float v_mag = fminf(vmax, fminf(v_brake, v_lin_t));
                float v_des = err >= 0.0f ? v_mag : -v_mag;
                float dv = fminf(dv_max, fmaxf(-dv_max, v_des - v));
                v += dv;
                float step_p = v * ARM_DT;
                if ((err > 0.0f && step_p > err) || (err < 0.0f && step_p < err)) {
                    step_p = err;
                    v = 0.0f;
                }
                teleop_vel[i] = v;
                a->reference += step_p;
            }
        }
        arm.ik_active = 1U;
        arm.phase = ARM_TELEOP;
    } else {
        /* Hold in place (原位保持): smoothly brake any residual velocity to zero */
        bool any_vel = false;
        for (unsigned i = 0; i < ARM_AXES; ++i) {
            volatile ArmAxis *a = &arm.axis[i];
            float v = teleop_vel[i];
            if (v > dv_max) v -= dv_max;
            else if (v < -dv_max) v += dv_max;
            else v = 0.0f;
            teleop_vel[i] = v;
            if (v != 0.0f) {
                any_vel = true;
                float next_ref = a->reference + v * ARM_DT;
                float lim = i < 4U ? (ACFG[i].pmax - 0.01f) : (32767.f * (TAU_F / 10000.f) - 0.005f);
                a->reference = fminf(lim, fmaxf(-lim, next_ref));
            }
            teleop_goal[i] = a->reference;
        }
        if (!any_vel) {
            ik_synced = false;
        }
        arm.ik_active = 0U;
        arm.phase = ARM_HOLD;
    }
}

void arm_tick(uint32_t tick, RcMode mode)
{
    (void)tick;
    ArmPhase phase = (ArmPhase)arm.phase;

    if (phase == ARM_LOCKED) return;
    if (phase == ARM_DISABLING) {
        step_arm_disabling();
        return;
    }
    if (!can2_bus_ok()) {
        start_arm_disable(ARM_FAULT_BUS, 0U, false);
        return;
    }

    if (phase == ARM_RECOVER_STOP) {
        uint8_t id = POLL_ORDER[arm.step];
        uint32_t bit = 1U << (id - 1U);
        volatile ArmAxis *a = &arm.axis[id - 1U];
        uint8_t reply[12] = {0};
        bool replied = false;
        arm.stop_sent |= bit;
        bool confirmed = can2_stop_axis(id, reply, &replied);
        if (!replied) {
            a->miss_total++;
            if (++a->missed >= ARM_MAX_MISSED_REPLIES) {
                start_arm_disable(ARM_FAULT_NO_RESPONSE, id, false);
            }
            return;
        }
        arm.stop_replied |= bit;
        a->mode = id <= 4U ? reply[0] >> 4 : reply[1];
        if (id <= 4U) {
            if ((reply[0] & 15U) != id || (a->mode != 0U && a->mode != 0x0DU)) {
                start_arm_disable(ARM_FAULT_BAD_STATUS, id, false);
                return;
            }
            if (reply[6] >= DM_HOT_C || reply[7] >= DM_HOT_C) {
                start_arm_disable(ARM_FAULT_TOO_HOT, id, false);
                return;
            }
            if (a->mode == 0x0DU) arm.timeout_seen_mask |= bit;
        } else if (!confirmed) {
            start_arm_disable(ARM_FAULT_BAD_STATUS, id, false);
            return;
        }
        if (confirmed) arm.stop_confirmed |= bit;
        a->missed = 0U;
        if (++arm.step == ARM_AXES) {
            arm.phase = ARM_RECOVER_CLEAR;
            arm.step = 0U;
        }
        return;
    }

    if (phase == ARM_RECOVER_CLEAR) {
        uint8_t id = (uint8_t)(arm.step + 1U);
        uint32_t bit = 1U << (id - 1U);
        volatile ArmAxis *a = &arm.axis[id - 1U];
        uint8_t data[8] = { id, 0, 0xCCU, 0, 0, 0, 0, 0 };
        uint8_t reply[16] = {0};
        bool clearing = recovery_clear_pending;
        if (clearing) {
            //每次恢复仅清除已确认的通信超时报警一次
            memset(data, 0xFF, 7);
            data[7] = 0xFBU;
            arm.timeout_clear_sent_mask |= bit;
            recovery_clear_pending = false;
        }
        Can2Reply res = can2_exchange(id, clearing ? id : 0x7FFU,
                                     clearing ? 8U : 4U, data, reply, 550U);
        if (res == REPLY_ERROR) {
            start_arm_disable(ARM_FAULT_BUS, id, false);
            return;
        }
        if (res == REPLY_MISSING) {
            a->miss_total++;
            if (++a->missed >= ARM_MAX_MISSED_REPLIES) {
                start_arm_disable(ARM_FAULT_NO_RESPONSE, id, false);
                return;
            }
            //清错回执丢失后由状态查询确认结果，不重复清错
            if (!clearing) return;
        } else {
            a->mode = reply[0] >> 4;
            if ((reply[0] & 15U) != id || (a->mode != 0U && a->mode != 0x0DU)) {
                start_arm_disable(ARM_FAULT_BAD_STATUS, id, false);
                return;
            }
            if (reply[6] >= DM_HOT_C || reply[7] >= DM_HOT_C) {
                start_arm_disable(ARM_FAULT_TOO_HOT, id, false);
                return;
            }
            a->missed = 0U;
            if (!clearing && a->mode == 0x0DU) {
                arm.timeout_seen_mask |= bit;
                recovery_clear_pending = true;
                return;
            }
        }
        if (++arm.step == 4U) {
            arm.phase = ARM_STILL;
            arm.step = 0U;
        }
        return;
    }

    if (phase == ARM_HOLD || phase == ARM_TELEOP) {
        step_arm_ik_and_smoother(mode);
        phase = (ArmPhase)arm.phase;
    }

    uint32_t step = arm.step;
    uint8_t reply[16];
    bool all_active = true;
    bool all_replied = true;
    bool all_dm_enabled = true;
    bool active = (phase == ARM_SUPPORT || phase == ARM_HOLD || phase == ARM_TELEOP);

    /* Register check / 0x09 timeout write / 0x50+0x51 capture: 1 axis per tick */
    if (phase == ARM_CHECK || phase == ARM_TIMEOUT_WRITE || phase == ARM_CAPTURE) {
        uint8_t id = (uint8_t)(1U + (step % 4U));
        volatile ArmAxis *a = &arm.axis[id - 1U];
        const ArmMotorCfg *c = &ACFG[id - 1U];
        uint8_t reg = 9U;
        if (phase == ARM_CHECK) reg = CHECK_REGS[step / 4U];
        if (phase == ARM_CAPTURE) reg = (step < 4U) ? 0x50U : 0x51U;

        uint8_t data[8] = { id, 0, 0x33, reg, 0, 0, 0, 0 };
        bool write = (phase == ARM_TIMEOUT_WRITE && step < 4U);
        if (write) {
            data[2] = 0x55U;
            data[4] = (uint8_t)(ARM_DM_TIMEOUT & 0xFFU);
            data[5] = (uint8_t)(ARM_DM_TIMEOUT >> 8);
        }
        Can2Reply res = can2_exchange(id, 0x7FFU, write ? 8U : 4U, data, reply, 1500U);
        if (res == REPLY_MISSING) {
            a->miss_total++;
            if (++a->missed >= ARM_MAX_MISSED_REPLIES) {
                start_arm_disable(ARM_FAULT_NO_RESPONSE, id, false);
            }
            return;
        }
        if (res == REPLY_ERROR) {
            start_arm_disable(ARM_FAULT_BUS, id, false);
            return;
        }
        uint32_t raw;
        float f;
        memcpy(&raw, reply + 4, 4);
        memcpy(&f, reply + 4, 4);
        bool valid = (reply[0] == id && reply[1] == 0 && reply[2] == data[2] && reply[3] == reg);
        switch (reg) {
            case 9:    valid &= (raw == ARM_DM_TIMEOUT); a->timeout = raw; break;
            case 10:   valid &= (raw == 1U); break;
            case 21:   valid &= isfinite(f) && fabsf(f - c->pmax) < 0.1f; break;
            case 22:   valid &= isfinite(f) && fabsf(f - c->vmax) < 0.1f; break;
            case 23:   valid &= isfinite(f) && fabsf(f - c->tmax) < 0.1f; break;
            case 0x50: valid &= isfinite(f) && fabsf(f) < c->pmax; a->pm = f; break;
            case 0x51: valid &= isfinite(f) && fabsf(f) < 4.0f * TAU_F; a->xout = f; break;
            default:   valid = false; break;
        }
        if (!valid) {
            start_arm_disable(ARM_FAULT_BAD_REGISTER, id, false);
            return;
        }
        a->missed = 0U;
        arm.step++;
        if ((phase == ARM_CHECK && arm.step == 16U) ||
            (phase == ARM_TIMEOUT_WRITE && arm.step == 8U) ||
            (phase == ARM_CAPTURE && arm.step == 8U)) {
            arm.step = 0U;
            if (phase == ARM_CHECK)              arm.phase = ARM_TIMEOUT_WRITE;
            else if (phase == ARM_TIMEOUT_WRITE) arm.phase = ARM_CAPTURE;
            else                                 arm.phase = ARM_PRIME;
        }
        return;
    }

    float active_vmax = fminf(90.0f, fmaxf(5.0f, arm_ik_cfg.max_joint_deg_s)) * DEG_F;
    uint16_t ht_speed = (uint16_t)fminf(2000.f, fmaxf(150.f, ceilf(active_vmax * 1.35f * (4000.f / TAU_F))));
    int32_t j7_traj_speed = (int32_t)fminf(50000.f, fmaxf(3750.f, ceilf(active_vmax * 1.35f * (J7_TURN / TAU_F))));

    /* Use shorter timeout during initial STILL probe so offline CAN2 never overruns 2 ms loop */
    uint32_t rx_timeout_us = (phase == ARM_STILL || phase == ARM_WAITING) ? 230U : 550U;

    for (unsigned k = 0; k < ARM_AXES; ++k) {
        uint8_t id = POLL_ORDER[k];
        volatile ArmAxis *a = &arm.axis[id - 1U];
        const ArmMotorCfg *c = &ACFG[id - 1U];
        float vref = (phase == ARM_TELEOP || phase == ARM_HOLD) ? teleop_vel[id - 1U] : 0.0f;

        uint8_t data[16] = {0};
        uint32_t tx_id = id;
        uint8_t len = 8U;

        if (id <= 4U) {
            if (phase == ARM_STILL || phase == ARM_WAITING) {
                tx_id = 0x7FFU;
                data[0] = id;
                data[2] = 0xCCU;
            } else if (phase == ARM_PRIME) {
                //使能前清零增益和前馈，位置采用当前反馈
                if (!isfinite(a->p) || fabsf(a->p) >= c->pmax - 0.01f) {
                    start_arm_disable(ARM_FAULT_WRONG_TURN, id, false);
                    return;
                }
                uint32_t p = dm_code(a->p, c->pmax, 65535U);
                data[0] = (uint8_t)(p >> 8);
                data[1] = (uint8_t)p;
                data[2] = 0x80U;
                data[6] = 0x08U;
            } else if (phase == ARM_ENABLE && a->mode != 1U) {
                memset(data, 0xFF, 7);
                data[7] = 0xFCU;
            } else {
                float error = a->reference - a->p;
                if (!isfinite(error) || fabsf(a->reference) >= c->pmax) {
                    start_arm_disable(ARM_FAULT_WRONG_TURN, id, false);
                    return;
                }
                float ff_cap = 0.85f * c->limit;
                if (!a->missed) {
                    float est = a->bias + c->kp * error + c->kd * (vref - a->v);
                    if (fabsf(est) < c->limit || error * a->bias < 0.0f) {
                        a->bias += c->ki * error * ARM_DT;
                    }
                }
                a->bias = fminf(ff_cap, fmaxf(-ff_cap, a->bias));
                float pd_room = fmaxf(0.0f, c->limit - fabsf(a->bias));
                float gain = fabsf(error) > 1.0e-4f ? fminf(c->kp, pd_room / fabsf(error)) : c->kp;
                float v_cmd = fminf(c->vmax, fmaxf(-c->vmax, vref));
                uint32_t p  = dm_code(a->reference, c->pmax, 65535U);
                uint32_t v  = dm_code(v_cmd, c->vmax, 4095U);
                uint32_t kp = dm_ucode(gain, 500.f, 4095U);
                uint32_t kd = dm_ucode(c->kd, 5.f, 4095U);
                uint32_t ff = dm_code(a->bias, c->tmax, 4095U);
                data[0] = (uint8_t)(p >> 8);
                data[1] = (uint8_t)p;
                data[2] = (uint8_t)(v >> 4);
                data[3] = (uint8_t)((v << 4) | (kp >> 8));
                data[4] = (uint8_t)kp;
                data[5] = (uint8_t)(kd >> 4);
                data[6] = (uint8_t)((kd << 4) | (ff >> 8));
                data[7] = (uint8_t)ff;
            }
        } else if (id == 7U) {
            tx_id = 0x28007U;
            data[1] = 0x0BU;
            len = 2U;
            if (active) {
                float counts = a->reference * ((float)J7_TURN / TAU_F);
                if (!(counts >= -327680.f && counts <= 327670.f)) {
                    start_arm_disable(ARM_FAULT_WRONG_TURN, id, false);
                    return;
                }
                int64_t absolute = j7_base + lroundf(counts);
                if (absolute < INT32_MIN || absolute > INT32_MAX) {
                    start_arm_disable(ARM_FAULT_WRONG_TURN, id, false);
                    return;
                }
                int32_t fields[3] = {
                    (int32_t)absolute, j7_traj_speed, (int32_t)lroundf(c->limit * 1000.f)
                };
                data[0] = 0x1FU;
                memcpy(data + 2, fields, sizeof(fields));
                len = 16U;
            }
        } else {
            tx_id = 0x18000U | id;
            data[1] = 0x0BU;
            len = 2U;
            if (active) {
                float counts = a->reference * (10000.f / TAU_F);
                if (!(counts >= -32768.f && counts <= 32767.f)) {
                    start_arm_disable(ARM_FAULT_WRONG_TURN, id, false);
                    return;
                }
                uint16_t p = (uint16_t)(int16_t)lroundf(counts);
                uint16_t tq_limit = (uint16_t)lroundf(c->limit * 100.f);
                data[0] = 0x1FU;
                data[2] = (uint8_t)p;
                data[3] = (uint8_t)(p >> 8);
                data[4] = (uint8_t)ht_speed;
                data[5] = (uint8_t)(ht_speed >> 8);
                data[6] = (uint8_t)tq_limit;
                data[7] = (uint8_t)(tq_limit >> 8);
                len = 8U;
            }
        }

        Can2Reply res = can2_exchange(id, tx_id, len, data, reply, rx_timeout_us);
        if (res == REPLY_MISSING) {
            a->miss_total++;
            if (++a->missed >= ARM_MAX_MISSED_REPLIES) {
                start_arm_disable(ARM_FAULT_NO_RESPONSE, id, false);
                return;
            }
            if (phase == ARM_SUPPORT && id > 4U && !ht_first_active[id - 5U] && step >= ARM_MODE_WAIT_TICKS) {
                start_arm_disable(ARM_FAULT_MODE_TIMEOUT, id, false);
                return;
            }
            all_replied = false;
            all_active = false;
            if (id <= 4U) all_dm_enabled = false;
            continue;
        }
        if (res == REPLY_ERROR) {
            start_arm_disable(ARM_FAULT_BUS, id, false);
            return;
        }

        if (id <= 4U) {
            a->mode = reply[0] >> 4;
            if ((reply[0] & 15U) != id || a->mode >= 8U || (active && a->mode != 1U) ||
                ((phase == ARM_STILL || phase == ARM_PRIME) && a->mode != 0U)) {
                start_arm_disable(ARM_FAULT_BAD_STATUS, id, false);
                return;
            }
            if (a->mode != 1U) all_dm_enabled = false;
            if (reply[6] >= DM_HOT_C || reply[7] >= DM_HOT_C) {
                start_arm_disable(ARM_FAULT_TOO_HOT, id, false);
                return;
            }
            int pos = ((int)reply[1] << 8) | reply[2];
            int vel = ((int)reply[3] << 4) | (reply[4] >> 4);
            int tq  = (((int)reply[4] & 15) << 8) | reply[5];
            a->p      = ((float)pos * (2.f / 65535.f) - 1.f) * c->pmax;
            a->v      = ((float)vel * (2.f / 4095.f) - 1.f) * c->vmax;
            a->torque = ((float)tq  * (2.f / 4095.f) - 1.f) * c->tmax;
        } else {
            uint8_t ht = (uint8_t)(id - 5U);
            a->mode = reply[1];
            if (reply[0] != 0x0BU || reply[2] != 0U ||
                ((phase == ARM_STILL || phase == ARM_PRIME) && a->mode != 1U)) {
                start_arm_disable(ARM_FAULT_BAD_STATUS, id, false);
                return;
            }
            if (phase == ARM_SUPPORT && !ht_first_active[ht]) {
                if (a->mode == 0x1FU) {
                    ht_first_active[ht] = 1U;
                } else if (a->mode == 1U || a->mode == 6U) {
                    if (step >= ARM_MODE_WAIT_TICKS) {
                        start_arm_disable(ARM_FAULT_MODE_TIMEOUT, id, false);
                        return;
                    }
                    all_active = false;
                } else {
                    start_arm_disable(ARM_FAULT_BAD_STATUS, id, false);
                    return;
                }
            } else if (active && a->mode != 0x1FU) {
                start_arm_disable(ARM_FAULT_BAD_STATUS, id, false);
                return;
            }
            if (id == 7U) {
                int32_t fields[3];
                memcpy(fields, reply + 3, sizeof(fields));
                if ((phase == ARM_STILL && step == 0U) || phase == ARM_WAITING) {
                    int64_t raw = fields[0];
                    j7_base = ((raw + (raw < 0 ? -J7_TURN / 2 : J7_TURN / 2)) / J7_TURN) * J7_TURN;
                }
                a->p      = (float)(fields[0] - j7_base) * (TAU_F / (float)J7_TURN);
                a->v      = (float)fields[1] * (TAU_F / (float)J7_TURN);
                a->torque = (float)fields[2] * 0.001f;
            } else {
                a->p      = (float)signed_word(reply + 3) * (TAU_F / 10000.f);
                a->v      = (float)signed_word(reply + 5) * (TAU_F / 4000.f);
                a->torque = (float)signed_word(reply + 7) * 0.01f;
            }
        }
        a->missed = 0U;

        if (phase == ARM_WAITING) continue;
        if (phase == ARM_STILL || phase == ARM_PRIME) {
            if (!isfinite(a->v) || fabsf(a->v) > 0.10f) {
                start_arm_disable(ARM_FAULT_BAD_STATUS, id, false);
                return;
            }
            arm.stop_confirmed |= 1U << (id - 1U);
            if (id <= 4U && (arm.timeout_seen_mask & (1U << (id - 1U)))) {
                arm.timeout_cleared_mask |= 1U << (id - 1U);
            }
        }
        if (phase == ARM_PRIME) {
            a->reference = a->p;
            a->bias = 0.0f;
            a->track_ticks = 0U;
            teleop_goal[id - 1U] = a->p;
            teleop_vel[id - 1U] = 0.0f;
            if (!isfinite(a->p) || (id <= 4U && fabsf(a->p) >= c->pmax - 0.01f)) {
                start_arm_disable(ARM_FAULT_WRONG_TURN, id, false);
                return;
            }
        }
        if (active && !(phase == ARM_SUPPORT && id > 4U && !ht_first_active[id - 5U])) {
            float lag = fabsf(a->p - a->reference);
            float track_lim = (phase == ARM_HOLD) ? TRACK_HOLD_RAD : TRACK_MOVE_RAD;
            if (lag > track_lim) {
                if (++a->track_ticks >= TRACK_TICKS_LIMIT) {
                    start_arm_disable(ARM_FAULT_TRACKING, id, false);
                    return;
                }
            } else if (a->track_ticks >= 2U) {
                a->track_ticks -= 2U;
            } else {
                a->track_ticks = 0U;
            }
        }
    }

    if (phase == ARM_HOLD || phase == ARM_TELEOP || phase == ARM_WAITING) return;

    arm.step++;
    if (phase == ARM_STILL) {
        if (!all_replied) {
            arm.step = 0U;
        } else if (arm.step >= 10U) {
            arm.phase = ARM_CHECK;
            arm.step = 0U;
        }
    } else if (phase == ARM_PRIME && all_replied) {
        arm.stop_sent = arm.stop_replied = arm.stop_confirmed = 0U;
        arm.phase = ARM_ENABLE;
        arm.step = 0U;
    } else if (phase == ARM_ENABLE) {
        if (all_dm_enabled) {
            arm.phase = ARM_SUPPORT;
            arm.step = 0U;
            arm.stable = 0U;
        } else if (arm.step >= ARM_MODE_WAIT_TICKS) {
            start_arm_disable(ARM_FAULT_MODE_TIMEOUT, 0U, false);
        }
    } else if (phase == ARM_SUPPORT) {
        arm.stable = all_active ? (arm.stable + 1U) : 0U;
        if (arm.stable >= 50U) {
            arm.stable = 125U;
            arm.phase = ARM_HOLD;
            arm.step = 0U;
            /* Pre-initialize IK status at takeover pose for immediate telemetry */
            float init_p[ARM_AXES];
            for (unsigned i = 0; i < ARM_AXES; ++i) init_p[i] = arm.axis[i].reference;
            arm_ik_reset(init_p);
            ik_synced = false;
        }
    }
}
