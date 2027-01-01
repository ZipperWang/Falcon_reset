#include "gimbal.h"

#include <string.h>
#ifdef MC02_GIMBAL_TRIAL
#include <math.h>
#endif

/*
 * CAN1 3-axis Damiao Gimbal Controller (Yaw 0x001, Pitch1 0x002, Pitch2 0x003)
 * Adapted from can1_pitch/gimbal_ram.c into a non-blocking staggered 125 Hz (8 ms)
 * controller synchronized to the 500 Hz (2 ms) main tick:
 *   tick % 4 == 0 -> Yaw   (0x001 / 0x101)
 *   tick % 4 == 1 -> Pitch1(0x002 / 0x102)
 *   tick % 4 == 2 -> Pitch2(0x003 / 0x103)
 *   tick % 4 == 3 -> DJI zero keepalive (0x200)
 */

#define GIMBAL_LOOP_HZ      125LL
#define DJI_TX_ID           0x200U
#define V_DES_ZERO          2048
#define TEMP_TIMEOUT_VAL    2000U   /* 100 ms motor hardware comm timeout */
#define MOTOR_MISS_MAX      6U      /* 48 ms missing feedback */
#define TEMP_TRIP_C         75U
#define POS_JUMP_TRIP       500     /* ~11 deg jump in 8 ms */
#define SOFT_POS_LO         1200
#define SOFT_POS_HI         64335

#ifdef MC02_GIMBAL_TRIAL
#define YAW_CENTER          27751
#define YAW_TRAVEL          1143
#define YAW_TRIP            1372
#define TRIAL_ACCEL         12000
static bool trial_ready;
#endif

typedef struct {
    uint32_t tx_id;
    uint32_t rx_id;
    int64_t  pmax_urad;
    int64_t  vmax_mrad_s;
    int64_t  tmax_unm;
    int32_t  kp_code_full;
    int32_t  kd_code_fixed;
    int32_t  ki_unm_per_cnt;
    int32_t  ff_ramp_up_unm;
    int32_t  ff_unwind_unm;
    int32_t  quant_guard_unm;
    int32_t  default_limit_unm;
    int32_t  hard_max_unm;
    int32_t  default_vel_cps;   /* manual RC max velocity */
    int32_t  default_acc_cps2;  /* manual RC max acceleration */
    int32_t  max_lead_counts;
    int32_t  vel_trip_codes;
    int32_t  track_trip_counts;
    int32_t  fb_soft_margin;
    int32_t  fb_hard_margin;
} GimbalSpec;

static const GimbalSpec GSPEC[GIMBAL_AXES] = {
    /* 0: Yaw (DM-J4310: PMAX=12.5, VMAX=30, TMAX=10, rated 3 Nm, hard cap 6 Nm) */
    {
        .tx_id = 0x001U, .rx_id = 0x101U,
        .pmax_urad = 12500000LL, .vmax_mrad_s = 30000LL, .tmax_unm = 10000000LL,
        .kp_code_full = 246,     /* 30.037 Nm/rad */
        .kd_code_fixed = 1229,   /* 1.5006 Nm*s/rad */
        .ki_unm_per_cnt = 61,    /* Ki = 20 Nm/(rad*s) @ 8ms */
        .ff_ramp_up_unm = 8000,
        .ff_unwind_unm = 16000,
        .quant_guard_unm = 30000,
        .default_limit_unm = 3000000,
        .hard_max_unm = 6000000,
        .default_vel_cps = 1144, /* ~25 deg/s */
        .default_acc_cps2 = 2060,/* ~45 deg/s^2 */
        .max_lead_counts = 185,  /* ~4.0 deg */
        .vel_trip_codes = 110,   /* ~1.6 rad/s (~92 deg/s) */
        .track_trip_counts = 600,
        .fb_soft_margin = 1000000,
        .fb_hard_margin = 2000000,
    },
    /* 1: Pitch1 (DM-J6216P: PMAX=12.566, VMAX=40, TMAX=70, rated 10 Nm) */
    {
        .tx_id = 0x002U, .rx_id = 0x102U,
        .pmax_urad = 12566000LL, .vmax_mrad_s = 40000LL, .tmax_unm = 70000000LL,
        .kp_code_full = 819,     /* 100.000 Nm/rad */
        .kd_code_fixed = 3685,   /* 4.4994 Nm*s/rad */
        .ki_unm_per_cnt = 184,   /* Ki = 60 Nm/(rad*s) @ 8ms */
        .ff_ramp_up_unm = 20000,
        .ff_unwind_unm = 40000,
        .quant_guard_unm = 85000,
        .default_limit_unm = 10000000,
        .hard_max_unm = 10000000,
        .default_vel_cps = 683,  /* ~15 deg/s */
        .default_acc_cps2 = 1366,/* ~30 deg/s^2 */
        .max_lead_counts = 136,  /* ~3.0 deg */
        .vel_trip_codes = 75,    /* ~1.46 rad/s (~84 deg/s) */
        .track_trip_counts = 550,
        .fb_soft_margin = 1500000,
        .fb_hard_margin = 3000000,
    },
    /* 2: Pitch2 (DM-J6216P: PMAX=12.566, VMAX=40, TMAX=70, rated 10 Nm, default 8 Nm) */
    {
        .tx_id = 0x003U, .rx_id = 0x103U,
        .pmax_urad = 12566000LL, .vmax_mrad_s = 40000LL, .tmax_unm = 70000000LL,
        .kp_code_full = 819,
        .kd_code_fixed = 3685,
        .ki_unm_per_cnt = 184,
        .ff_ramp_up_unm = 20000,
        .ff_unwind_unm = 40000,
        .quant_guard_unm = 85000,
        .default_limit_unm = 8000000,
        .hard_max_unm = 10000000,
        .default_vel_cps = 683,  /* ~15 deg/s */
        .default_acc_cps2 = 1366,/* ~30 deg/s^2 */
        .max_lead_counts = 136,
        .vel_trip_codes = 75,
        .track_trip_counts = 550,
        .fb_soft_margin = 1500000,
        .fb_hard_margin = 3000000,
    }
};

typedef struct {
    bool     valid;
    uint8_t  err;
    uint16_t pos;
    uint16_t vel;
    uint16_t trq;
    uint8_t  tmos;
    uint8_t  trot;
    uint32_t rx_count;
} DmFb;

typedef struct {
    int64_t  ref_q16;
    int64_t  vel_q16;
    int32_t  ff_unm;
    int32_t  kp_code;
    int32_t  kd_code;
    uint16_t prev_pos;
    uint32_t prev_rx_cnt;
    uint32_t miss_cnt;
    uint32_t fb_high_cnt;
} AxisRun;

/* Async register-transfer tracker (non-blocking across 2 ms ticks) */
typedef struct {
    bool     active;
    bool     got_reply;
    uint8_t  id;
    uint8_t  op;
    uint8_t  rid;
    uint32_t write_val;
    uint32_t reply_val;
    uint8_t  wait_ticks;
    uint8_t  retries;
} RegXfer;

volatile GimbalStatus gimbal;

static DmFb     dm_st[GIMBAL_AXES];
static int16_t  dji_rpm[4];
static bool     dji_seen;
static AxisRun  run[GIMBAL_AXES];
static RegXfer  rxfer;

static uint32_t precheck_ticks;
static uint32_t reg_axis_idx;
static uint32_t reg_step_idx;
static uint32_t to_written_mask;
static uint32_t enable_axis_idx;
static uint32_t enable_stage; /* 0=prime, 1=send_fc, 2=wait */
static uint32_t enable_retry;
static uint32_t disable_round;
static uint32_t disable_axis_idx;
static uint32_t restore_axis_idx;
static uint32_t restore_stage; /* 0=write, 1=readback */
static uint32_t reg_pm_bits[GIMBAL_AXES];
static uint32_t reg_mode_val[GIMBAL_AXES];
static uint32_t reg_pmax_bits[GIMBAL_AXES];
static uint32_t reg_vmax_bits[GIMBAL_AXES];
static uint32_t reg_tmax_bits[GIMBAL_AXES];

static inline int32_t iabs32(int32_t x) { return x < 0 ? -x : x; }
static inline int64_t iabs64(int64_t x) { return x < 0 ? -x : x; }

static bool f32_to_micro(uint32_t bits, int64_t *out_micro)
{
    uint32_t sign = bits >> 31;
    int32_t exp = (int32_t)((bits >> 23) & 0xFFU) - 127;
    uint32_t frac = bits & 0x7FFFFFU;
    if (exp == 128) return false;
    if (exp == -127 && frac == 0) { *out_micro = 0; return true; }
    if (exp > 20) return false;
    if (exp < -24) { *out_micro = 0; return true; }
    uint64_t mant = (exp == -127) ? (uint64_t)frac : ((1ULL << 23) | (uint64_t)frac);
    int32_t shift = exp - 23;
    uint64_t scaled = mant * 1000000ULL;
    uint64_t val = (shift >= 0) ? (scaled << shift) : (scaled >> (-shift));
    *out_micro = sign ? -(int64_t)val : (int64_t)val;
    return true;
}

static bool g_tx(uint32_t std_id, uint8_t dlc, uint32_t w2, uint32_t w3)
{
    uint32_t retries = 0;
    bool ok = can1_tx(std_id, dlc, w2, w3, &retries);
    gimbal.tx_retries += retries;
    if (!ok) gimbal.tx_fail_count++;
    return ok;
}

static void send_dji_zero(void)
{
    (void)g_tx(DJI_TX_ID, 8U, 0U, 0U);
}

static bool send_dm_mit(uint32_t ai, uint16_t p_des, uint16_t v_des,
                        uint16_t kp, uint16_t kd, uint16_t t_ff)
{
    uint8_t d0 = (uint8_t)(p_des >> 8);
    uint8_t d1 = (uint8_t)(p_des & 0xFFU);
    uint8_t d2 = (uint8_t)((v_des >> 4) & 0xFFU);
    uint8_t d3 = (uint8_t)(((v_des & 0x0FU) << 4) | ((kp >> 8) & 0x0FU));
    uint8_t d4 = (uint8_t)(kp & 0xFFU);
    uint8_t d5 = (uint8_t)((kd >> 4) & 0xFFU);
    uint8_t d6 = (uint8_t)(((kd & 0x0FU) << 4) | ((t_ff >> 8) & 0x0FU));
    uint8_t d7 = (uint8_t)(t_ff & 0xFFU);
    uint32_t w2 = (uint32_t)d0 | ((uint32_t)d1 << 8) | ((uint32_t)d2 << 16) | ((uint32_t)d3 << 24);
    uint32_t w3 = (uint32_t)d4 | ((uint32_t)d5 << 8) | ((uint32_t)d6 << 16) | ((uint32_t)d7 << 24);
    return g_tx(GSPEC[ai].tx_id, 8U, w2, w3);
}

static bool send_dm_special(uint32_t ai, uint8_t cmd_byte)
{
    uint32_t w2 = 0xFFFFFFFFU;
    uint32_t w3 = 0x00FFFFFFU | ((uint32_t)cmd_byte << 24);
    return g_tx(GSPEC[ai].tx_id, 8U, w2, w3);
}

static void send_dm_poll_status(uint32_t ai)
{
    uint8_t id = (uint8_t)(ai + 1U);
    uint32_t w2 = (uint32_t)id | (0xCCU << 16);
    (void)g_tx(0x7FFU, 4U, w2, 0U);
}

static void drain_can1_rx(void)
{
    Can1Frame f;
    for (unsigned k = 0; k < 64U; ++k) {
        if (!can1_rx_pop(&f)) break;
        if (f.dlc != 8U) continue;

        if (f.cid >= 0x101U && f.cid <= 0x103U) {
            uint32_t ai = f.cid - 0x101U;
            uint8_t id = (uint8_t)(ai + 1U);
            const uint8_t *b = f.data;
            if (rxfer.active && id == rxfer.id && b[0] == rxfer.id && b[1] == 0U &&
                b[2] == rxfer.op && b[3] == rxfer.rid) {
                rxfer.got_reply = true;
                uint32_t val;
                memcpy(&val, b + 4, 4);
                rxfer.reply_val = val;
                continue;
            }
            if (b[0] == id && b[1] == 0U && (b[2] == 0x33U || b[2] == 0x55U)) {
                continue;
            }
            if ((b[0] & 0x0FU) == id) {
                DmFb *s = &dm_st[ai];
                s->valid = true;
                s->err   = b[0] >> 4;
                s->pos   = (uint16_t)(((uint16_t)b[1] << 8) | b[2]);
                s->vel   = (uint16_t)(((uint16_t)b[3] << 4) | (b[4] >> 4));
                s->trq   = (uint16_t)(((uint16_t)(b[4] & 0x0FU) << 8) | b[5]);
                s->tmos  = b[6];
                s->trot  = b[7];
                s->rx_count++;
            }
        } else if (f.cid >= 0x201U && f.cid <= 0x204U) {
            dji_seen = true;
            dji_rpm[f.cid - 0x201U] = (int16_t)(((uint16_t)f.data[2] << 8) | f.data[3]);
        }
    }
}

static void publish_gimbal_status(void)
{
    uint32_t mask = 0U;
    for (uint32_t i = 0; i < GIMBAL_AXES; ++i) {
        if (dm_st[i].valid) mask |= (1U << i);
        gimbal.axis[i].rx_count = dm_st[i].rx_count;
        gimbal.axis[i].pos      = dm_st[i].pos;
        gimbal.axis[i].vel      = dm_st[i].vel;
        gimbal.axis[i].trq      = dm_st[i].trq;
        gimbal.axis[i].err      = dm_st[i].err;
        gimbal.axis[i].tmos     = dm_st[i].tmos;
        gimbal.axis[i].trot     = dm_st[i].trot;
        int64_t fb_unm = ((int64_t)(2 * (int32_t)dm_st[i].trq - 4095) * GSPEC[i].tmax_unm) / 4095LL;
        gimbal.axis[i].fb_torque_unm = (int32_t)fb_unm;
    }
    gimbal.online_mask = mask;
    int32_t max_rpm = 0;
    for (int i = 0; i < 4; ++i) {
        int32_t a = iabs32((int32_t)dji_rpm[i]);
        if (a > max_rpm) max_rpm = a;
    }
    gimbal.wheel_max_rpm = max_rpm;
    gimbal.can_ecr = can1_ecr();
    gimbal.can_psr = can1_psr();
}

static void enter_gimbal_shutdown(GimbalFault fault_code, uint32_t fault_axis, uint32_t detail)
{
    if (fault_code != GIMBAL_FAULT_NONE && gimbal.fault == GIMBAL_FAULT_NONE) {
        gimbal.fault = (uint32_t)fault_code;
        gimbal.fault_axis = fault_axis;
        gimbal.fault_phase = gimbal.phase;
        gimbal.fault_detail = detail;
    }
    rxfer.active = false;
    gimbal.disable_mask = 0U;
    disable_round = 0U;
    disable_axis_idx = 0U;
    gimbal.phase = GIMBAL_DISABLING;
}

/* Non-blocking async DM register transfer: returns 0=pending, 1=ok, -1=failed */
static int reg_xfer_step(uint32_t ai, uint8_t op, uint8_t rid, uint32_t write_val, uint32_t *out_val)
{
    uint8_t id = (uint8_t)(ai + 1U);
    if (!rxfer.active) {
        rxfer.active = true;
        rxfer.got_reply = false;
        rxfer.id = id;
        rxfer.op = op;
        rxfer.rid = rid;
        rxfer.write_val = write_val;
        rxfer.wait_ticks = 0U;
        rxfer.retries = 0U;

        uint32_t w2 = (uint32_t)id | (0U << 8) | ((uint32_t)op << 16) | ((uint32_t)rid << 24);
        uint8_t dlc = (op == 0x55U) ? 8U : 4U;
        uint32_t w3 = (op == 0x55U) ? write_val : 0U;
        (void)g_tx(0x7FFU, dlc, w2, w3);
        return 0;
    }

    if (rxfer.got_reply) {
        if (out_val) *out_val = rxfer.reply_val;
        rxfer.active = false;
        return 1;
    }

    rxfer.wait_ticks++;
    if (rxfer.wait_ticks >= 3U) { /* 6 ms wait per attempt */
        rxfer.retries++;
        if (rxfer.retries >= 6U) {
            rxfer.active = false;
            return -1;
        }
        rxfer.wait_ticks = 0U;
        rxfer.got_reply = false;
        uint32_t w2 = (uint32_t)id | (0U << 8) | ((uint32_t)op << 16) | ((uint32_t)rid << 24);
        uint8_t dlc = (op == 0x55U) ? 8U : 4U;
        uint32_t w3 = (op == 0x55U) ? write_val : 0U;
        (void)g_tx(0x7FFU, dlc, w2, w3);
    }
    return 0;
}

/* Exact integer MIT torque-clamped computation (verbatim from can1_pitch/gimbal_ram.c) */
static bool compute_axis_mit(uint32_t ai, int32_t ref_pos, int32_t pos, int32_t vel_code,
                             int32_t kp_code, int32_t kd_code,
                             int64_t active_limit_unm, int64_t hard_limit_unm,
                             int32_t *io_ff_unm, bool allow_integrate,
                             uint16_t *out_cmd_pos, uint16_t *out_ff_code,
                             int32_t *out_est_unm)
{
    const GimbalSpec *sp = &GSPEC[ai];
    int32_t err = ref_pos - pos;

    int64_t kp_step = ((int64_t)kp_code * 500LL * 2LL * sp->pmax_urad + (4095LL * 65535LL / 2LL))
                      / (4095LL * 65535LL);
    int64_t kd_step = ((int64_t)kd_code * 5LL * 2LL * sp->vmax_mrad_s * 1000LL + (4095LL * 4095LL / 2LL))
                      / (4095LL * 4095LL);
    int64_t kd_unm  = (int64_t)(V_DES_ZERO - vel_code) * kd_step;

    int64_t ff = *io_ff_unm;
    int64_t ff_cap = (active_limit_unm * 9LL) / 10LL;
    if (allow_integrate && (err > 2 || err < -2)) {
        int64_t dff = (int64_t)err * (int64_t)sp->ki_unm_per_cnt;
        bool unwinding = (ff > 0 && dff < 0) || (ff < 0 && dff > 0);
        int64_t max_step = unwinding ? (int64_t)sp->ff_unwind_unm : (int64_t)sp->ff_ramp_up_unm;
        if (dff > max_step) dff = max_step;
        if (dff < -max_step) dff = -max_step;

        int64_t pred = (int64_t)err * kp_step + kd_unm + ff;
        int64_t aw_lim = active_limit_unm - (int64_t)sp->quant_guard_unm;
        bool block_pos = (dff > 0) && (pred >= aw_lim || ff >= ff_cap);
        bool block_neg = (dff < 0) && (pred <= -aw_lim || ff <= -ff_cap);
        if (!block_pos && !block_neg) {
            ff += dff;
            if (ff > ff_cap) ff = ff_cap;
            if (ff < -ff_cap) ff = -ff_cap;
        } else {
            gimbal.clamped_count++;
        }
    } else if (!allow_integrate) {
        if (ff > ff_cap) ff = ff_cap;
        if (ff < -ff_cap) ff = -ff_cap;
    }
    *io_ff_unm = (int32_t)ff;

    int64_t ff_num = (ff + sp->tmax_unm) * 4095LL + sp->tmax_unm;
    int32_t ff_code = (int32_t)(ff_num / (2LL * sp->tmax_unm));
    if (ff_code < 0) ff_code = 0;
    if (ff_code > 4095) ff_code = 4095;
    int64_t ff_actual = ((int64_t)(2 * ff_code - 4095) * sp->tmax_unm) / 4095LL;
    int64_t safe_lim = active_limit_unm - (int64_t)sp->quant_guard_unm;
    if (safe_lim < 0) safe_lim = 0;

    while (ff_actual > safe_lim && ff_code > 2048) {
        ff_code--;
        ff_actual = ((int64_t)(2 * ff_code - 4095) * sp->tmax_unm) / 4095LL;
    }
    while (ff_actual < -safe_lim && ff_code < 2047) {
        ff_code++;
        ff_actual = ((int64_t)(2 * ff_code - 4095) * sp->tmax_unm) / 4095LL;
    }

    int32_t delta = err;
    if (kp_step > 0) {
        int64_t num_hi_a = safe_lim - ff_actual;
        int64_t num_lo_a = -safe_lim - ff_actual;
        int64_t hi_a = num_hi_a / kp_step;
        int64_t lo_a = num_lo_a / kp_step;
        if (num_hi_a < 0 && (num_hi_a % kp_step) != 0) hi_a--;
        if (num_lo_a > 0 && (num_lo_a % kp_step) != 0) lo_a++;

        int64_t other = kd_unm + ff_actual;
        int64_t num_hi_b = safe_lim - other;
        int64_t num_lo_b = -safe_lim - other;
        int64_t hi_b = num_hi_b / kp_step;
        int64_t lo_b = num_lo_b / kp_step;
        if (num_hi_b < 0 && (num_hi_b % kp_step) != 0) hi_b--;
        if (num_lo_b > 0 && (num_lo_b % kp_step) != 0) lo_b++;

        int64_t lo = lo_a > lo_b ? lo_a : lo_b;
        int64_t hi = hi_a < hi_b ? hi_a : hi_b;
        if (lo > hi) {
            delta = (int32_t)(-other / kp_step);
            gimbal.clamped_count++;
        } else {
            if (delta < lo) { delta = (int32_t)lo; gimbal.clamped_count++; }
            if (delta > hi) { delta = (int32_t)hi; gimbal.clamped_count++; }
        }
    } else {
        delta = 0;
    }

    int32_t cmd_pos = pos + delta;
    if (cmd_pos < 1000) cmd_pos = 1000;
    if (cmd_pos > 64535) cmd_pos = 64535;
    delta = cmd_pos - pos;

    int64_t est = (int64_t)delta * kp_step + kd_unm + ff_actual;
    *out_cmd_pos = (uint16_t)cmd_pos;
    *out_ff_code = (uint16_t)ff_code;
    *out_est_unm = (int32_t)est;

    return (est >= -hard_limit_unm && est <= hard_limit_unm);
}

void gimbal_init(void)
{
    memset((void *)&gimbal, 0, sizeof(gimbal));
    memset(dm_st, 0, sizeof(dm_st));
    memset(dji_rpm, 0, sizeof(dji_rpm));
    memset(run, 0, sizeof(run));
    rxfer = (RegXfer){0};
    dji_seen = false;

    gimbal.phase = GIMBAL_PRECHECK;
    gimbal.fault = GIMBAL_FAULT_NONE;
    gimbal.fault_axis = 0xFFU;
#ifdef MC02_GIMBAL_TRIAL
    trial_ready = false;
#endif
    for (uint32_t i = 0; i < GIMBAL_AXES; ++i) {
        gimbal.axis[i].torque_limit_unm = (uint32_t)GSPEC[i].default_limit_unm;
#ifdef MC02_GIMBAL_TRIAL
        gimbal.axis[i].max_vel_cps      = (uint32_t)GSPEC[i].default_vel_cps * 3U;
        gimbal.axis[i].max_acc_cps2     = TRIAL_ACCEL;
#else
        gimbal.axis[i].max_vel_cps      = (uint32_t)GSPEC[i].default_vel_cps;
        gimbal.axis[i].max_acc_cps2     = (uint32_t)GSPEC[i].default_acc_cps2;
#endif
    }

    precheck_ticks = 0U;
    reg_axis_idx = 0U;
    reg_step_idx = 0U;
    to_written_mask = 0U;
    enable_axis_idx = 0U;
    enable_stage = 0U;
    enable_retry = 0U;
    disable_round = 0U;
    disable_axis_idx = 0U;
    restore_axis_idx = 0U;
    restore_stage = 0U;
}

void gimbal_request_disable(void)
{
    if (gimbal.phase != GIMBAL_STOPPED && gimbal.phase != GIMBAL_OFFLINE &&
        gimbal.phase != GIMBAL_FAULT && gimbal.phase != GIMBAL_DISABLING &&
        gimbal.phase != GIMBAL_RESTORE_TO) {
        enter_gimbal_shutdown(GIMBAL_FAULT_NONE, 0xFFU, 0U);
    }
}

void gimbal_request_recover(void)
{
    if (gimbal.phase == GIMBAL_FAULT || gimbal.phase == GIMBAL_STOPPED ||
        gimbal.phase == GIMBAL_OFFLINE) {
        can1_reinit();
        gimbal_init();
    }
}

void gimbal_tick(uint32_t tick, RcMode mode)
{
    drain_can1_rx();
    uint32_t sub = tick & 3U;

    /* Terminal / idle states */
    if (gimbal.phase == GIMBAL_STOPPED || gimbal.phase == GIMBAL_OFFLINE ||
        gimbal.phase == GIMBAL_FAULT) {
        if (sub == 3U && dji_seen && can1_bus_ok()) {
            send_dji_zero();
        }
        publish_gimbal_status();
        return;
    }

    /* Power & bus health guard */
    if (!board_pc14_is_on()) {
        enter_gimbal_shutdown(GIMBAL_FAULT_POWER_OFF, 0xFFU, 0U);
        publish_gimbal_status();
        return;
    }
    if (!can1_bus_ok()) {
        enter_gimbal_shutdown(GIMBAL_FAULT_CAN_BUS, 0xFFU, can1_psr());
        publish_gimbal_status();
        return;
    }

#ifdef MC02_GIMBAL_TRIAL
    //启动时拒绝在制动区内自动接管
    if (gimbal.phase <= GIMBAL_ENABLE && dm_st[0].valid &&
        iabs32((int32_t)dm_st[0].pos - YAW_CENTER) > YAW_TRAVEL) {
        enter_gimbal_shutdown(GIMBAL_FAULT_YAW_RANGE, 0U, dm_st[0].pos);
        publish_gimbal_status();
        return;
    }
#endif

    /* ---- 1. PRECHECK ---- */
    if (gimbal.phase == GIMBAL_PRECHECK) {
        precheck_ticks++;
        if (sub == 3U && dji_seen) send_dji_zero();
        if (precheck_ticks >= 20U && sub < GIMBAL_AXES) {
            if (!dm_st[sub].valid) {
                send_dm_poll_status(sub);
            } else if (dm_st[sub].err == 1U && (precheck_ticks % 16U) == sub) {
                /* Motor still enabled from quick reset: cleanly disable before check */
                (void)send_dm_special(sub, 0xFDU);
            }
        }
        if (precheck_ticks >= 40U) {
            bool all_ok = true;
            for (uint32_t i = 0; i < GIMBAL_AXES; ++i) {
                if (!dm_st[i].valid || dm_st[i].rx_count < 3U || dm_st[i].err != 0U ||
                    dm_st[i].tmos >= TEMP_TRIP_C || dm_st[i].trot >= TEMP_TRIP_C ||
                    iabs32((int32_t)dm_st[i].vel - 2048) > 12) {
                    all_ok = false;
                    break;
                }
            }
            if (all_ok) {
                reg_axis_idx = 0U;
                reg_step_idx = 0U;
                rxfer.active = false;
                gimbal.phase = GIMBAL_REG_CHECK;
            } else if (precheck_ticks >= 1500U) {
                /* After 3.0 s (covers PC14 24V cold motor boot), classify offline vs partial fault */
                bool any_seen = dm_st[0].valid || dm_st[1].valid || dm_st[2].valid;
                if (!any_seen) {
                    gimbal.phase = GIMBAL_OFFLINE;
                } else {
                    uint32_t bad = 0U;
                    for (uint32_t i = 0; i < GIMBAL_AXES; ++i) {
                        if (!dm_st[i].valid || dm_st[i].rx_count < 3U) { bad = i; break; }
                        if (dm_st[i].err != 0U || dm_st[i].tmos >= TEMP_TRIP_C) { bad = i; break; }
                    }
                    GimbalFault fc = (!dm_st[bad].valid || dm_st[bad].rx_count < 3U)
                                     ? GIMBAL_FAULT_PRECHECK_NO_DM : GIMBAL_FAULT_PRECHECK_STATE;
                    enter_gimbal_shutdown(fc, bad, dm_st[bad].rx_count);
                }
            }
        }
        publish_gimbal_status();
        return;
    }

    /* ---- 2. REG_CHECK (non-blocking) ---- */
    if (gimbal.phase == GIMBAL_REG_CHECK) {
        static const uint8_t RIDS[6] = { 0x0AU, 0x15U, 0x16U, 0x17U, 0x09U, 0x50U };
        if (sub == 3U && dji_seen) send_dji_zero();
        uint32_t ai = reg_axis_idx;
        uint8_t rid = RIDS[reg_step_idx];
        uint32_t val = 0U;
        int rc_x = reg_xfer_step(ai, 0x33U, rid, 0U, &val);
        if (rc_x < 0) {
            enter_gimbal_shutdown(GIMBAL_FAULT_REG_READ, ai, rid);
        } else if (rc_x > 0) {
            switch (reg_step_idx) {
                case 0: reg_mode_val[ai] = val; break;
                case 1: reg_pmax_bits[ai] = val; break;
                case 2: reg_vmax_bits[ai] = val; break;
                case 3: reg_tmax_bits[ai] = val; break;
                case 4: gimbal.axis[ai].orig_timeout = val; gimbal.axis[ai].cur_timeout = val; break;
                case 5: reg_pm_bits[ai] = val; break;
                default: break;
            }
            reg_step_idx++;
            if (reg_step_idx >= 6U) {
                const GimbalSpec *sp = &GSPEC[ai];
                int64_t pmax_u = 0, vmax_u = 0, tmax_u = 0, pm_u = 0;
                int64_t fb_urad = (((int64_t)dm_st[ai].pos * 2LL - 65535LL) * sp->pmax_urad) / 65535LL;
                bool ok = (reg_mode_val[ai] == 1U) &&
                          f32_to_micro(reg_pmax_bits[ai], &pmax_u) && iabs64(pmax_u - sp->pmax_urad) <= 100000LL &&
                          f32_to_micro(reg_vmax_bits[ai], &vmax_u) && iabs64(vmax_u - sp->vmax_mrad_s * 1000LL) <= 500000LL &&
                          f32_to_micro(reg_tmax_bits[ai], &tmax_u) && iabs64(tmax_u - sp->tmax_unm) <= 500000LL &&
                          f32_to_micro(reg_pm_bits[ai], &pm_u) && iabs64(pm_u - fb_urad) <= 40000LL;
                if (!ok) {
                    enter_gimbal_shutdown(GIMBAL_FAULT_REG_MISMATCH, ai, reg_mode_val[ai]);
                    publish_gimbal_status();
                    return;
                }
                reg_step_idx = 0U;
                reg_axis_idx++;
                if (reg_axis_idx >= GIMBAL_AXES) {
                    reg_axis_idx = 0U;
                    reg_step_idx = 0U;
                    to_written_mask = 0U;
                    gimbal.phase = GIMBAL_SET_TO;
                }
            }
        }
        publish_gimbal_status();
        return;
    }

    /* ---- 3. SET_TO (write 0x09 = 2000 / 100 ms & verify) ---- */
    if (gimbal.phase == GIMBAL_SET_TO) {
        if (sub == 3U && dji_seen) send_dji_zero();
        uint32_t ai = reg_axis_idx;
        uint32_t val = 0U;
        if (reg_step_idx == 0U) {
            to_written_mask |= (1U << ai);
            int rc_x = reg_xfer_step(ai, 0x55U, 0x09U, TEMP_TIMEOUT_VAL, &val);
            if (rc_x < 0 || (rc_x > 0 && val != TEMP_TIMEOUT_VAL)) {
                enter_gimbal_shutdown(GIMBAL_FAULT_REG_WRITE_TO, ai, val);
            } else if (rc_x > 0) {
                reg_step_idx = 1U;
            }
        } else {
            int rc_x = reg_xfer_step(ai, 0x33U, 0x09U, 0U, &val);
            if (rc_x < 0 || (rc_x > 0 && val != TEMP_TIMEOUT_VAL)) {
                enter_gimbal_shutdown(GIMBAL_FAULT_REG_WRITE_TO, ai, val);
            } else if (rc_x > 0) {
                gimbal.axis[ai].cur_timeout = val;
                reg_step_idx = 0U;
                reg_axis_idx++;
                if (reg_axis_idx >= GIMBAL_AXES) {
                    enable_axis_idx = 0U;
                    enable_stage = 0U;
                    enable_retry = 0U;
                    gimbal.phase = GIMBAL_ENABLE;
                }
            }
        }
        publish_gimbal_status();
        return;
    }

    /* ---- 4. ENABLE (prime zero-torque MIT then 0xFC enable) ---- */
    if (gimbal.phase == GIMBAL_ENABLE) {
        if (sub == 3U && dji_seen) send_dji_zero();
        uint32_t ai = enable_axis_idx;
        /* Keep already-enabled axes fed with zero-torque hold while enabling next axis */
        for (uint32_t prev = 0; prev < ai; ++prev) {
            if (sub == prev) {
                (void)send_dm_mit(prev, dm_st[prev].pos, V_DES_ZERO, 0U,
                                  (uint16_t)GSPEC[prev].kd_code_fixed, 2048U);
            }
        }
        if (enable_stage == 0U) {
            if (!send_dm_mit(ai, dm_st[ai].pos, V_DES_ZERO, 0U, 0U, 2048U)) {
                enter_gimbal_shutdown(GIMBAL_FAULT_TX_FAIL, ai, 1U);
            } else {
                enable_stage = 1U;
            }
        } else if (enable_stage == 1U) {
            if (!send_dm_special(ai, 0xFCU)) {
                enter_gimbal_shutdown(GIMBAL_FAULT_TX_FAIL, ai, 2U);
            } else {
                enable_stage = 2U;
            }
        } else {
            if (dm_st[ai].err == 1U) {
                enable_axis_idx++;
                enable_stage = 0U;
                enable_retry = 0U;
                if (enable_axis_idx >= GIMBAL_AXES) {
                    for (uint32_t i = 0; i < GIMBAL_AXES; ++i) {
                        run[i] = (AxisRun){0};
                        run[i].ref_q16 = (int64_t)dm_st[i].pos << 16;
                        run[i].kd_code = GSPEC[i].kd_code_fixed;
                        run[i].prev_pos = dm_st[i].pos;
                        run[i].prev_rx_cnt = dm_st[i].rx_count;
                        gimbal.axis[i].ref_pos = dm_st[i].pos;
                    }
                    gimbal.phase = GIMBAL_HOLD;
                }
            } else if (++enable_retry >= 12U) {
                enter_gimbal_shutdown(GIMBAL_FAULT_ENABLE_FAIL, ai, dm_st[ai].err);
            } else {
                enable_stage = 1U;
            }
        }
        publish_gimbal_status();
        return;
    }

    /* ---- 5. ACTIVE HOLD / TELEOP (staggered 125 Hz per axis) ---- */
    if (gimbal.phase == GIMBAL_HOLD || gimbal.phase == GIMBAL_TELEOP) {
#ifdef MC02_GIMBAL_TRIAL
        if (iabs32((int32_t)dm_st[0].pos - YAW_CENTER) >= YAW_TRIP) {
            enter_gimbal_shutdown(GIMBAL_FAULT_YAW_RANGE, 0U, dm_st[0].pos);
            publish_gimbal_status();
            return;
        }
        //启动和失联后须在安全档回中
        if (!rc.online || tick - rc.last_tick > 25U || rc.s1 != RC_SWITCH_MID) {
            trial_ready = false;
        } else if (rc.s2 != RC_SWITCH_MID) {
            trial_ready = rc.s2 == RC_SWITCH_UP && iabs32(rc.ch[0]) <= RC_DEADZONE &&
                          iabs32(rc.ch[1]) <= RC_DEADZONE && iabs32(rc.ch[3]) <= RC_DEADZONE;
        }
#endif
        if (sub == 3U) {
            send_dji_zero();
            publish_gimbal_status();
            return;
        }

        uint32_t i = sub;
        const GimbalSpec *sp = &GSPEC[i];
        AxisRun *ar = &run[i];
        DmFb *st = &dm_st[i];

        if (st->rx_count == ar->prev_rx_cnt) {
            ar->miss_cnt++;
            if (ar->miss_cnt >= MOTOR_MISS_MAX) {
                enter_gimbal_shutdown(GIMBAL_FAULT_NO_REPLY, i, ar->miss_cnt);
                publish_gimbal_status();
                return;
            }
        } else {
            ar->miss_cnt = 0U;
            ar->prev_rx_cnt = st->rx_count;
        }

        if (st->err != 1U) {
            enter_gimbal_shutdown(GIMBAL_FAULT_MOTOR_ERR, i, st->err);
            publish_gimbal_status();
            return;
        }
        if (st->tmos >= TEMP_TRIP_C || st->trot >= TEMP_TRIP_C) {
            enter_gimbal_shutdown(GIMBAL_FAULT_OVERTEMP, i, ((uint32_t)st->tmos << 8) | st->trot);
            publish_gimbal_status();
            return;
        }

        int32_t pos = (int32_t)st->pos;
        int32_t vel_code = (int32_t)st->vel;
        int32_t trq_code = (int32_t)st->trq;

        if (iabs32(pos - (int32_t)ar->prev_pos) > POS_JUMP_TRIP) {
            enter_gimbal_shutdown(GIMBAL_FAULT_POS_JUMP, i, (uint32_t)iabs32(pos - (int32_t)ar->prev_pos));
            publish_gimbal_status();
            return;
        }
        ar->prev_pos = st->pos;

        if (iabs32(vel_code - 2048) > sp->vel_trip_codes) {
            enter_gimbal_shutdown(GIMBAL_FAULT_OVERSPEED, i, (uint32_t)vel_code);
            publish_gimbal_status();
            return;
        }

        int64_t lim_u = (int64_t)gimbal.axis[i].torque_limit_unm;
        if (lim_u <= 0 || lim_u > sp->hard_max_unm) lim_u = sp->hard_max_unm;

        int64_t fb_unm = ((int64_t)(2 * trq_code - 4095) * sp->tmax_unm) / 4095LL;
        if (iabs32((int32_t)fb_unm) > iabs32(gimbal.axis[i].peak_fb_unm)) {
            gimbal.axis[i].peak_fb_unm = (int32_t)fb_unm;
        }
        if (iabs64(fb_unm) >= lim_u + (int64_t)sp->fb_hard_margin) {
            enter_gimbal_shutdown(GIMBAL_FAULT_OVER_TORQUE, i, (uint32_t)trq_code);
            publish_gimbal_status();
            return;
        }
        if (iabs64(fb_unm) >= lim_u + (int64_t)sp->fb_soft_margin) {
            ar->fb_high_cnt++;
            if (ar->fb_high_cnt >= 4U) {
                enter_gimbal_shutdown(GIMBAL_FAULT_OVER_TORQUE, i, (uint32_t)trq_code);
                publish_gimbal_status();
                return;
            }
        } else {
            ar->fb_high_cnt = 0U;
        }

        /* Smoothly ramp Kp on initial takeover (0 -> full in 40 ms) */
        ar->kd_code = sp->kd_code_fixed;
        int32_t kp_step_ramp = (sp->kp_code_full / 5) + 1;
        if (ar->kp_code < sp->kp_code_full) {
            ar->kp_code += kp_step_ramp;
            if (ar->kp_code > sp->kp_code_full) ar->kp_code = sp->kp_code_full;
        }

        /* RC velocity command ONLY in RC_MODE_GIMBAL_CTRL (左中 + 右中) */
        bool ctrl_active = (mode == RC_MODE_GIMBAL_CTRL) && (rc.online != 0U);
#ifdef MC02_GIMBAL_TRIAL
        ctrl_active = ctrl_active && trial_ready && rc.s2 == RC_SWITCH_MID;
#endif
        float u_stick = 0.0f;
        if (ctrl_active) {
            if (i == 0U)      u_stick = -rc_shape_stick(rc.ch[0]); /* Yaw:    右杆左右 (反向) */
            else if (i == 1U) u_stick =  rc_shape_stick(rc.ch[3]); /* Pitch1: 左杆上下 (正向) */
            else              u_stick = -rc_shape_stick(rc.ch[1]); /* Pitch2: 右杆上下 (反向) */
        }

        int32_t vmax_cps = (int32_t)gimbal.axis[i].max_vel_cps;
        int32_t amax_cps2 = (int32_t)gimbal.axis[i].max_acc_cps2;
#ifdef MC02_GIMBAL_TRIAL
        if (vmax_cps <= 0 || vmax_cps > 3 * sp->default_vel_cps) vmax_cps = sp->default_vel_cps;
        if (amax_cps2 <= 0 || amax_cps2 > TRIAL_ACCEL) amax_cps2 = sp->default_acc_cps2;
#else
        if (vmax_cps <= 0 || vmax_cps > 2000) vmax_cps = sp->default_vel_cps;
        if (amax_cps2 <= 0 || amax_cps2 > 4000) amax_cps2 = sp->default_acc_cps2;
#endif

        int64_t v_des_q16 = (int64_t)(u_stick * (float)vmax_cps * (65536.0f / (float)GIMBAL_LOOP_HZ));
        int64_t dv_max_q16 = ((int64_t)amax_cps2 << 16) / (GIMBAL_LOOP_HZ * GIMBAL_LOOP_HZ);
        if (dv_max_q16 < 32) dv_max_q16 = 32;

        int64_t lo_q16 = (int64_t)SOFT_POS_LO << 16;
        int64_t hi_q16 = (int64_t)SOFT_POS_HI << 16;
#ifdef MC02_GIMBAL_TRIAL
        int64_t prev_ref_q16 = ar->ref_q16;
        if (i == 0U) {
            //按剩余行程提前制动并预留一个周期
            lo_q16 = (int64_t)(YAW_CENTER - YAW_TRAVEL) << 16;
            hi_q16 = (int64_t)(YAW_CENTER + YAW_TRAVEL) << 16;
            int64_t measured_q16 = (int64_t)pos << 16;
            int64_t room = v_des_q16 > 0 ? hi_q16 - ar->ref_q16 : ar->ref_q16 - lo_q16;
            int64_t measured_room = v_des_q16 > 0 ? hi_q16 - measured_q16 : measured_q16 - lo_q16;
            if (measured_room < room) room = measured_room;
            if (room < 0) room = 0;
            float step = (float)dv_max_q16;
            int64_t brake = (int64_t)sqrtf(step * (step + 2.0f * (float)room)) - dv_max_q16;
            if (brake < 0) brake = 0;
            if (v_des_q16 > brake) v_des_q16 = brake;
            if (v_des_q16 < -brake) v_des_q16 = -brake;
        }
#endif
        int64_t dv = v_des_q16 - ar->vel_q16;
        if (dv > dv_max_q16) dv = dv_max_q16;
        if (dv < -dv_max_q16) dv = -dv_max_q16;
        ar->vel_q16 += dv;
        if (v_des_q16 == 0 && iabs64(ar->vel_q16) < dv_max_q16) {
            ar->vel_q16 = 0;
        }
        ar->ref_q16 += ar->vel_q16;

        /* Soft range clamp (protects 16-bit PMAX boundaries) */
        if (ar->ref_q16 < lo_q16) { ar->ref_q16 = lo_q16; if (ar->vel_q16 < 0) ar->vel_q16 = 0; }
        if (ar->ref_q16 > hi_q16) { ar->ref_q16 = hi_q16; if (ar->vel_q16 > 0) ar->vel_q16 = 0; }

        /* Feedback-coupled lead cap (prevents reference windup against stops or heavy loads) */
        int64_t max_ref_q16 = (int64_t)(pos + sp->max_lead_counts) << 16;
        int64_t min_ref_q16 = (int64_t)(pos - sp->max_lead_counts) << 16;
        if (ar->ref_q16 > max_ref_q16) {
            ar->ref_q16 = max_ref_q16;
#ifdef MC02_GIMBAL_TRIAL
            //超前受限时只保留本周期实际推进的速度
            if (ar->vel_q16 > 0) ar->vel_q16 = max_ref_q16 > prev_ref_q16 ? max_ref_q16 - prev_ref_q16 : 0;
#else
            if (ar->vel_q16 > 0) ar->vel_q16 = 0;
#endif
        } else if (ar->ref_q16 < min_ref_q16) {
            ar->ref_q16 = min_ref_q16;
#ifdef MC02_GIMBAL_TRIAL
            if (ar->vel_q16 < 0) ar->vel_q16 = min_ref_q16 < prev_ref_q16 ? min_ref_q16 - prev_ref_q16 : 0;
#else
            if (ar->vel_q16 < 0) ar->vel_q16 = 0;
#endif
        }

#ifdef MC02_GIMBAL_TRIAL
        if (i == 0U && (ar->ref_q16 < lo_q16 || ar->ref_q16 > hi_q16)) {
            ar->ref_q16 = ar->ref_q16 < lo_q16 ? lo_q16 : hi_q16;
            ar->vel_q16 = 0;
        }
#endif
        int32_t ref_pos = (int32_t)((ar->ref_q16 + 32768LL) >> 16);
        gimbal.axis[i].ref_pos = (uint32_t)ref_pos;

        int32_t track_err = iabs32(ref_pos - pos);
        if (track_err > sp->track_trip_counts) {
            enter_gimbal_shutdown(GIMBAL_FAULT_TRACKING, i, (uint32_t)track_err);
            publish_gimbal_status();
            return;
        }

        uint16_t cmd_pos = (uint16_t)pos;
        uint16_t ff_code = 2048U;
        int32_t est_unm = 0;
        if (!compute_axis_mit(i, ref_pos, pos, vel_code, ar->kp_code, ar->kd_code,
                              lim_u, lim_u, &ar->ff_unm, true,
                              &cmd_pos, &ff_code, &est_unm)) {
            enter_gimbal_shutdown(GIMBAL_FAULT_OVER_TORQUE, i, (uint32_t)iabs32(est_unm));
            publish_gimbal_status();
            return;
        }

#ifdef MC02_GIMBAL_TRIAL
        if (i == 0U && iabs32((int32_t)cmd_pos - YAW_CENTER) >= YAW_TRIP) {
            enter_gimbal_shutdown(GIMBAL_FAULT_YAW_RANGE, 0U, cmd_pos);
            publish_gimbal_status();
            return;
        }
#endif
        gimbal.axis[i].cmd_pos = cmd_pos;
        gimbal.axis[i].kp_code = (uint32_t)ar->kp_code;
        gimbal.axis[i].ff_code = ff_code;
        gimbal.axis[i].ff_unm  = ar->ff_unm;
        gimbal.axis[i].est_torque_unm = est_unm;
        if (iabs32(est_unm) > iabs32(gimbal.axis[i].peak_est_unm)) {
            gimbal.axis[i].peak_est_unm = est_unm;
        }

        if (!send_dm_mit(i, cmd_pos, V_DES_ZERO, (uint16_t)ar->kp_code, (uint16_t)ar->kd_code, ff_code)) {
            enter_gimbal_shutdown(GIMBAL_FAULT_TX_FAIL, i, 3U);
            publish_gimbal_status();
            return;
        }

        gimbal.phase = ctrl_active ? GIMBAL_TELEOP : GIMBAL_HOLD;
        publish_gimbal_status();
        return;
    }

    /* ---- 6. DISABLING (non-blocking) ---- */
    if (gimbal.phase == GIMBAL_DISABLING) {
        if (sub == 3U && dji_seen) send_dji_zero();
        for (uint32_t i = 0; i < GIMBAL_AXES; ++i) {
            if (dm_st[i].valid && dm_st[i].err == 0U) {
                gimbal.disable_mask |= (1U << i);
            }
        }
        if (gimbal.disable_mask == 0x7U || disable_round >= 20U) {
            gimbal.timeout_restored_mask = 0U;
            restore_axis_idx = 0U;
            restore_stage = 0U;
            rxfer.active = false;
            gimbal.phase = GIMBAL_RESTORE_TO;
        } else {
            uint32_t ai = disable_axis_idx;
            if (!(gimbal.disable_mask & (1U << ai))) {
                (void)send_dm_special(ai, 0xFDU);
            }
            disable_axis_idx++;
            if (disable_axis_idx >= GIMBAL_AXES) {
                disable_axis_idx = 0U;
                disable_round++;
            }
        }
        publish_gimbal_status();
        return;
    }

    /* ---- 7. RESTORE_TO (restore 0x09 timeout non-blockingly) ---- */
    if (gimbal.phase == GIMBAL_RESTORE_TO) {
        if (sub == 3U && dji_seen) send_dji_zero();
        while (restore_axis_idx < GIMBAL_AXES && !(to_written_mask & (1U << restore_axis_idx))) {
            gimbal.timeout_restored_mask |= (1U << restore_axis_idx);
            restore_axis_idx++;
        }
        if (restore_axis_idx >= GIMBAL_AXES) {
            gimbal.phase = (gimbal.fault == GIMBAL_FAULT_NONE) ? GIMBAL_STOPPED : GIMBAL_FAULT;
        } else {
            uint32_t ai = restore_axis_idx;
            uint32_t orig_to = gimbal.axis[ai].orig_timeout;
            uint32_t val = 0U;
            if (restore_stage == 0U) {
                int rc_x = reg_xfer_step(ai, 0x55U, 0x09U, orig_to, &val);
                if (rc_x != 0) {
                    if (rc_x > 0 && val == orig_to) {
                        restore_stage = 1U;
                    } else {
                        restore_axis_idx++;
                        restore_stage = 0U;
                    }
                }
            } else {
                int rc_x = reg_xfer_step(ai, 0x33U, 0x09U, 0U, &val);
                if (rc_x != 0) {
                    if (rc_x > 0 && val == orig_to) {
                        gimbal.axis[ai].cur_timeout = val;
                        gimbal.timeout_restored_mask |= (1U << ai);
                    }
                    restore_axis_idx++;
                    restore_stage = 0U;
                }
            }
        }
        publish_gimbal_status();
    }
}
