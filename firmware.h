#ifndef MC02_MERGED_FIRMWARE_H
#define MC02_MERGED_FIRMWARE_H

#include <stdbool.h>
#include <stdint.h>

/* ---- System Clocks (STM32H723 VOS0, HSE = 24 MHz) ---- */
#define SYSCLK_MHZ          520U
#define HCLK_MHZ            260U
#define PCLK1_MHZ           130U
#define PERIOD_US           2000U   /* 500 Hz main tick */
#define LOOP_CYCLES         (PERIOD_US * SYSCLK_MHZ)

/* ---- Math ---- */
#define TAU_F               6.2831853071795864769f
#define DEG_F               (TAU_F / 360.0f)
#define TAU_D               6.2831853071795864769
#define DEG_D               (TAU_D / 360.0)

/* ---- Firmware Signature ---- */
#define FW_MAGIC            0x4D433532U /* "MC52" (520 MHz merged FW) */
#ifdef MC02_GIMBAL_TRIAL
#define FW_VERSION          0x00010002U
#else
#define FW_VERSION          0x00010001U
#endif

/* ---- Remote Control (DR16 DBUS 18B / SBUS 25B on UART5 PD2) ---- */
#define RC_SWITCH_UP        1U
#define RC_SWITCH_DOWN      2U
#define RC_SWITCH_MID       3U
#define RC_DEADZONE         36
#define RC_TIMEOUT_TICKS    125U    /* 250 ms at 500 Hz */
#define RC_POLARITY_TICKS   150U    /* 300 ms */

/*
 * Active remote control mode:
 *   s1 == UP  (左上): 机械臂控制
 *     - s2 == UP  (右上): 原位保持 (RC_MODE_ARM_HOLD)
 *     - s2 == MID (右中): 末端 6-DOF 组1: X/Y + Pitch/Yaw (RC_MODE_ARM_DOF1)
 *     - s2 == DOWN(右下): 末端 6-DOF 组2: Z/Y + Pitch/Roll (RC_MODE_ARM_DOF2)
 *   s1 == MID (左中): 云台控制
 *     - s2 == UP  (右上): 安全档，原位保持 (RC_MODE_GIMBAL_SAFE)
 *     - s2 == MID (右中): 控制云台 Yaw / Pitch1 / Pitch2 (RC_MODE_GIMBAL_CTRL)
 *     - s2 == DOWN(右下): 安全原位保持 (RC_MODE_GIMBAL_SAFE)
 *   s1 == DOWN(左下): 底盘控制
 *     - s2 == UP  (右上): 底盘安全档，零电流保持 (RC_MODE_CHASSIS_SAFE)
 *     - s2 == MID (右中): 底盘使能控制 (RC_MODE_CHASSIS_CTRL)
 *     - s2 == DOWN(右下): 底盘安全档，零电流保持 (RC_MODE_CHASSIS_SAFE)
 *   遥控离线:
 *     - 安全原位保持 (RC_MODE_SAFE_HOLD)
 */
typedef enum {
    RC_MODE_SAFE_HOLD    = 0,
    RC_MODE_ARM_HOLD     = 1,
    RC_MODE_ARM_DOF1     = 2,
    RC_MODE_ARM_DOF2     = 3,
    RC_MODE_GIMBAL_SAFE  = 4,
    RC_MODE_GIMBAL_CTRL  = 5,
    RC_MODE_CHASSIS_SAFE = 6,
    RC_MODE_CHASSIS_CTRL = 7
} RcMode;

typedef struct {
    uint32_t frames;
    uint32_t errors;
    uint32_t last_tick;
    int16_t  ch[5];       /* ch0=R-X, ch1=R-Y, ch2=L-X, ch3=L-Y, ch4=dial(unused) */
    uint8_t  s1;          /* Left switch:  1=UP, 3=MID, 2=DOWN, 0=offline */
    uint8_t  s2;          /* Right switch: 1=UP, 3=MID, 2=DOWN, 0=offline */
    uint8_t  online;
    uint8_t  rx_inv;
    uint8_t  last_len;
    uint8_t  proto;       /* 0=none, 1=DBUS(18B), 2=SBUS(25B) */
    uint16_t sbus[16];
    uint8_t  flags;
    uint8_t  s2_ch;
    uint8_t  s1_ch;
    uint8_t  sw_inv;
} RemoteControl;

/* ---- Global System Status (readable over Horco SWD) ---- */
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t sysclk_hz;
    uint32_t tick;            /* 500 Hz monotonic tick */
    uint32_t rc_mode;         /* RcMode */
    uint32_t reset_flags;
    uint32_t max_loop_cycles;
    uint32_t last_loop_cycles;
    uint32_t last_ik_cycles;
    uint32_t max_ik_cycles;
    uint32_t can1_ready;
    uint32_t can2_ready;
    uint32_t cmd_arm_recover;    /* SWD write 1 to recover locked arm */
    uint32_t cmd_gimbal_recover; /* SWD write 1 to recover locked gimbal */
    uint32_t cmd_arm_release;    /* SWD write 1 to disable arm to WAITING */
    uint32_t cmd_gimbal_release; /* SWD write 1 to disable gimbal to STOPPED */
} SysStatus;

/* ---- CAN2 (Arm) Hardware Interface ---- */
typedef enum {
    REPLY_OK = 0,
    REPLY_MISSING = 1,
    REPLY_ERROR = 2
} Can2Reply;

/* ---- CAN1 (Gimbal) Hardware Interface ---- */
typedef struct {
    uint32_t cid;
    uint8_t  dlc;
    uint8_t  data[8];
} Can1Frame;

extern volatile RemoteControl rc;
extern volatile SysStatus sys_status;

/* Board HAL primitives (implemented in board.c) */
uint32_t board_cycles(void);
void     board_kick_wdg(void);
bool     board_pc14_is_on(void);
void     board_rc_set_rxinv(uint8_t inv);

/* CAN1 Classic 1 Mbps primitives */
bool     can1_bus_ok(void);
uint32_t can1_ecr(void);
uint32_t can1_psr(void);
bool     can1_rx_pop(Can1Frame *out);
bool     can1_tx(uint32_t std_id, uint8_t dlc, uint32_t w2, uint32_t w3, uint32_t *retries_out);
void     can1_reinit(void);

/* CAN2 CAN FD 1M/5M primitives */
bool      can2_bus_ok(void);
void      can2_flush_rx(void);
Can2Reply can2_exchange(uint8_t id, uint32_t tx_id, uint8_t len, const uint8_t *data,
                        uint8_t reply[16], uint32_t timeout_us);
bool      can2_stop_axis(uint8_t id, uint8_t reply[12], bool *replied_out);
void      can2_reinit(void);

/* Shared stick shaping helper: deadzone + quadratic curve in [-1, +1] */
static inline float rc_shape_stick(int16_t raw)
{
    int32_t mag = raw < 0 ? -(int32_t)raw : (int32_t)raw;
    if (mag <= RC_DEADZONE) return 0.0f;
    float u = (float)(mag - RC_DEADZONE) / (float)(660 - RC_DEADZONE);
    if (u > 1.0f) u = 1.0f;
    float v = 0.35f * u + 0.65f * u * u;
    return raw > 0 ? v : -v;
}

#endif
