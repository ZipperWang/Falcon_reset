#ifndef MC02_MERGED_GIMBAL_H
#define MC02_MERGED_GIMBAL_H

#include "firmware.h"

#define GIMBAL_AXES 3U /* 0=Yaw(0x001), 1=Pitch1(0x002), 2=Pitch2(0x003) */

typedef enum {
    GIMBAL_PRECHECK   = 0,
    GIMBAL_REG_CHECK  = 1,
    GIMBAL_SET_TO     = 2,
    GIMBAL_ENABLE     = 3,
    GIMBAL_HOLD       = 4,
    GIMBAL_TELEOP     = 5,
    GIMBAL_DISABLING  = 6,
    GIMBAL_RESTORE_TO = 7,
    GIMBAL_STOPPED    = 8,
    GIMBAL_OFFLINE    = 9,
    GIMBAL_FAULT      = 10
} GimbalPhase;

typedef enum {
    GIMBAL_FAULT_NONE           = 0,
    GIMBAL_FAULT_POWER_OFF      = 1,
    GIMBAL_FAULT_CAN_BUS        = 2,
    GIMBAL_FAULT_PRECHECK_NO_DM = 3,
    GIMBAL_FAULT_PRECHECK_STATE = 4,
    GIMBAL_FAULT_REG_READ       = 5,
    GIMBAL_FAULT_REG_MISMATCH   = 6,
    GIMBAL_FAULT_REG_WRITE_TO   = 7,
    GIMBAL_FAULT_ENABLE_FAIL    = 8,
    GIMBAL_FAULT_NO_REPLY       = 9,
    GIMBAL_FAULT_MOTOR_ERR      = 10,
    GIMBAL_FAULT_OVERTEMP       = 11,
    GIMBAL_FAULT_POS_JUMP       = 12,
    GIMBAL_FAULT_OVERSPEED      = 13,
    GIMBAL_FAULT_OVER_TORQUE    = 14,
    GIMBAL_FAULT_TRACKING       = 15,
    GIMBAL_FAULT_TX_FAIL        = 16,
    GIMBAL_FAULT_YAW_RANGE      = 17
} GimbalFault;

typedef struct {
    uint32_t torque_limit_unm; /* uNm cap (<= hard_max_unm) */
    uint32_t max_vel_cps;      /* max manual RC speed (counts/s) */
    uint32_t max_acc_cps2;     /* max manual RC accel (counts/s^2) */
    uint32_t ref_pos;
    uint32_t cmd_pos;
    int32_t  ff_unm;
    int32_t  est_torque_unm;
    int32_t  fb_torque_unm;
    int32_t  peak_est_unm;
    int32_t  peak_fb_unm;
    uint32_t kp_code;
    uint32_t ff_code;
    uint32_t rx_count;
    uint32_t pos;
    uint32_t vel;
    uint32_t trq;
    uint32_t err;
    uint32_t tmos;
    uint32_t trot;
    uint32_t orig_timeout;
    uint32_t cur_timeout;
} GimbalAxisStatus;

typedef struct {
    uint32_t phase;
    uint32_t fault;
    uint32_t fault_axis;
    uint32_t fault_phase;
    uint32_t fault_detail;
    uint32_t online_mask;
    uint32_t disable_mask;
    uint32_t timeout_restored_mask;
    int32_t  wheel_max_rpm;
    uint32_t can_ecr;
    uint32_t can_psr;
    uint32_t tx_retries;
    uint32_t tx_fail_count;
    uint32_t clamped_count;
    GimbalAxisStatus axis[GIMBAL_AXES];
} GimbalStatus;

extern volatile GimbalStatus gimbal;

void gimbal_init(void);
void gimbal_request_disable(void);
void gimbal_request_recover(void);
void gimbal_tick(uint32_t tick, RcMode mode);

#endif
