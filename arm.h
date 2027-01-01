#ifndef MC02_MERGED_ARM_H
#define MC02_MERGED_ARM_H

#include "arm_ik.h"
#include "firmware.h"

#define ARM_DM_TIMEOUT          2000U   /* 100 ms */
#define ARM_MODE_WAIT_TICKS     (500000U / PERIOD_US)
#define ARM_MAX_MISSED_REPLIES  25U
#define ARM_DRIVEN_MASK         0x7FU

typedef enum {
    ARM_STILL         = 0,
    ARM_CHECK         = 1,
    ARM_TIMEOUT_WRITE = 2,
    ARM_CAPTURE       = 3,
    ARM_PRIME         = 4,
    ARM_ENABLE        = 5,
    ARM_SUPPORT       = 6,
    ARM_HOLD          = 7,
    ARM_TELEOP        = 8,
    ARM_DISABLING     = 9,
    ARM_WAITING       = 10,
    ARM_LOCKED        = 11,
    ARM_RECOVER_STOP  = 12,
    ARM_RECOVER_CLEAR = 13
} ArmPhase;

typedef enum {
    ARM_FAULT_OK             = 0,
    ARM_FAULT_BUS            = 1,
    ARM_FAULT_BAD_REGISTER   = 2,
    ARM_FAULT_BAD_STATUS     = 3,
    ARM_FAULT_TOO_HOT        = 4,
    ARM_FAULT_WRONG_TURN     = 5,
    ARM_FAULT_TRACKING       = 6,
    ARM_FAULT_MODE_TIMEOUT   = 7,
    ARM_FAULT_NO_RESPONSE    = 8,
    ARM_FAULT_RELEASE_FAILED = 9
} ArmFault;

typedef struct {
    float    p, v, torque;
    float    reference, bias;
    float    pm, xout;
    uint32_t timeout;
    uint8_t  mode;
    uint8_t  missed;
    uint16_t track_ticks;
    uint32_t miss_total;
} ArmAxis;

typedef struct {
    uint32_t phase;
    uint32_t fault;
    uint32_t fault_axis;
    uint32_t fault_phase;
    uint32_t step;
    uint32_t stable;
    uint32_t stop_sent;
    uint32_t stop_replied;
    uint32_t stop_confirmed;
    uint32_t ik_active;
    ArmAxis  axis[ARM_AXES];
    uint32_t timeout_seen_mask;
    uint32_t timeout_clear_sent_mask;
    uint32_t timeout_cleared_mask;
} ArmController;

extern volatile ArmController arm;

void arm_init(void);
void arm_request_release(void);
void arm_request_recover(void);
void arm_tick(uint32_t tick, RcMode mode);

#endif
