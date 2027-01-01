#ifndef MC02_MERGED_CHASSIS_H
#define MC02_MERGED_CHASSIS_H

#include "firmware.h"

#define CHASSIS_MOTORS 4U /* CAN1 DJI C620/M3508: 0x200 TX, 0x201..0x204 RX */

typedef struct {
    uint32_t active;
    uint32_t online_mask;
    uint32_t tx_count;
    uint32_t tx_fail_count;
    uint32_t tx_retries;
    int32_t  max_rpm;
    int32_t  max_yaw_rpm;
    int32_t  max_current;
    int32_t  target_rpm[CHASSIS_MOTORS];
    int16_t  cmd[CHASSIS_MOTORS];
    int16_t  rpm[CHASSIS_MOTORS];
    int16_t  current_raw[CHASSIS_MOTORS];
    uint8_t  temp_c[CHASSIS_MOTORS];
    uint32_t rx_count[CHASSIS_MOTORS];
} ChassisStatus;

extern volatile ChassisStatus chassis;

void chassis_init(void);
void chassis_on_can1_rx(uint32_t cid, const uint8_t data[8]);
void chassis_tx_slot(uint32_t tick, RcMode mode);

#endif
