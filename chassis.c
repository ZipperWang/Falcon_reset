#include "chassis.h"

#include <string.h>

/*
 * CAN1 4-Wheel Mecanum Chassis Controller (4x DJI M3508 / C620 on 0x200 / 0x201..0x204)
 * Runs at 125 Hz (8 ms period) in the CAN1 tick % 4 == 3 slot shared with gimbal.c.
 *
 * RC control (s1 == DOWN / 左下):
 *   - s2 == UP  (右上): 安全档 (零电流保活)
 *   - s2 == MID (右中): 使能底盘控制 (左杆前后=ch3, 左杆左右=ch2, 右杆左右=ch0)
 *   - s2 == DOWN(右下): 安全档 (零电流保活)
 *
 * Wheel order (CAN ID 1..4):
 *   0 (0x201): LF (-f + r - y)
 *   1 (0x202): RF (+f + r - y)
 *   2 (0x203): RR (+f - r - y)
 *   3 (0x204): LR (-f - r - y)
 */

#define CHASSIS_TX_ID           0x200U
#define CHASSIS_DT_MS           8
#define CHASSIS_DEADZONE        25
#define CHASSIS_RAMP_PER_TICK   (25 * CHASSIS_DT_MS) /* 25 rpm/ms -> 0..7500 in 0.3s */
#define CHASSIS_DEFAULT_RPM     7500
#define CHASSIS_DEFAULT_YAW_RPM 5500
#define CHASSIS_DEFAULT_CURRENT 16000
#define CHASSIS_HARD_CURRENT    16384
#define CHASSIS_KP              10
#define CHASSIS_KI_DIV          12
#define CHASSIS_I_CLAMP         72000

volatile ChassisStatus chassis;

static int32_t integral[CHASSIS_MOTORS];
static int32_t target_rpm[CHASSIS_MOTORS];
static bool    any_rx_seen;

static int32_t clamp32(int32_t x, int32_t lo, int32_t hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static int32_t abs32(int32_t x)
{
    return x < 0 ? -x : x;
}

static int32_t map_axis(int16_t raw, int32_t limit)
{
    int32_t x = (int32_t)raw;
    if (abs32(x) <= CHASSIS_DEADZONE) return 0;
    return (x > 0 ? x - CHASSIS_DEADZONE : x + CHASSIS_DEADZONE) * limit / (660 - CHASSIS_DEADZONE);
}

static uint32_t pack_be16(int16_t a, int16_t b)
{
    uint32_t ua = (uint16_t)a;
    uint32_t ub = (uint16_t)b;
    return ((ua >> 8) & 0xFFU) | ((ua & 0xFFU) << 8) |
           (((ub >> 8) & 0xFFU) << 16) | ((ub & 0xFFU) << 24);
}

static void chassis_reset_control(void)
{
    chassis.active = 0U;
    for (uint32_t i = 0; i < CHASSIS_MOTORS; ++i) {
        integral[i] = 0;
        target_rpm[i] = 0;
        chassis.target_rpm[i] = 0;
        chassis.cmd[i] = 0;
    }
}

void chassis_init(void)
{
    memset((void *)&chassis, 0, sizeof(chassis));
    memset(integral, 0, sizeof(integral));
    memset(target_rpm, 0, sizeof(target_rpm));
    any_rx_seen = false;
    chassis.max_rpm = CHASSIS_DEFAULT_RPM;
    chassis.max_yaw_rpm = CHASSIS_DEFAULT_YAW_RPM;
    chassis.max_current = CHASSIS_DEFAULT_CURRENT;
}

void chassis_on_can1_rx(uint32_t cid, const uint8_t data[8])
{
    if (cid < 0x201U || cid > 0x204U) return;
    uint32_t idx = cid - 0x201U;
    any_rx_seen = true;
    chassis.online_mask |= (1U << idx);
    chassis.rpm[idx] = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    chassis.current_raw[idx] = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    chassis.temp_c[idx] = data[6];
    chassis.rx_count[idx]++;
}

void chassis_tx_slot(uint32_t tick, RcMode mode)
{
    (void)tick;
    bool enabled = (mode == RC_MODE_CHASSIS_CTRL) && (rc.online != 0U) && can1_bus_ok();

    if (!enabled) {
        chassis_reset_control();
        if (any_rx_seen && can1_bus_ok()) {
            uint32_t retries = 0U;
            bool ok = can1_tx(CHASSIS_TX_ID, 8U, 0U, 0U, &retries);
            chassis.tx_retries += retries;
            if (ok) chassis.tx_count++;
            else    chassis.tx_fail_count++;
        }
        return;
    }

    int32_t max_rpm = chassis.max_rpm;
    if (max_rpm <= 0 || max_rpm > 9000) max_rpm = CHASSIS_DEFAULT_RPM;
    int32_t max_yaw = chassis.max_yaw_rpm;
    if (max_yaw <= 0 || max_yaw > max_rpm) max_yaw = CHASSIS_DEFAULT_YAW_RPM;
    int32_t max_cur = chassis.max_current;
    if (max_cur <= 0 || max_cur > CHASSIS_HARD_CURRENT) max_cur = CHASSIS_DEFAULT_CURRENT;

    int32_t f = map_axis(rc.ch[3], max_rpm);
    int32_t r = map_axis(rc.ch[2], max_rpm);
    int32_t y = map_axis(rc.ch[0], max_yaw);
    bool stick_idle = (f == 0 && r == 0 && y == 0);

    int32_t mix[CHASSIS_MOTORS] = {
        -f + r - y,
         f + r - y,
         f - r - y,
        -f - r - y
    };
    int32_t peak = 0;
    for (uint32_t i = 0; i < CHASSIS_MOTORS; ++i) {
        int32_t a = abs32(mix[i]);
        if (a > peak) peak = a;
    }

    int16_t out_cmd[CHASSIS_MOTORS];
    for (uint32_t i = 0; i < CHASSIS_MOTORS; ++i) {
        int32_t wanted = (peak > max_rpm) ? (mix[i] * max_rpm / peak) : mix[i];
        if (stick_idle) wanted = 0;

        target_rpm[i] += clamp32(wanted - target_rpm[i], -CHASSIS_RAMP_PER_TICK, CHASSIS_RAMP_PER_TICK);
        int32_t rpm = (int32_t)chassis.rpm[i];

        if (stick_idle && abs32(target_rpm[i]) < 20 && abs32(rpm) < 25) {
            target_rpm[i] = 0;
            integral[i] = 0;
            out_cmd[i] = 0;
            chassis.target_rpm[i] = 0;
            chassis.cmd[i] = 0;
            continue;
        }

        int32_t err = target_rpm[i] - rpm;
        int32_t p_term = err * CHASSIS_KP;
        if (abs32(p_term + integral[i] / CHASSIS_KI_DIV) < max_cur ||
            (err > 0 && integral[i] < 0) ||
            (err < 0 && integral[i] > 0)) {
            integral[i] = clamp32(integral[i] + err * CHASSIS_DT_MS, -CHASSIS_I_CLAMP, CHASSIS_I_CLAMP);
        }
        int32_t cmd = clamp32(p_term + integral[i] / CHASSIS_KI_DIV, -max_cur, max_cur);
        out_cmd[i] = (int16_t)cmd;
        chassis.target_rpm[i] = target_rpm[i];
        chassis.cmd[i] = out_cmd[i];
    }

    chassis.active = 1U;
    uint32_t w2 = pack_be16(out_cmd[0], out_cmd[1]);
    uint32_t w3 = pack_be16(out_cmd[2], out_cmd[3]);
    uint32_t retries = 0U;
    bool ok = can1_tx(CHASSIS_TX_ID, 8U, w2, w3, &retries);
    chassis.tx_retries += retries;
    if (ok) chassis.tx_count++;
    else    chassis.tx_fail_count++;
}
