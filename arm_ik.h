#ifndef MC02_MERGED_ARM_IK_H
#define MC02_MERGED_ARM_IK_H

#include <stdbool.h>
#include <stdint.h>

#define ARM_AXES 7U

/* Runtime-tunable IK parameters (defaults match fk_calibration.json & rc_teleop.py) */
typedef struct {
    float tcp_x_mm;         /* tool_grasp = 75.69 mm, tool_magnet = 50.10 mm, tool_j7 = 0.0 mm */
    float linear_mm_s;      /* max Cartesian linear speed (mm/s), default 80.0 */
    float angular_deg_s;    /* max Cartesian angular speed (deg/s), default 28.0 */
    float max_joint_deg_s;  /* max joint speed cap (deg/s), default 30.0 */
    uint32_t tool_frame_rot;/* 0 = base_link frame rotation (default), 1 = tool frame rotation */
} ArmIkConfig;

/* Live IK telemetry (readable over SWD) */
typedef struct {
    uint32_t initialized;
    uint32_t clamped;
    float    sigma_min;
    float    tip_xyz_mm[3];
    float    des_xyz_mm[3];
    float    joint_deg[ARM_AXES];
    float    q_cmd[ARM_AXES];
    float    lower[ARM_AXES];
    float    upper[ARM_AXES];
} ArmIkStatus;

extern volatile ArmIkConfig arm_ik_cfg;
extern volatile ArmIkStatus arm_ik_status;

void arm_ik_init_defaults(void);
void arm_ik_fk_and_jacobian(const float motor_rad[ARM_AXES], float tcp_x_mm,
                            float tip_p[3], float tip_R[3][3],
                            float J_pos[3][ARM_AXES], float J_rot[3][ARM_AXES],
                            float joint_deg_out[ARM_AXES]);
void arm_ik_reset(const float motor_rad[ARM_AXES]);
bool arm_ik_step(const float v_xyz_mm_s[3], const float w_rad_s[3], float dt_s,
                 const float actual_motor_rad[ARM_AXES], float goal_out[ARM_AXES]);

#endif
