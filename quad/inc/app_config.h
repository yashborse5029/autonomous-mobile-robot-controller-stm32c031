/* app_config.h - assumptions for the wheel encoders (Task 2). Change here only. */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* KY-040: 20 detents per turn, one full quadrature cycle (4 counts) per detent. */
#define ENC_COUNTS_PER_REV       80
/* A4988 full-step, 200 steps per turn: 200 / 80 = 5 steps per 2 counts. */
#define MOTOR_STEPS_PER_REV      200
#define ENC_STEPS_PER_COUNT_NUM  5
#define ENC_STEPS_PER_COUNT_DEN  2

/* 65 mm wheel at 0.5 m/s = 2.45 rev/s = 196 counts/s. Design figure is about 5x. */
#define ENC_DESIGN_EDGE_HZ       1000u   /* per channel */
#define ENC_CPU_BUDGET_PERMILLE  50u     /* 5 % for both channels */

#define ENC_VEL_WINDOW_US        200000u
#define ENC_VEL_MIN_COUNTS       4
#define ENC_FAULT_WINDOW_US      100000u
#define ENC_FAULT_MAX_INVALID    4u      /* 5 or more in a window = ENC_FAULT */
#define ENC_STOP_GRACE_US        200000u /* coasting after the motor stops */
#define ENC_UNEXPECTED_COUNTS    3       /* bounce can only move the net by 1 */

#endif
