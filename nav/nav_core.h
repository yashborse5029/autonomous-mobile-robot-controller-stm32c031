/* nav_core.h - Task 5 decision logic. Pure C: no HAL, no RTOS, so it can be tested on a PC. */
#ifndef NAV_CORE_H
#define NAV_CORE_H

#include <stdint.h>

typedef enum {
    ST_BOOT_SELFTEST, ST_SAFE_IDLE, ST_CRUISE, ST_SLOW_APPROACH,
    ST_AVOID_TURN, ST_BACKOFF, ST_RECOVERY_WAIT, ST_FAULT_LATCHED,
    ST_COUNT
} nav_state_t;

typedef enum {
    EV_SELFTEST_OK,     /* boot checks passed */
    EV_ARM,             /* operator arms the robot */
    EV_DIST_CLEAR,      /* distance in the clear band */
    EV_DIST_SLOW,       /* distance in the slow band */
    EV_DIST_STOP,       /* distance too close */
    EV_BUMPER,          /* debounced bumper press */
    EV_BACKOFF_DONE,
    EV_TURN_DONE,
    EV_FAULT,           /* any fault was latched */
    EV_RECOVERY_PRESS,  /* recovery button pressed */
    EV_RECOVERY_OK,     /* all recovery conditions met */
    EV_RECOVERY_DENIED,
    EV_COUNT
} nav_event_t;

/* One bit per latched fault. */
typedef enum {
    F_ESTOP, F_ULTRA_FAIL, F_ENC_INVALID, F_ENC_UNEXPECTED, F_STUCK_MOTION,
    F_STEP_HEALTH, F_QUEUE_OVERFLOW, F_HEARTBEAT, F_NAV_DEADLOCK,
    F_COUNT
} fault_id_t;

typedef struct {
    uint32_t active;              /* bit mask of latched faults */
    uint32_t first_ms[F_COUNT];   /* time each fault was first seen */
    uint16_t count[F_COUNT];      /* times each fault was reported */
} fault_log_t;

#endif
