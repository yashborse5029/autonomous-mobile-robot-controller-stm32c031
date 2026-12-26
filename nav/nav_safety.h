/* nav_safety.h - fault latching and the command arbiter. Pure C. */
#ifndef NAV_SAFETY_H
#define NAV_SAFETY_H

#include <stdbool.h>
#include "nav_core.h"

typedef struct {
    uint32_t epoch;
    int32_t left_sps, right_sps;   /* steps per second, negative = backwards */
} nav_cmd_t;

typedef struct {
    nav_state_t state;
    uint32_t active;               /* latched fault bits */
    bool ultra_ok;                 /* true only if the ultrasonic status is OK */
} safety_state_t;

void fault_report(fault_log_t *log, fault_id_t id, uint32_t now_ms);
nav_cmd_t arbiter_select(nav_cmd_t cmd, safety_state_t safety, uint32_t epoch);

#endif
