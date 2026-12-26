#include "nav_fsm.h"

#define TO(s) ((uint8_t)((s) + 1))   /* 0 means "stay in this state" */

static const uint8_t table[ST_COUNT][EV_COUNT] = {
    [ST_BOOT_SELFTEST] = { [EV_SELFTEST_OK] = TO(ST_SAFE_IDLE) },
    [ST_SAFE_IDLE]     = { [EV_ARM] = TO(ST_CRUISE) },
    [ST_CRUISE]        = { [EV_DIST_SLOW] = TO(ST_SLOW_APPROACH),
                           [EV_DIST_STOP] = TO(ST_AVOID_TURN),
                           [EV_BUMPER] = TO(ST_BACKOFF) },
    [ST_SLOW_APPROACH] = { [EV_DIST_CLEAR] = TO(ST_CRUISE),
                           [EV_DIST_STOP] = TO(ST_AVOID_TURN),
                           [EV_BUMPER] = TO(ST_BACKOFF) },
    [ST_AVOID_TURN]    = { [EV_TURN_DONE] = TO(ST_CRUISE),
                           [EV_BUMPER] = TO(ST_BACKOFF) },
    [ST_BACKOFF]       = { [EV_BACKOFF_DONE] = TO(ST_AVOID_TURN) },
    [ST_RECOVERY_WAIT] = { [EV_RECOVERY_OK] = TO(ST_SAFE_IDLE),
                           [EV_RECOVERY_DENIED] = TO(ST_FAULT_LATCHED) },
    [ST_FAULT_LATCHED] = { [EV_RECOVERY_PRESS] = TO(ST_RECOVERY_WAIT) },
};

nav_state_t nav_next(nav_state_t state, nav_event_t event)
{
    if ((unsigned)state >= ST_COUNT || (unsigned)event >= EV_COUNT) {
        return ST_FAULT_LATCHED;             /* corrupted input: fail safe */
    }
    if (event == EV_FAULT) {
        return ST_FAULT_LATCHED;             /* from every state */
    }
    uint8_t t = table[state][event];
    return t ? (nav_state_t)(t - 1) : state;
}
