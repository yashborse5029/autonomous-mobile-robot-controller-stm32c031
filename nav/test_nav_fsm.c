#include <stdio.h>
#include "nav_fsm.h"

/* The required changes, written separately from the table. EV_FAULT is checked below. */
static const struct { nav_state_t from; nav_event_t ev; nav_state_t to; } want[] = {
    { ST_BOOT_SELFTEST, EV_SELFTEST_OK, ST_SAFE_IDLE },
    { ST_SAFE_IDLE, EV_ARM, ST_CRUISE },
    { ST_CRUISE, EV_DIST_SLOW, ST_SLOW_APPROACH },
    { ST_CRUISE, EV_DIST_STOP, ST_AVOID_TURN },
    { ST_CRUISE, EV_BUMPER, ST_BACKOFF },
    { ST_SLOW_APPROACH, EV_DIST_CLEAR, ST_CRUISE },
    { ST_SLOW_APPROACH, EV_DIST_STOP, ST_AVOID_TURN },
    { ST_SLOW_APPROACH, EV_BUMPER, ST_BACKOFF },
    { ST_AVOID_TURN, EV_TURN_DONE, ST_CRUISE },
    { ST_AVOID_TURN, EV_BUMPER, ST_BACKOFF },
    { ST_BACKOFF, EV_BACKOFF_DONE, ST_AVOID_TURN },
    { ST_RECOVERY_WAIT, EV_RECOVERY_OK, ST_SAFE_IDLE },
    { ST_RECOVERY_WAIT, EV_RECOVERY_DENIED, ST_FAULT_LATCHED },
    { ST_FAULT_LATCHED, EV_RECOVERY_PRESS, ST_RECOVERY_WAIT },
};

int main(void)
{
    int fails = 0, pairs = 0;

    for (int s = 0; s < ST_COUNT; s++) {
        for (int e = 0; e < EV_COUNT; e++) {
            nav_state_t expect = (e == EV_FAULT) ? ST_FAULT_LATCHED : (nav_state_t)s;
            for (unsigned i = 0; i < sizeof want / sizeof want[0]; i++) {
                if ((int)want[i].from == s && (int)want[i].ev == e) expect = want[i].to;
            }
            nav_state_t got = nav_next((nav_state_t)s, (nav_event_t)e);
            pairs++;
            if (got != expect) {
                fails++;
                printf("FAIL state=%d event=%d got=%d want=%d\n", s, e, got, expect);
            }
        }
    }
    printf("nav_fsm tests: %d pairs, %d failure(s)\n", pairs, fails);
    return fails != 0;
}
