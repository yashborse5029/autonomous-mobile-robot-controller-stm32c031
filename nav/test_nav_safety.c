#include <stdio.h>
#include "nav_safety.h"

static int fails;
#define CHECK(x) do { if (!(x)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)

int main(void)
{
    fault_log_t log = { 0 };
    fault_report(&log, F_ESTOP, 100u);
    fault_report(&log, F_ULTRA_FAIL, 100u);
    fault_report(&log, F_ESTOP, 250u);
    CHECK(log.active == ((1u << F_ESTOP) | (1u << F_ULTRA_FAIL)));
    CHECK(log.first_ms[F_ESTOP] == 100u);
    CHECK(log.count[F_ESTOP] == 2u);

    const nav_cmd_t go = { 5u, 300, 300 };
    safety_state_t s = { ST_CRUISE, 0u, true };
    CHECK(arbiter_select(go, s, 5u).left_sps == 300);
    CHECK(arbiter_select(go, s, 6u).left_sps == 0);      /* old epoch */
    s.ultra_ok = false;
    CHECK(arbiter_select(go, s, 5u).left_sps == 0);      /* M5.4 */
    s.ultra_ok = true;
    s.active = log.active;
    CHECK(arbiter_select(go, s, 5u).left_sps == 0);      /* fault latched */
    s.active = 0u;
    for (int st = 0; st < ST_COUNT; st++) {
        s.state = (nav_state_t)st;
        int moving = st >= ST_CRUISE && st <= ST_BACKOFF;
        CHECK((arbiter_select(go, s, 5u).left_sps != 0) == moving);
    }

    printf("nav_safety tests: %d failure(s)\n", fails);
    return fails != 0;
}
