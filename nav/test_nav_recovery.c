#include <stdio.h>
#include "nav_recovery.h"
#include "nav_safety.h"
#include "nav_fsm.h"

static int fails;
#define CHECK(x) do { if (!(x)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)
#define HOLD 1000u
#define STEP(p, c, t) recovery_step(&r, &log, &epoch, (p), (c), true, (t), HOLD)

int main(void)
{
    fault_log_t log = { 0 };
    recovery_t r = { 0 };
    uint32_t epoch = 5u;
    const nav_cmd_t old = { 5u, 300, 300 };
    const uint32_t estop = 1u << F_ESTOP, ultra = 1u << F_ULTRA_FAIL;
    fault_report(&log, F_ESTOP, 10u);

    CHECK(STEP(true, 0u, 100u) == REC_WAITING);          /* short press */
    CHECK(STEP(false, 0u, 500u) == REC_DENIED);
    CHECK(STEP(true, estop, 1000u) == REC_DENIED);       /* e-stop held */
    CHECK(STEP(false, estop, 1100u) == REC_IDLE);
    CHECK(STEP(true, ultra, 2000u) == REC_DENIED);       /* stuck sensor */
    CHECK(STEP(true, 0u, 4000u) == REC_IDLE);            /* still held: no restart */
    CHECK(log.active != 0u && epoch == 5u);

    CHECK(STEP(false, 0u, 4100u) == REC_IDLE);
    CHECK(STEP(true, 0u, 5000u) == REC_WAITING);         /* valid sequence */
    CHECK(STEP(true, 0u, 5999u) == REC_WAITING);
    CHECK(STEP(true, 0u, 6000u) == REC_OK);
    CHECK(log.active == 0u && epoch == 6u && log.count[F_ESTOP] == 1u);

    nav_state_t st = nav_next(ST_FAULT_LATCHED, EV_RECOVERY_PRESS);
    st = nav_next(st, EV_RECOVERY_OK);
    CHECK(st == ST_SAFE_IDLE);                           /* never CRUISE */
    safety_state_t s = { ST_CRUISE, log.active, true };
    CHECK(arbiter_select(old, s, epoch).left_sps == 0);  /* stale command */

    printf("nav_recovery tests: %d failure(s)\n", fails);
    return fails != 0;
}
