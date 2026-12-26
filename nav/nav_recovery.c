#include "nav_recovery.h"

rec_result_t recovery_step(recovery_t *r, fault_log_t *log, uint32_t *epoch,
                           bool pressed, uint32_t causes, bool selfcheck_ok,
                           uint32_t now_ms, uint32_t hold_ms)
{
    bool new_press = pressed && !r->was_pressed;
    r->was_pressed = pressed;

    if (new_press) {                          /* a button already held does not count */
        r->holding = true;
        r->start_ms = now_ms;
    }
    if (!r->holding) return REC_IDLE;

    if (!pressed || causes != 0u) {           /* released early, or cause still there */
        r->holding = false;
        return REC_DENIED;
    }
    if (now_ms - r->start_ms < hold_ms) return REC_WAITING;

    r->holding = false;
    if (!selfcheck_ok) return REC_DENIED;
    log->active = 0u;                         /* history (time, count) is kept */
    (*epoch)++;                               /* old commands become stale */
    return REC_OK;
}
