#include "nav_safety.h"

void fault_report(fault_log_t *log, fault_id_t id, uint32_t now_ms)
{
    if ((unsigned)id >= F_COUNT) {
        return;
    }
    uint32_t bit = 1u << id;

    if ((log->active & bit) == 0u && log->count[id] == 0u) {
        log->first_ms[id] = now_ms;          /* keep the first time only */
    }
    log->active |= bit;
    if (log->count[id] < UINT16_MAX) {
        log->count[id]++;
    }
}

/* No side effects: the same inputs always give the same answer. */
nav_cmd_t arbiter_select(nav_cmd_t cmd, safety_state_t safety, uint32_t epoch)
{
    const nav_cmd_t stop = { epoch, 0, 0 };
    bool moving_state = safety.state == ST_CRUISE || safety.state == ST_SLOW_APPROACH ||
                        safety.state == ST_AVOID_TURN || safety.state == ST_BACKOFF;

    if (safety.active != 0u) return stop;    /* safety always wins */
    if (!moving_state) return stop;
    if (cmd.epoch != epoch) return stop;     /* stale command */
    if (!safety.ultra_ok && cmd.left_sps + cmd.right_sps > 0) return stop;
    return cmd;
}
