/* nav_recovery.h - hold-to-recover sequence. Pure C. */
#ifndef NAV_RECOVERY_H
#define NAV_RECOVERY_H

#include <stdbool.h>
#include "nav_core.h"

typedef enum { REC_IDLE, REC_WAITING, REC_OK, REC_DENIED } rec_result_t;

typedef struct {
    bool holding;
    bool was_pressed;
    uint32_t start_ms;
} recovery_t;

/* causes = fault bits whose cause is still present right now. */
rec_result_t recovery_step(recovery_t *r, fault_log_t *log, uint32_t *epoch,
                           bool pressed, uint32_t causes, bool selfcheck_ok,
                           uint32_t now_ms, uint32_t hold_ms);

#endif
