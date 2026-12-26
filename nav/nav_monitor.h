/* nav_monitor.h - distance bands, debounce, stuck/deadlock detectors, heartbeat,
 * fault LED/buzzer patterns. Pure C. */
#ifndef NAV_MONITOR_H
#define NAV_MONITOR_H

#include <stdbool.h>
#include <stdint.h>
#include "nav_core.h"

/* Speeds (steps/s). 65 mm wheel, 200 steps/rev: about 1.02 mm per step. */
#define NAV_CRUISE_SPS     400
#define NAV_SLOW_SPS       200
#define NAV_TURN_SPS       200
/* stop = braking 41 mm + 0.35 s sensor delay 143 mm + margin 60 mm, rounded up */
#define NAV_STOP_MM        250u
#define NAV_SLOW_MM        500u
#define NAV_HYST_MM        50u
#define NAV_DEBOUNCE_N     4u      /* x 5 ms samples = 20 ms */
#define NAV_HOLD_MS        2000u   /* recovery button */
#define NAV_STUCK_GRACE_MS 300u
#define NAV_STUCK_STEPS    40u     /* should give 16 encoder counts */
#define NAV_STUCK_MIN      4       /* fewer than 25 % of that = stuck */
#define NAV_DL_RETRY       3u      /* turns without progress: try the other way */
#define NAV_DL_PROGRESS_MS 2000u   /* this long in CRUISE counts as progress */

typedef enum { BAND_CLEAR, BAND_SLOW, BAND_STOP } band_t;
band_t band_update(band_t band, uint32_t mm);

typedef struct { bool stable; uint8_t n; } debounce_t;
bool debounce_update(debounce_t *d, bool raw);      /* true once per new press */

typedef struct { bool running; uint32_t t0, s0; int32_t p0; } stuck_t;
bool stuck_update(stuck_t *s, bool moving, uint32_t steps, int32_t enc, uint32_t now_ms);

typedef enum { DL_NONE, DL_RETRY_OTHER_WAY, DL_LATCH } deadlock_t;
typedef struct { uint32_t turns, cruise_t0; bool cruising; nav_state_t last; } deadlock_det_t;
deadlock_t deadlock_update(deadlock_det_t *d, nav_state_t state, uint32_t now_ms);

/* true when every required task has checked in */
bool heartbeat_ok(uint32_t seen, uint32_t required);

void fault_pattern(uint32_t active, uint32_t now_ms, bool *led, bool *buzzer);

#endif
