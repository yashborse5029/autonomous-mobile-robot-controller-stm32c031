#include "nav_monitor.h"

/* Entering a nearer band is immediate; leaving it needs NAV_HYST_MM extra. */
band_t band_update(band_t band, uint32_t mm)
{
    if (mm <= NAV_STOP_MM || (band == BAND_STOP && mm < NAV_STOP_MM + NAV_HYST_MM)) {
        return BAND_STOP;
    }
    if (mm <= NAV_SLOW_MM || (band != BAND_CLEAR && mm < NAV_SLOW_MM + NAV_HYST_MM)) {
        return BAND_SLOW;
    }
    return BAND_CLEAR;
}

bool debounce_update(debounce_t *d, bool raw)
{
    if (raw == d->stable) {
        d->n = 0u;
        return false;
    }
    if (++d->n < NAV_DEBOUNCE_N) {
        return false;
    }
    d->n = 0u;
    d->stable = raw;
    return raw;
}

/* The test is per step, not per millisecond, so a slow speed cannot false-alarm. */
bool stuck_update(stuck_t *s, bool moving, uint32_t steps, int32_t enc, uint32_t now_ms)
{
    if (!moving) {
        s->running = false;
        return false;
    }
    if (!s->running) {
        s->running = true;
        s->t0 = now_ms;
        s->s0 = steps;
        s->p0 = enc;
        return false;
    }
    if (now_ms - s->t0 < NAV_STUCK_GRACE_MS) {
        s->s0 = steps;
        s->p0 = enc;
        return false;
    }
    if (steps - s->s0 < NAV_STUCK_STEPS) {
        return false;
    }
    int32_t d = (int32_t)((uint32_t)enc - (uint32_t)s->p0);
    s->s0 = steps;
    s->p0 = enc;
    return d < NAV_STUCK_MIN && d > -NAV_STUCK_MIN;
}

deadlock_t deadlock_update(deadlock_det_t *d, nav_state_t state, uint32_t now_ms)
{
    deadlock_t result = DL_NONE;

    if (state == ST_CRUISE) {
        if (!d->cruising) {
            d->cruising = true;
            d->cruise_t0 = now_ms;
        } else if (now_ms - d->cruise_t0 >= NAV_DL_PROGRESS_MS) {
            d->turns = 0u;
        }
    } else {
        d->cruising = false;
    }
    if (state == ST_AVOID_TURN && d->last != ST_AVOID_TURN) {
        d->turns++;
        if (d->turns == NAV_DL_RETRY) {
            result = DL_RETRY_OTHER_WAY;
        } else if (d->turns > NAV_DL_RETRY) {
            result = DL_LATCH;
        }
    }
    if (state == ST_SAFE_IDLE) {
        d->turns = 0u;
    }
    d->last = state;
    return result;
}

bool heartbeat_ok(uint32_t seen, uint32_t required)
{
    return (seen & required) == required;
}

/* One pattern per fault class; the most serious class wins. */
void fault_pattern(uint32_t active, uint32_t now_ms, bool *led, bool *buzzer)
{
    const uint32_t system = (1u << F_HEARTBEAT) | (1u << F_STEP_HEALTH) |
                            (1u << F_QUEUE_OVERFLOW);
    const uint32_t motion = (1u << F_STUCK_MOTION) | (1u << F_NAV_DEADLOCK);
    uint32_t t = now_ms % 1000u;

    if (active == 0u) {
        *led = false;
        *buzzer = false;
    } else if (active & system) {              /* fast blink, fast beep */
        *led = (t % 125u) < 62u;
        *buzzer = *led;
    } else if (active & (1u << F_ESTOP)) {     /* steady LED, one beep a second */
        *led = true;
        *buzzer = t < 100u;
    } else if (active & motion) {              /* double flash */
        *led = t < 100u || (t >= 200u && t < 300u);
        *buzzer = *led;
    } else {                                   /* sensors: slow blink */
        *led = t < 500u;
        *buzzer = t < 50u;
    }
}
