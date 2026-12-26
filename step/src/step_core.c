/* step_core.c - hardware independent step engine.
 * The port copies ch[].step_high, ch[].dir and enabled to the pins after each tick. */
#include "step.h"
#include <string.h>

#define ACC_ONE (STEP_TICK_HZ * 1000u)   /* one step, in milli-step ticks */

static void log_event(step_engine_t *e, uint32_t type, uint32_t ch, uint32_t arg)
{
    uint32_t i = (e->ev_head + e->ev_count) % STEP_EVENTS;

    e->ev[i] = (step_event_t){ e->ticks, type, ch, arg };
    if (e->ev_count < STEP_EVENTS) {
        e->ev_count++;
    } else {
        e->ev_head = (e->ev_head + 1u) % STEP_EVENTS; /* drop the oldest */
    }
}

static uint32_t isqrt64(uint64_t v)
{
    uint64_t r = 0u, bit = (uint64_t)1 << 46;

    while (bit > v) {
        bit >>= 2;
    }
    while (bit != 0u) {
        if (v >= r + bit) {
            v -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)r;
}

static void halt_channel(step_channel_t *c)
{
    c->speed_m = 0u;
    c->goal_sps = 0u;
    c->acc = 0u;
    c->remaining = 0u;
    c->counted = 0u;
    c->ttl_ticks = 0u;
}

void step_init(step_engine_t *e)
{
    memset(e, 0, sizeof *e);
    for (unsigned i = 0; i < STEP_CHANNELS; i++) {
        e->ch[i].dir = 1u;
        e->ch[i].want_dir = 1u;
    }
}

static void inhibit_locked(step_engine_t *e)
{
    e->latched = true;
    e->epoch++;
    for (unsigned i = 0; i < STEP_CHANNELS; i++) {
        halt_channel(&e->ch[i]);   /* a pulse already high ends on the next tick */
    }
    log_event(e, EV_INHIBIT, 0u, e->epoch);
}

void step_inhibit(step_engine_t *e)
{
    uint32_t key = step_port_lock();
    inhibit_locked(e);
    step_port_unlock(key);
}

bool step_clear(step_engine_t *e)
{
    bool ok;
    uint32_t key = step_port_lock();

    ok = e->ch[STEP_L].missed == 0u && e->ch[STEP_R].missed == 0u;
    if (ok && e->latched) {
        e->latched = false;
        e->health_fault = false;
        log_event(e, EV_CLEAR, 0u, e->epoch);
    }
    step_port_unlock(key);
    return ok;
}

bool step_submit(step_engine_t *e, unsigned ch, const step_cmd_t *cmd)
{
    bool ok;
    uint32_t key = step_port_lock();

    ok = ch < STEP_CHANNELS && e->q_count < STEP_QUEUE_LEN;
    if (ok) {
        uint32_t i = (e->q_head + e->q_count) % STEP_QUEUE_LEN;
        e->q[i].ch = (uint8_t)ch;
        e->q[i].cmd = *cmd;
        e->q_count++;
    }
    step_port_unlock(key);
    return ok;
}

static void apply(step_engine_t *e, unsigned n, const step_cmd_t *m)
{
    step_channel_t *c = &e->ch[n];
    uint32_t speed = (m->target_speed_sps < 0) ? 0u - (uint32_t)m->target_speed_sps
                                                : (uint32_t)m->target_speed_sps;

    if (m->epoch != e->epoch) {
        e->stale_rejects++;
        log_event(e, EV_REJECT_STALE, n, m->seq);
        return;
    }
    if (e->latched) {
        e->inhibit_rejects++;
        log_event(e, EV_REJECT_INHIBITED, n, m->seq);
        return;
    }
    /* A counted move must start from rest, or it could not stop in time. */
    if (speed > STEP_MAX_SPS || m->accel_sps2 == 0u || m->accel_sps2 > STEP_MAX_ACCEL ||
        m->ttl_ms == 0u || m->ttl_ms > 600000u ||
        (m->steps != 0u && (speed == 0u || c->speed_m != 0u))) {
        e->invalid_rejects++;
        log_event(e, EV_REJECT_INVALID, n, m->seq);
        return;
    }
    if (!e->enabled) {
        e->enabled = true;
        e->en_wait = STEP_EN_WAIT;
    }
    if (speed != 0u) {
        c->want_dir = (uint8_t)(m->target_speed_sps > 0);
    }
    c->goal_sps = speed;
    c->accel = m->accel_sps2;
    c->remaining = m->steps;
    c->counted = (uint8_t)(m->steps != 0u);
    c->ttl_ticks = m->ttl_ms * (STEP_TICK_HZ / 1000u);
}

void step_dispatch(step_engine_t *e)
{
    for (;;) {
        uint32_t key = step_port_lock();   /* epoch check and apply are atomic */

        if (e->q_count == 0u) {
            step_port_unlock(key);
            return;
        }
        apply(e, e->q[e->q_head].ch, &e->q[e->q_head].cmd);
        e->q_head = (e->q_head + 1u) % STEP_QUEUE_LEN;
        e->q_count--;
        step_port_unlock(key);
    }
}

static void profile(step_channel_t *c)
{
    uint32_t goal = (c->want_dir == c->dir) ? c->goal_sps * 1000u : 0u;
    uint32_t dv = c->accel;        /* accel * 1 ms, in milli-steps/s */

    if (c->speed_m < goal) {
        c->speed_m = (goal - c->speed_m > dv) ? c->speed_m + dv : goal;
    } else if (c->speed_m > goal) {
        c->speed_m = (c->speed_m - goal > dv) ? c->speed_m - dv : goal;
    }
    if (c->counted && c->want_dir == c->dir && c->remaining != 0u &&
        c->remaining < STEP_MAX_SPS * STEP_MAX_SPS) {
        /* highest speed from which "remaining" steps still reach a stop */
        uint32_t allow = isqrt64((uint64_t)2u * c->accel * c->remaining);

        if (allow < STEP_MAX_SPS && c->speed_m > allow * 1000u) {
            c->speed_m = allow * 1000u;
        }
    }
    if (c->speed_m == 0u) {
        c->acc = 0u;
        if (c->want_dir != c->dir && !c->step_high) {
            c->dir = c->want_dir;  /* only at rest, STEP low */
            c->dir_wait = STEP_DIR_WAIT;
        }
    }
}

static void channel_tick(step_engine_t *e, unsigned n)
{
    step_channel_t *c = &e->ch[n];

    if (c->frozen) {
        return;                    /* models a dead pulse subsystem */
    }
    c->heartbeat++;

    if (c->ttl_ticks != 0u && --c->ttl_ticks == 0u && (c->goal_sps != 0u || c->speed_m != 0u)) {
        c->goal_sps = 0u;          /* controlled deceleration */
        c->counted = 0u;
        c->remaining = 0u;
        log_event(e, EV_TTL, n, c->speed_m / 1000u);
    }
    if (e->ticks % STEP_PROFILE_DIV == n * (STEP_PROFILE_DIV / 2u) && !e->latched) {
        profile(c);                /* the two channels use different ticks */
    }
    /* A pulse is always one full tick high (no runt pulse). The falling tick still
     * accumulates; at STEP_MAX_SPS the next step is at least 10 ticks away. */
    c->step_high = 0u;
    if (e->latched || e->en_wait != 0u) {
        return;
    }
    if (c->dir_wait != 0u) {
        c->dir_wait--;
        return;
    }
    c->acc += c->speed_m;
    if (c->acc >= ACC_ONE) {
        c->acc -= ACC_ONE;
        c->step_high = 1u;
        c->steps_emitted++;
        if (c->counted && --c->remaining == 0u) {
            halt_channel(c);       /* speed is zero on the last step */
            log_event(e, EV_DONE, n, c->steps_emitted);
        }
    }
}

void step_tick(step_engine_t *e)
{
    e->ticks++;
    if (e->en_wait != 0u) {
        e->en_wait--;
    }
    for (unsigned i = 0; i < STEP_CHANNELS; i++) {
        channel_tick(e, i);
    }
    /* Liveness: every channel must have run. */
    for (unsigned i = 0; i < STEP_CHANNELS; i++) {
        step_channel_t *c = &e->ch[i];

        c->missed = (c->heartbeat == c->seen) ? c->missed + 1u : 0u;
        c->seen = c->heartbeat;
        if (c->missed >= STEP_HEALTH_TICKS && !e->health_fault) {
            e->health_fault = true;
            log_event(e, EV_HEALTH, i, c->missed);
            inhibit_locked(e);
        }
    }
    if (e->latched) {
        /* Also lowers a frozen channel's STEP line after its full pulse. */
        for (unsigned i = 0; i < STEP_CHANNELS; i++) {
            if (e->ch[i].frozen) {
                e->ch[i].step_high = 0u;
            }
        }
        if (!e->ch[STEP_L].step_high && !e->ch[STEP_R].step_high) {
            e->enabled = false;    /* safe state: driver outputs off */
        }
    }
}

void step_snapshot(const step_engine_t *e, uint32_t out[STEP_CHANNELS])
{
    uint32_t key = step_port_lock();
    out[STEP_L] = e->ch[STEP_L].steps_emitted;
    out[STEP_R] = e->ch[STEP_R].steps_emitted;
    step_port_unlock(key);
}

bool step_pop_event(step_engine_t *e, step_event_t *out)
{
    bool got;
    uint32_t key = step_port_lock();

    got = e->ev_count != 0u;
    if (got) {
        *out = e->ev[e->ev_head];
        e->ev_head = (e->ev_head + 1u) % STEP_EVENTS;
        e->ev_count--;
    }
    step_port_unlock(key);
    return got;
}

void step_freeze(step_engine_t *e, unsigned ch, bool frozen)
{
    if (ch < STEP_CHANNELS) {
        e->ch[ch].frozen = (uint8_t)frozen;
    }
}
