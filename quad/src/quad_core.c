/* quad_core.c - hardware independent decoder. */
#include "quad.h"
#include <string.h>

#ifdef ENC_TEST_HOOKS
void quad_test_hook(uint32_t word_index);
#define HOOK(i) quad_test_hook(i)
#else
#define HOOK(i) ((void)0)
#endif

/* state = (A << 1) | B ; index = (previous << 2) | next
 * forward order: 00 -> 01 -> 11 -> 10 -> 00 */
static const int8_t table[16] = {
    /* from 00 */  0, +1, -1,  QUAD_INVALID,
    /* from 01 */ -1,  0,  QUAD_INVALID, +1,
    /* from 10 */ +1,  QUAD_INVALID,  0, -1,
    /* from 11 */  QUAD_INVALID, -1, +1,  0
};

int quad_step(uint8_t prev_ab, uint8_t next_ab)
{
    return table[((prev_ab & 3u) << 2) | (next_ab & 3u)];
}

/* Signed difference that stays correct across the 32-bit counter limit. */
static int32_t diff(uint32_t a, uint32_t b)
{
    uint32_t u = a - b;
    int32_t s;
    memcpy(&s, &u, sizeof s);
    return s;
}

/* Double buffer: write the inactive half, then publish the sequence number. */
static void publish(quad_ch_t *c)
{
    uint32_t next = atomic_load_explicit(&c->seq, memory_order_relaxed) + 1u;
    uint32_t w[4] = { c->position, c->t_edge_us, c->invalid_count, (uint32_t)c->direction };

    atomic_thread_fence(memory_order_release);
    for (uint32_t i = 0; i < 4u; i++) {
        atomic_store_explicit(&c->word[next & 1u][i], w[i], memory_order_relaxed);
    }
    atomic_store_explicit(&c->seq, next, memory_order_release);
}

quad_snapshot_t quad_read(const quad_ch_t *c)
{
    quad_ch_t *m = (quad_ch_t *)c; /* C11 atomic_load wants non-const */
    uint32_t w[4], before, after;
    quad_snapshot_t s;

    do {
        before = atomic_load_explicit(&m->seq, memory_order_acquire);
        for (uint32_t i = 0; i < 4u; i++) {
            w[i] = atomic_load_explicit(&m->word[before & 1u][i], memory_order_relaxed);
            HOOK(i);
        }
        atomic_thread_fence(memory_order_acquire);
        after = atomic_load_explicit(&m->seq, memory_order_relaxed);
    } while (before != after);

    s.position = diff(w[0], 0u);
    s.t_edge_us = w[1];
    s.invalid_count = w[2];
    s.direction = diff(w[3], 0u);
    return s;
}

void quad_init(quad_ch_t *c, uint8_t ab, int32_t position, uint32_t now_us)
{
    memset(c, 0, sizeof *c);
    c->ab = ab & 3u;
    c->position = (uint32_t)position;
    c->t_edge_us = now_us;
    c->stop_us = now_us;
    c->vel_t0 = now_us;
    c->inv_t0 = now_us;
    c->vel_mark = position;
    publish(c);
}

void quad_on_sample(quad_ch_t *c, uint8_t ab, uint32_t now_us)
{
    int step = quad_step(c->ab, ab);

    c->ab = ab & 3u;
    if (step == 0) {
        return;
    }
    if (step == QUAD_INVALID) {
        c->invalid_count++;          /* position is deliberately untouched */
    } else {
        c->position += (uint32_t)step;
        c->direction = step;
        c->t_edge_us = now_us;
    }
    publish(c);
}

int32_t quad_delta(const quad_ch_t *c, int32_t mark)
{
    return diff((uint32_t)quad_read(c).position, (uint32_t)mark);
}

void quad_set_motor(quad_ch_t *c, bool moving, uint32_t now_us)
{
    if (c->moving && !moving) {
        c->stop_us = now_us;         /* grace period starts */
    }
    if (moving) {
        c->armed = false;
    }
    c->moving = moving;
}

void quad_update(quad_ch_t *c, uint32_t now_us)
{
    quad_snapshot_t s = quad_read(c);

    if ((uint32_t)(now_us - c->vel_t0) >= ENC_VEL_WINDOW_US) {
        int32_t d = diff((uint32_t)s.position, (uint32_t)c->vel_mark);
        uint32_t ms = (now_us - c->vel_t0) / 1000u;

        c->vel_known = d >= ENC_VEL_MIN_COUNTS || d <= -ENC_VEL_MIN_COUNTS;
        c->vel_cps = c->vel_known ? (int32_t)(((int64_t)d * 1000) / (int32_t)ms) : 0;
        c->vel_mark = s.position;
        c->vel_t0 = now_us;
    }

    if ((uint32_t)(now_us - c->inv_t0) >= ENC_FAULT_WINDOW_US) {
        c->inv_t0 = now_us;
        c->inv_mark = s.invalid_count;
    }
    if (s.invalid_count - c->inv_mark > ENC_FAULT_MAX_INVALID && !(c->faults & ENC_FAULT)) {
        c->faults |= ENC_FAULT;
        c->t_fault_us = now_us;
    }

    if (!c->moving) {
        if (!c->armed) {
            if ((uint32_t)(now_us - c->stop_us) >= ENC_STOP_GRACE_US) {
                c->armed = true;
                c->idle_mark = s.position;
            }
        } else {
            int32_t d = diff((uint32_t)s.position, (uint32_t)c->idle_mark);

            if ((d >= ENC_UNEXPECTED_COUNTS || d <= -ENC_UNEXPECTED_COUNTS) &&
                !(c->faults & ENC_UNEXPECTED_MOTION)) {
                c->faults |= ENC_UNEXPECTED_MOTION;
                c->t_motion_us = now_us;
            }
        }
    }
}

bool quad_velocity(const quad_ch_t *c, int32_t *counts_per_s)
{
    if (c->vel_known) {
        *counts_per_s = c->vel_cps;
    }
    return c->vel_known;
}

void quad_clear_faults(quad_ch_t *c)
{
    c->faults = 0u;
    c->armed = false;
    c->inv_mark = quad_read(c).invalid_count;
}
