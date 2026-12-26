/* echo_sentinel_core.c - hardware independent part of ECHO SENTINEL. */
#include "echo_sentinel.h"
#include <string.h>

/* Host tests define this to inject a "preemption" in the middle of a copy. */
#ifdef ES_TEST_HOOKS
void es_test_hook(uint32_t word_index);
#define ES_HOOK(i) es_test_hook(i)
#else
#define ES_HOOK(i) ((void)0)
#endif

/* mm = us * 343 m/s / 2, rounded half up. Saturates to avoid overflow. */
uint32_t es_us_to_mm(uint32_t echo_us)
{
    if (echo_us > 1000000u) {
        echo_us = 1000000u;
    }
    return (echo_us * 343u + 1000u) / 2000u;
}

void es_exchange_publish(es_exchange_t *x, const es_snapshot_t *s)
{
    uint32_t w[ES_SNAP_WORDS];
    uint32_t next = atomic_load_explicit(&x->seq, memory_order_relaxed) + 1u;

    memcpy(w, s, sizeof w);
    atomic_thread_fence(memory_order_release);
    for (uint32_t i = 0; i < ES_SNAP_WORDS; i++) {
        atomic_store_explicit(&x->word[next & 1u][i], w[i], memory_order_relaxed);
    }
    atomic_store_explicit(&x->seq, next, memory_order_release);
}

void es_exchange_read(const es_exchange_t *x, es_snapshot_t *out)
{
    /* const is cast away only because C11 atomic_load takes a non-const pointer. */
    es_exchange_t *m = (es_exchange_t *)x;
    uint32_t w[ES_SNAP_WORDS];
    uint32_t before, after;

    do {
        before = atomic_load_explicit(&m->seq, memory_order_acquire);
        for (uint32_t i = 0; i < ES_SNAP_WORDS; i++) {
            w[i] = atomic_load_explicit(&m->word[before & 1u][i], memory_order_relaxed);
            ES_HOOK(i);
        }
        atomic_thread_fence(memory_order_acquire);
        after = atomic_load_explicit(&m->seq, memory_order_relaxed);
    } while (before != after);

    memcpy(out, w, sizeof w);
}

void es_init(es_ctx_t *c)
{
    memset(c, 0, sizeof *c);
    c->state = ES_IDLE;
    c->cur.status = ES_NO_DATA;
    es_exchange_publish(&c->xch, &c->cur);
}

bool es_trig_level(const es_ctx_t *c)
{
    return c->state == ES_TRIGGERING;
}

static void fail(es_ctx_t *c, es_status_t why)
{
    c->error = why;
    c->state = ES_ERROR;
}

bool es_start(es_ctx_t *c, uint32_t now_us, bool echo_high)
{
    if (c->state != ES_IDLE) {
        return false;
    }
    if (echo_high) {
        fail(c, ES_STUCK_HIGH);
        return false;
    }
    c->trig_us = now_us;
    c->state = ES_TRIGGERING;
    return true;
}

/* All elapsed times are unsigned differences, so counter wrap is harmless. */
void es_service(es_ctx_t *c, uint32_t now_us)
{
    switch (c->state) {
    case ES_TRIGGERING:
        if ((uint32_t)(now_us - c->trig_us) >= ES_TRIG_US) {
            c->wait_us = now_us;
            c->state = ES_WAIT_RISE;
        }
        break;
    case ES_WAIT_RISE:
        if ((uint32_t)(now_us - c->wait_us) > ES_RISE_TIMEOUT_US) {
            fail(c, ES_STUCK_LOW);
        }
        break;
    case ES_WAIT_FALL:
        if ((uint32_t)(now_us - c->rise_us) > ES_FALL_TIMEOUT_US) {
            fail(c, ES_NO_ECHO_TIMEOUT);
        }
        break;
    default:
        break;
    }
}

void es_on_edge(es_ctx_t *c, uint32_t now_us, bool rising)
{
    es_service(c, now_us); /* a late edge must lose against its timeout */

    if (c->state == ES_WAIT_RISE && rising) {
        c->rise_us = now_us;
        c->state = ES_WAIT_FALL;
    } else if (c->state == ES_WAIT_FALL && !rising) {
        c->fall_us = now_us;
        c->state = ES_COMPLETE;
    } else {
        c->spurious_edges++;
    }
}

static uint32_t median(const uint32_t *v, uint32_t n)
{
    uint32_t s[ES_MEDIAN_N];

    for (uint32_t i = 0; i < n; i++) {
        uint32_t x = v[i];
        uint32_t j = i;
        while (j > 0u && s[j - 1u] > x) {
            s[j] = s[j - 1u];
            j--;
        }
        s[j] = x;
    }
    return s[(n - 1u) / 2u]; /* even n: the NEARER of the two middle values */
}

static void flush_window(es_ctx_t *c)
{
    c->win_count = 0u;
    c->win_next = 0u;
    c->gate_rejects = 0u;
}

static void accept_invalid(es_ctx_t *c, es_status_t why)
{
    c->valid_streak = 0u;
    if (c->fault) {
        flush_window(c);
    }
    if (c->cur.invalid_streak < UINT32_MAX) {
        c->cur.invalid_streak++;
    }
    if (c->cur.invalid_streak >= ES_FAULT_STREAK) {
        c->fault = true;
        c->cur.has_value = 0u; /* history before a fault is dead */
        flush_window(c);
    }
    c->cur.status = c->fault ? ES_SENSOR_FAULT : why;
}

static void accept_echo(es_ctx_t *c, uint32_t mm, uint32_t t_us)
{
    uint32_t dt = t_us - c->cur.t_capture_us;
    uint32_t gap = t_us - c->last_echo_us;
    uint32_t med;

    c->last_echo_us = t_us;
    c->cur.invalid_streak = 0u;
    if (c->fault) {
        if (++c->valid_streak < ES_RECOVER_STREAK) {
            c->cur.status = ES_SENSOR_FAULT;
        } else {
            c->fault = false;
        }
    }
    /* Old history must not be mixed with new data. */
    if (!c->fault && c->cur.has_value != 0u && gap > ES_HISTORY_US) {
        flush_window(c);
        c->cur.has_value = 0u;
    }

    c->win[c->win_next] = mm;
    c->win_next = (c->win_next + 1u) % ES_MEDIAN_N;
    if (c->win_count < ES_MEDIAN_N) {
        c->win_count++;
    }
    if (c->fault) {
        return;
    }
    if (c->win_count < ES_MIN_FILL) {
        c->cur.status = ES_NO_DATA;
        return;
    }

    med = median(c->win, c->win_count);
    /* A sample far from its neighbours is reported, and refreshes nothing. */
    if (c->cur.has_value != 0u &&
        ((mm > med) ? mm - med : med - mm) > ES_SPIKE_MM) {
        c->cur.status = ES_OUTLIER_REJECTED;
        return;
    }
    if (c->cur.has_value != 0u) {
        uint32_t last = c->cur.distance_mm;
        uint32_t jump = (med > last) ? med - last : last - med;
        uint32_t limit = ES_SLEW_MARGIN_MM + (dt * ES_SLEW_MM_PER_MS) / 1000u;

        if (jump > limit && ++c->gate_rejects < ES_GATE_CONFIRM) {
            c->cur.status = ES_OUTLIER_REJECTED;
            return;
        }
    }
    c->gate_rejects = 0u;
    c->cur.distance_mm = med;
    c->cur.t_capture_us = t_us;
    c->cur.has_value = 1u;
    c->cur.status = ES_OK;
}

bool es_process(es_ctx_t *c)
{
    es_state_t st = c->state;

    if (st != ES_COMPLETE && st != ES_ERROR) {
        return false;
    }
    /* In COMPLETE/ERROR the ISR side never touches these fields. */
    if (st == ES_ERROR) {
        c->cur.raw_mm = 0u;
        accept_invalid(c, c->error);
    } else {
        uint32_t mm = es_us_to_mm(c->fall_us - c->rise_us);
        c->cur.raw_mm = mm;
        if (mm < ES_MIN_MM || mm > ES_MAX_MM) {
            accept_invalid(c, ES_OUT_OF_RANGE);
        } else {
            accept_echo(c, mm, c->fall_us);
        }
    }
    c->cur.seq++;
    es_exchange_publish(&c->xch, &c->cur);
    c->state = ES_IDLE;
    return true;
}

es_reading_t es_read(es_ctx_t *c, es_clock_fn clock)
{
    es_snapshot_t s;
    es_reading_t r;
    bool stale = false;

    es_exchange_read(&c->xch, &s);
    uint32_t now = clock(); /* AFTER the snapshot, so age cannot go negative */

    r.distance_mm = s.distance_mm;
    r.raw_mm = s.raw_mm;
    r.seq = s.seq;
    r.t_capture_us = s.t_capture_us;
    r.last_cycle = (es_status_t)s.status;
    r.age_us = (s.has_value != 0u) ? now - s.t_capture_us : UINT32_MAX;

    if (s.has_value != 0u) {
        /* Latch, so a dead producer cannot look fresh again after 2^32 us. */
        stale = r.age_us > ES_STALE_US ||
                atomic_load_explicit(&c->stale_latch, memory_order_relaxed) == s.seq;
        if (stale) {
            atomic_store_explicit(&c->stale_latch, s.seq, memory_order_relaxed);
        }
    }

    if (s.status == ES_SENSOR_FAULT) {
        r.status = ES_SENSOR_FAULT;
    } else if (stale) {
        r.status = ES_STALE;
    } else {
        r.status = (es_status_t)s.status;
    }
    r.usable = s.has_value != 0u && !stale && s.status == ES_OK;
    return r;
}

uint32_t es_age_us(es_ctx_t *c, es_clock_fn clock)
{
    return es_read(c, clock).age_us;
}

const char *es_status_name(es_status_t s)
{
    static const char *const names[] = {
        "OK", "NO_DATA", "STUCK_LOW", "NO_ECHO_TIMEOUT", "STUCK_HIGH",
        "OUT_OF_RANGE", "OUTLIER_REJECTED", "STALE", "SENSOR_FAULT"
    };
    return ((unsigned)s < sizeof names / sizeof names[0]) ? names[s] : "?";
}
