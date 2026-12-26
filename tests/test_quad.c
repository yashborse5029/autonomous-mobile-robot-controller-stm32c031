#define _POSIX_C_SOURCE 200809L
#include "quad.h"
#include <inttypes.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <string.h>

static unsigned long g_checks, g_fail;
#define CHECK(x) do { g_checks++; if (!(x)) { g_fail++; \
    if (g_fail <= 20u) printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)

static const uint8_t FWD[4] = { 0u, 1u, 3u, 2u };
typedef struct { quad_ch_t c; unsigned i; uint32_t t; } sim_t;

static void sim_init(sim_t *s, int32_t pos)
{
    memset(s, 0, sizeof *s);
    quad_init(&s->c, FWD[0], pos, 0u);
}
/* n counts (negative = backward), one every dt us, polling like the firmware */
static void turn(sim_t *s, int n, uint32_t dt)
{
    int dir = n < 0 ? -1 : 1;
    for (int k = 0; k < n * dir; k++) {
        s->i = (s->i + (unsigned)(dir + 4)) % 4u;
        s->t += dt;
        quad_on_sample(&s->c, FWD[s->i], s->t);
        quad_update(&s->c, s->t);
    }
}
static void wait_us(sim_t *s, uint32_t us)
{
    for (uint32_t k = 0; k < us / 10000u; k++) { s->t += 10000u; quad_update(&s->c, s->t); }
}
static int32_t pos(const sim_t *s) { return quad_read(&s->c).position; }

static void test_table(void)          /* M2.1, M2.2, M2.6 */
{
    static const int want[4][4] = {
        { 0, 1, -1, 2 }, { -1, 0, 2, 1 }, { 1, 2, 0, -1 }, { 2, -1, 1, 0 } };
    printf("M2.1 table: prev next result (2 = invalid)\n");
    for (uint8_t p = 0; p < 4u; p++) {
        for (uint8_t n = 0; n < 4u; n++) {
            quad_ch_t c;
            quad_init(&c, p, 100, 0u);
            quad_on_sample(&c, n, 5u);
            quad_snapshot_t s = quad_read(&c);
            int r = quad_step(p, n);
            printf("  %u%u %u%u %2d  pos=%" PRId32 " invalid=%" PRIu32 "\n", p >> 1, p & 1u,
                   n >> 1, n & 1u, r, s.position, s.invalid_count);
            CHECK(r == want[p][n]);
            CHECK(s.position == 100 + (r == 2 ? 0 : r));
            CHECK(s.invalid_count == (r == 2 ? 1u : 0u));
        }
    }
    sim_t s; sim_init(&s, 0);
    for (int k = 0; k < 1000; k++) {   /* reversal between adjacent states */
        turn(&s, 1, 100u);  CHECK(pos(&s) == 1);
        turn(&s, -1, 100u); CHECK(pos(&s) == 0);
    }
    CHECK(quad_read(&s.c).invalid_count == 0u);
    printf("M2.6 1000 reversals: net position %" PRId32 "\n", pos(&s));
}

static void test_limits(void)         /* M2.3 */
{
    sim_t s; sim_init(&s, INT32_MAX - 2);
    int32_t mark = pos(&s);
    turn(&s, 6, 1000u);
    CHECK(pos(&s) == INT32_MIN + 3 && quad_delta(&s.c, mark) == 6);
    printf("M2.3 up:   %" PRId32 " -> %" PRId32 " delta=%" PRId32 "\n", mark, pos(&s), quad_delta(&s.c, mark));
    sim_init(&s, INT32_MIN + 2);
    mark = pos(&s);
    turn(&s, -6, 1000u);
    CHECK(pos(&s) == INT32_MAX - 3 && quad_delta(&s.c, mark) == -6);
    printf("M2.3 down: %" PRId32 " -> %" PRId32 " delta=%" PRId32 "\n", mark, pos(&s), quad_delta(&s.c, mark));
}

static void test_velocity_and_faults(void)   /* velocity, ENC_FAULT, M2.7 */
{
    sim_t l, r; int32_t v = 0;
    sim_init(&l, 0); sim_init(&r, 0);
    quad_set_motor(&l.c, true, 0u); quad_set_motor(&r.c, true, 0u);
    turn(&l, 80, 5000u);                       /* 200 counts/s */
    CHECK(quad_velocity(&l.c, &v) && v == 200);
    turn(&l, -80, 5000u);
    CHECK(quad_velocity(&l.c, &v) && v == -200);
    wait_us(&l, 500000u);
    CHECK(!quad_velocity(&l.c, &v));
    for (int k = 0; k < 4; k++) { l.i = (l.i + 2u) % 4u; quad_on_sample(&l.c, FWD[l.i], l.t); }
    quad_update(&l.c, l.t);
    CHECK(!(l.c.faults & ENC_FAULT));
    l.i = (l.i + 2u) % 4u; quad_on_sample(&l.c, FWD[l.i], l.t); quad_update(&l.c, l.t);
    CHECK(l.c.faults & ENC_FAULT);
    turn(&r, 20, 5000u);
    CHECK(r.c.faults == 0u && pos(&r) == 20 && quad_read(&r.c).invalid_count == 0u);
    printf("M2.7 left faults=%" PRIu32 ", right faults=%" PRIu32 "\n", l.c.faults, r.c.faults);
}

static void test_motion(void)         /* M2.8 */
{
    sim_t s; sim_init(&s, 0);
    wait_us(&s, 300000u);                      /* idle and armed */
    turn(&s, 1, 100u); turn(&s, -1, 100u);     /* bounce */
    CHECK(s.c.faults == 0u);
    uint32_t t0 = s.t;
    turn(&s, 3, 33000u);                       /* about 30 counts/s */
    CHECK(s.c.faults == ENC_UNEXPECTED_MOTION && s.t - t0 <= 100000u);
    printf("M2.8 inhibited: raised %" PRIu32 " us after motion began\n", s.c.t_motion_us - t0);

    sim_init(&s, 0);
    quad_set_motor(&s.c, true, s.t);
    turn(&s, 200, 5000u);                      /* legitimate motion */
    CHECK(s.c.faults == 0u);
    quad_set_motor(&s.c, false, s.t);
    turn(&s, 10, 15000u);                      /* coasting inside the grace time */
    CHECK(s.c.faults == 0u);
    wait_us(&s, 300000u);
    CHECK(s.c.faults == 0u);
    turn(&s, 3, 10000u);
    CHECK(s.c.faults == ENC_UNEXPECTED_MOTION);
    printf("M2.8 moving and grace period: no false alarm\n");
}

static void vcd_bounce(void)
{
    FILE *f = fopen("evidence/bounce.vcd", "w");
    CHECK(f != NULL);
    if (!f) return;
    fputs("$timescale 1us $end\n$scope module enc $end\n$var wire 1 a A $end\n"
          "$var wire 1 b B $end\n$var reg 8 p position $end\n$upscope $end\n"
          "$enddefinitions $end\n", f);
    quad_ch_t c; quad_init(&c, 0u, 0, 0u);
    uint32_t t = 0u;
    uint8_t prev = 0u;
    for (int edge = 0; edge < 12; edge++) {
        uint8_t next = FWD[(edge + 1) % 4];
        uint8_t seq[5] = { next, prev, next, prev, next };    /* contact chatter */
        for (int k = 0; k < 5; k++) {
            t += (k == 0) ? 2000u : 50u;
            quad_on_sample(&c, seq[k], t);
            fprintf(f, "#%" PRIu32 "\n%ua\n%ub\nb", t, seq[k] >> 1, seq[k] & 1u);
            for (int bit = 7; bit >= 0; bit--)
                fputc((quad_read(&c).position >> bit) & 1 ? '1' : '0', f);
            fputs(" p\n", f);
        }
        prev = next;
    }
    fclose(f);
    CHECK(quad_read(&c).position == 12 && quad_read(&c).invalid_count == 0u);
    printf("bounce: 12 real counts with chatter -> position %" PRId32 ", invalid %" PRIu32 "\n",
           quad_read(&c).position, quad_read(&c).invalid_count);
}

/* ---- M2.4 --------------------------------------------------------------- */
static quad_ch_t g_c;
static uint32_t g_n, g_at, g_burst, g_armed;
static void advance(void)          /* invariant: time == position * 7 */
{
    g_n++;
    quad_on_sample(&g_c, FWD[g_n % 4u], g_n * 7u);
}
void quad_test_hook(uint32_t i)
{
    if (g_armed && i == g_at) {
        g_armed = 0u;
        for (uint32_t k = 0; k < g_burst; k++) advance();
    }
}
static atomic_bool g_stop;
static void *writer(void *a)
{
    (void)a;
    while (!atomic_load(&g_stop)) advance();
    return NULL;
}
static void test_torn(void)
{
    unsigned long torn = 0, reads = 0, changes = 0;
    int32_t last = 0;
    quad_init(&g_c, 0u, 0, 0u);
    advance();
    for (uint32_t i = 0; i < 1000000u; i++) {
        g_at = i % 4u; g_burst = (i / 4u) % 4u; g_armed = 1u;
        quad_snapshot_t s = quad_read(&g_c);
        if (s.t_edge_us != (uint32_t)s.position * 7u) torn++;
    }
    printf("M2.4 forced: 1000000 interrupted reads, torn=%lu\n", torn);
    CHECK(torn == 0u);
    g_armed = 0u; torn = 0;
    pthread_t th;
    CHECK(pthread_create(&th, NULL, writer, NULL) == 0);
    while (reads < 2000000u || changes < 500u) {
        quad_snapshot_t s = quad_read(&g_c);
        reads++;
        if (s.t_edge_us != (uint32_t)s.position * 7u) torn++;
        if (s.position != last) { changes++; last = s.position; }
        if ((reads & 0x3FFu) == 0u) sched_yield();
    }
    atomic_store(&g_stop, true);
    pthread_join(th, NULL);
    CHECK(torn == 0u);
    printf("M2.4 threads: %lu reads, %lu updates seen, torn=%lu\n", reads, changes, torn);
}

int main(void)
{
    test_table();
    test_limits();
    test_velocity_and_faults();
    test_motion();
    vcd_bounce();
    test_torn();
    printf("checks=%lu failures=%lu\n", g_checks, g_fail);
    return g_fail != 0u;
}
