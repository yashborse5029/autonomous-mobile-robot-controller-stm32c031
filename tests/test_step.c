#include "step.h"
#include <stdio.h>
#include <stdlib.h>

static unsigned long g_checks, g_fail;
#define CHECK(x) do { g_checks++; if (!(x)) { g_fail++; \
    if (g_fail <= 20u) printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)

uint32_t step_port_lock(void) { return 0u; }
void step_port_unlock(uint32_t k) { (void)k; }

/* Pin monitor: checks pulse width and DIR timing on every single tick. */
typedef struct {
    step_engine_t e;
    int step[2], dir[2];
    uint32_t high[2], low[2], rises[2], last_rise[2], since_dir[2];
    unsigned long runt, dir_bad;
} sim_t;

static void sim_init(sim_t *s)
{
    step_init(&s->e);
    for (int i = 0; i < 2; i++) {
        s->step[i] = 0; s->dir[i] = 1; s->high[i] = 0; s->low[i] = 100;
        s->rises[i] = 0; s->last_rise[i] = 0; s->since_dir[i] = 100;
    }
    s->runt = s->dir_bad = 0;
}
static void run(sim_t *s, uint32_t ticks)
{
    while (ticks--) {
        step_tick(&s->e);
        for (int i = 0; i < 2; i++) {
            int st = s->e.ch[i].step_high, d = s->e.ch[i].dir;
            s->since_dir[i]++;
            if (d != s->dir[i]) {
                if (st || s->step[i] || s->low[i] < 1u || s->e.ch[i].speed_m != 0u) s->dir_bad++;
                s->since_dir[i] = 0;
            }
            if (st && !s->step[i]) {
                if (s->low[i] < 1u || s->since_dir[i] < 1u) s->dir_bad++;
                s->rises[i]++; s->last_rise[i] = s->e.ticks; s->high[i] = 0;
            }
            if (!st && s->step[i]) { if (s->high[i] < 1u) s->runt++; s->low[i] = 0; }
            if (st) s->high[i]++; else s->low[i]++;
            if (s->high[i] > 1u && st) s->runt++;    /* high must be exactly 1 tick */
            s->step[i] = st; s->dir[i] = d;
        }
    }
}
static void send(sim_t *s, unsigned ch, int32_t v, uint32_t a, uint32_t n, uint32_t ttl)
{
    static uint32_t seq;
    step_cmd_t c = { ++seq, s->e.epoch, v, a, n, ttl };
    CHECK(step_submit(&s->e, ch, &c));
    step_dispatch(&s->e);
}
#define MS(x) ((x) * (STEP_TICK_HZ / 1000u))

static void test_speeds(void)            /* M3.2 */
{
    sim_t s; sim_init(&s);
    send(&s, STEP_L, 800, 20000, 0, 600000); send(&s, STEP_R, 300, 20000, 0, 600000);
    run(&s, MS(500));
    uint32_t l = s.rises[0], r = s.rises[1];
    run(&s, MS(10000));
    l = s.rises[0] - l; r = s.rises[1] - r;
    printf("M3.2 10 s: L=%u (8000) R=%u (3000) ratio=%u.%02u\n", (unsigned)l, (unsigned)r,
           (unsigned)(l / r), (unsigned)(l * 100u / r % 100u));
    CHECK(l >= 7999u && l <= 8001u && r >= 2999u && r <= 3001u);
}
static void test_counted(void)           /* M3.3 */
{
    static const uint32_t n[] = { 1, 2, 3, 10, 200, 400, 1000, 5000 };
    static const uint32_t a[] = { 100, 2000, 20000 };
    for (size_t j = 0; j < 3; j++) {
        for (size_t i = 0; i < sizeof n / sizeof n[0]; i++) {
            sim_t s; sim_init(&s);
            send(&s, STEP_L, 2000, a[j], n[i], 600000);
            run(&s, MS(120000));
            CHECK(s.rises[0] == n[i] && s.e.ch[0].speed_m == 0u && s.rises[1] == 0u);
        }
    }
    sim_t s; sim_init(&s);
    send(&s, STEP_L, -800, 2000, 400, 5000);
    run(&s, MS(3000));
    CHECK(s.rises[0] == 400u && s.e.ch[0].dir == 0u);
    printf("M3.3 counted moves of 1..5000 steps emit exactly N and stop\n");
}
static void test_ttl(void)               /* M3.4 */
{
    sim_t s; sim_init(&s);
    send(&s, STEP_L, 800, 2000, 0, 1000);
    run(&s, MS(1000) - 1u);
    uint32_t v = s.e.ch[0].speed_m;
    CHECK(v == 800000u);
    run(&s, 1u + STEP_PROFILE_DIV);
    CHECK(s.e.ch[0].speed_m < v);
    run(&s, MS(500));
    CHECK(s.e.ch[0].speed_m == 0u);
    printf("M3.4 deceleration began within TTL + one 1 ms profile tick\n");
    send(&s, STEP_L, 800, 2000, 0, 0);
    CHECK(s.e.invalid_rejects == 1u && s.e.ch[0].goal_sps == 0u);
}
static void test_inhibit(void)           /* M3.5, M3.9 */
{
    unsigned long late = 0, stuck = 0;
    for (uint32_t at = 0; at < 4000u; at++) {
        sim_t s; sim_init(&s);
        send(&s, STEP_L, 2000, 20000, 0, 5000); send(&s, STEP_R, 700, 20000, 0, 5000);
        run(&s, MS(200) + at);
        step_inhibit(&s.e);
        uint32_t r0 = s.rises[0], r1 = s.rises[1];
        run(&s, 1u);
        if (s.e.ch[0].step_high || s.e.ch[1].step_high || s.e.enabled) stuck++;
        run(&s, MS(20));
        if (s.rises[0] != r0 || s.rises[1] != r1) late++;
        CHECK(s.runt == 0u);
    }
    CHECK(late == 0u && stuck == 0u);
    printf("M3.5 inhibit at 4000 phases: new pulses=%lu, lines not low after 1 tick=%lu\n", late, stuck);
}
static void test_stale(void)             /* M3.6 */
{
    sim_t s; sim_init(&s);
    for (int i = 0; i < 5; i++) {
        step_cmd_t c = { 100u + (uint32_t)i, s.e.epoch, 800, 2000, 0, 5000 };
        CHECK(step_submit(&s.e, (unsigned)(i & 1), &c));
    }
    step_inhibit(&s.e);
    CHECK(step_clear(&s.e));
    step_dispatch(&s.e);
    run(&s, MS(1000));
    CHECK(s.e.stale_rejects == 5u && s.rises[0] == 0u && s.rises[1] == 0u && !s.e.enabled);
    printf("M3.6 stale rejects=%u, pulses L=%u R=%u\n", (unsigned)s.e.stale_rejects,
           (unsigned)s.rises[0], (unsigned)s.rises[1]);
    step_inhibit(&s.e);
    send(&s, STEP_L, 800, 2000, 0, 5000);
    CHECK(s.e.inhibit_rejects == 1u);
}
static void test_dir(void)               /* M3.7 */
{
    sim_t s; sim_init(&s);
    for (int i = 0; i < 200; i++) {
        send(&s, STEP_L, (i & 1) ? -900 : 900, 20000, 0, 5000);
        send(&s, STEP_R, (i & 1) ? 400 : -400, 5000, 0, 5000);
        run(&s, MS(20) + (uint32_t)(i * 7 % 41));
    }
    CHECK(s.dir_bad == 0u && s.runt == 0u && s.rises[0] > 100u);
    printf("M3.7 200 reversals: DIR violations=%lu runt=%lu\n", s.dir_bad, s.runt);
}
static void test_freeze(void)            /* M3.8 */
{
    for (unsigned ch = 0; ch < 2u; ch++) {
        for (uint32_t at = 0; at < 200u; at++) {
            sim_t s; sim_init(&s);
            send(&s, STEP_L, 2000, 20000, 0, 5000); send(&s, STEP_R, 2000, 20000, 0, 5000);
            run(&s, MS(200) + at);
            step_freeze(&s.e, ch, true);
            run(&s, STEP_HEALTH_TICKS + 1u);
            uint32_t r0 = s.rises[0], r1 = s.rises[1];
            CHECK(s.e.latched && s.e.health_fault && !s.e.enabled);
            CHECK(!s.e.ch[0].step_high && !s.e.ch[1].step_high);
            run(&s, MS(20));
            CHECK(s.rises[0] == r0 && s.rises[1] == r1);
            CHECK(!step_clear(&s.e));
            step_freeze(&s.e, ch, false);
            run(&s, 2u);
            CHECK(step_clear(&s.e));
            run(&s, MS(100));
            CHECK(s.rises[0] == r0 && s.rises[1] == r1);   /* stays still */
        }
    }
    printf("M3.8 freeze of L or R: both silent within %u ticks (%u us)\n",
           STEP_HEALTH_TICKS + 1u, (STEP_HEALTH_TICKS + 1u) * (1000000u / STEP_TICK_HZ));
}
static void test_random(void)            /* M3.9 */
{
    sim_t s; sim_init(&s); srand(1);
    for (int i = 0; i < 20000; i++) {
        int r = rand() % 20;
        if (r == 0) step_inhibit(&s.e);
        else if (r < 3) (void)step_clear(&s.e);
        else send(&s, (unsigned)(rand() % 2), rand() % 4001 - 2000, 1u + (uint32_t)rand() % 20000u,
                  (rand() % 4) ? 0u : 1u + (uint32_t)rand() % 50u, 1u + (uint32_t)rand() % 100u);
        run(&s, 1u + (uint32_t)rand() % 400u);
    }
    CHECK(s.runt == 0u && s.dir_bad == 0u);
    printf("M3.9 random stress, %u ticks: runt=%lu DIR violations=%lu\n",
           (unsigned)s.e.ticks, s.runt, s.dir_bad);
}
int main(void)
{
    test_speeds(); test_counted(); test_ttl(); test_inhibit();
    test_stale(); test_dir(); test_freeze(); test_random();
    printf("checks=%lu failures=%lu\n", g_checks, g_fail);
    return g_fail != 0u;
}
