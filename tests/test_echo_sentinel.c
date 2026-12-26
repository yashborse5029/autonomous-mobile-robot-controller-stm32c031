/* Host proof harness for ECHO SENTINEL. */
#define _POSIX_C_SOURCE 200809L
#include "echo_sentinel.h"
#include <inttypes.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned long g_checks, g_fail;
#define CHECK(x) do { g_checks++; if (!(x)) { g_fail++; \
    if (g_fail <= 20u) printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); } } while (0)

static uint32_t g_now;
static uint32_t fake_clock(void) { return g_now; }

/* ---- VCD ---------------------------------------------------------------- */
static FILE *g_vcd;
static uint64_t g_vt;
static void bits(uint32_t v, char id)
{
    fputc('b', g_vcd);
    for (int i = 15; i >= 0; i--) fputc((v >> i) & 1u ? '1' : '0', g_vcd);
    fprintf(g_vcd, " %c\n", id);
}
static void vcd(es_ctx_t *c, uint32_t dt, int echo)
{
    if (!g_vcd) return;
    g_vt += dt;
    fprintf(g_vcd, "#%" PRIu64 "\n%dT\n%dE\n", g_vt, es_trig_level(c) ? 1 : 0, echo);
    bits((uint32_t)c->state, 'S');
    bits(c->cur.status, 'Q');
    bits(c->cur.distance_mm, 'D');
}

/* ---- one complete measurement cycle ------------------------------------- */
typedef enum { ECHO_NORMAL, ECHO_NONE, ECHO_NEVER_FALLS, ECHO_STUCK } echo_t;

static void run_cycle(es_ctx_t *c, echo_t kind, uint32_t width_us)
{
    uint32_t start = g_now;
    bool started = es_start(c, g_now, kind == ECHO_STUCK);
    CHECK(started == (kind != ECHO_STUCK));
    vcd(c, 0, kind == ECHO_STUCK);
    if (kind != ECHO_STUCK) {
        g_now += ES_TRIG_US;           es_service(c, g_now);       vcd(c, ES_TRIG_US, 0);
        if (kind == ECHO_NONE) {
            g_now += ES_RISE_TIMEOUT_US + 1u; es_service(c, g_now);
            vcd(c, ES_RISE_TIMEOUT_US + 1u, 0);
        } else {
            g_now += 450u;             es_on_edge(c, g_now, true); vcd(c, 450u, 1);
            if (kind == ECHO_NEVER_FALLS) {
                g_now += ES_FALL_TIMEOUT_US + 1u; es_service(c, g_now);
                vcd(c, ES_FALL_TIMEOUT_US + 1u, 1);
            } else {
                g_now += width_us;     es_on_edge(c, g_now, false); vcd(c, width_us, 0);
            }
        }
    }
    CHECK(es_process(c));
    vcd(c, 1u, 0);
    uint32_t used = g_now - start;
    vcd(c, ES_PERIOD_US - used - 1u, 0);
    g_now = start + ES_PERIOD_US;
}

/* echo width that converts to exactly mm */
static uint32_t us_for(uint32_t mm) { return (mm * 2000u + 342u) / 343u; }
static void cycles(es_ctx_t *c, uint32_t mm, int n)
{
    for (int i = 0; i < n; i++) run_cycle(c, ECHO_NORMAL, us_for(mm));
}

/* ---- tests -------------------------------------------------------------- */
static void test_trigger_and_fsm(void)
{
    es_ctx_t c; es_init(&c);
    CHECK(es_start(&c, 1000u, false));
    CHECK(c.state == ES_TRIGGERING && es_trig_level(&c));
    CHECK(!es_start(&c, 1001u, false));             /* busy: refused          */
    es_service(&c, 1000u + ES_TRIG_US - 1u);
    CHECK(es_trig_level(&c));
    es_service(&c, 1000u + ES_TRIG_US);
    CHECK(c.state == ES_WAIT_RISE && !es_trig_level(&c));
    es_on_edge(&c, 1100u, false);                   /* wrong edge ignored     */
    CHECK(c.state == ES_WAIT_RISE && c.spurious_edges == 1u);
    es_on_edge(&c, 1500u, true);
    CHECK(c.state == ES_WAIT_FALL);
    es_on_edge(&c, 7331u, false);
    CHECK(c.state == ES_COMPLETE);
    es_on_edge(&c, 7400u, true);                    /* cannot disturb result  */
    CHECK(c.state == ES_COMPLETE && c.rise_us == 1500u);
    CHECK(es_process(&c) && c.state == ES_IDLE && !es_process(&c));
    CHECK(c.cur.raw_mm == 1000u);

    es_init(&c);                                    /* late rise loses        */
    es_start(&c, 0u, false); es_service(&c, ES_TRIG_US);
    es_on_edge(&c, ES_TRIG_US + ES_RISE_TIMEOUT_US + 1u, true);
    CHECK(c.state == ES_ERROR && c.error == ES_STUCK_LOW);
}

static void test_conversion(void)
{
    static const struct { uint32_t us, mm; } t[] = {
        {0,0}, {2,0}, {3,1}, {58,10}, {113,19}, {114,20}, {583,100}, {5831,1000},
        {11662,2000}, {23200,3979}, {23326,4000}, {23327,4001}, {38000,6517}
    };
    printf("boundary table (us -> mm)\n");
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++) {
        uint32_t got = es_us_to_mm(t[i].us);
        printf("  %5" PRIu32 " -> %4" PRIu32 " (expect %4" PRIu32 ")\n", t[i].us, got, t[i].mm);
        CHECK(got == t[i].mm);
    }
    for (uint32_t us = 0; us <= 65535u; us++) {     /* definition of rounding */
        uint64_t mm = es_us_to_mm(us), x = (uint64_t)us * 343u + 1000u;
        CHECK(2000u * mm <= x && x < 2000u * (mm + 1u));
    }
    CHECK(es_us_to_mm(UINT32_MAX) == es_us_to_mm(1000000u));
}

static void test_filter(void)
{
    es_ctx_t c; es_init(&c); g_now = 1000u;
    cycles(&c, 1000u, 2);
    CHECK(!es_read(&c, fake_clock).usable);         /* warm-up                */
    cycles(&c, 1000u, 3);
    CHECK(es_read(&c, fake_clock).usable && c.cur.distance_mm == 1000u);

    cycles(&c, 3000u, 1);                           /* single spike           */
    CHECK(c.cur.distance_mm == 1000u && c.cur.status == ES_OUTLIER_REJECTED);
    CHECK(!es_read(&c, fake_clock).usable);
    cycles(&c, 1000u, 4);

    cycles(&c, 300u, 2);                            /* real step: latency     */
    CHECK(c.cur.distance_mm == 1000u);
    cycles(&c, 300u, 1);
    CHECK(c.cur.distance_mm == 1000u && c.cur.status == ES_OUTLIER_REJECTED);
    cycles(&c, 300u, 1);
    CHECK(c.cur.distance_mm == 300u && c.cur.status == ES_OK);

    es_init(&c); g_now = 0u;                        /* smooth motion passes   */
    for (uint32_t i = 0; i < 30u; i++) {
        cycles(&c, 2000u - 60u * i, 1);
        if (i >= 2u) CHECK(c.cur.status == ES_OK);
    }
}

static void test_wrap(void)
{
    es_ctx_t c; es_init(&c);
    g_now = UINT32_MAX - 3000u;                     /* wraps inside the echo  */
    run_cycle(&c, ECHO_NORMAL, 5831u);
    CHECK(c.rise_us > c.fall_us && c.cur.raw_mm == 1000u);

    es_init(&c);
    g_now = UINT32_MAX - 130000u;                   /* wraps between samples  */
    cycles(&c, 1000u, 5);
    CHECK(c.cur.status == ES_OK);
    es_reading_t r = es_read(&c, fake_clock);
    CHECK(r.usable && r.age_us < ES_PERIOD_US);

    es_init(&c);
    es_start(&c, UINT32_MAX - 5u, false);
    es_service(&c, UINT32_MAX - 3u); CHECK(c.state == ES_TRIGGERING); /* 2 us, before wrap */
    es_service(&c, 3u);  CHECK(c.state == ES_TRIGGERING);   /* 9 us */
    es_service(&c, 6u);  CHECK(c.state == ES_WAIT_RISE);    /* 12 us */
}

static void test_stale(void)
{
    es_ctx_t c; es_init(&c); g_now = 100u;
    CHECK(es_read(&c, fake_clock).status == ES_NO_DATA);
    cycles(&c, 500u, 3);
    uint32_t t = c.cur.t_capture_us;
    g_now = t + ES_STALE_US;
    CHECK(es_read(&c, fake_clock).usable);
    g_now = t + ES_STALE_US + 1u;
    es_reading_t r = es_read(&c, fake_clock);
    CHECK(r.status == ES_STALE && !r.usable);
    g_now = t + 10u;                                /* clock wrapped right round */
    r = es_read(&c, fake_clock);
    CHECK(r.status == ES_STALE && !r.usable);
}

static void test_loose_wire(void)
{
    const echo_t kinds[] = { ECHO_NONE, ECHO_NEVER_FALLS, ECHO_STUCK };
    const es_status_t why[] = { ES_STUCK_LOW, ES_NO_ECHO_TIMEOUT, ES_STUCK_HIGH };
    for (int k = 0; k < 3; k++) {
        es_ctx_t c; es_init(&c); g_now = 0u;
        cycles(&c, 800u, 5);
        for (uint32_t i = 1; i <= ES_FAULT_STREAK; i++) {
            run_cycle(&c, kinds[k], 0u);
            CHECK(c.cur.invalid_streak == i);
            CHECK(c.cur.status == (uint32_t)(i < ES_FAULT_STREAK ? why[k] : ES_SENSOR_FAULT));
        }
        es_reading_t r = es_read(&c, fake_clock);
        CHECK(r.status == ES_SENSOR_FAULT && !r.usable);
        cycles(&c, 800u, 2);
        CHECK(!es_read(&c, fake_clock).usable);     /* not trusted yet        */
        cycles(&c, 800u, 1);
        r = es_read(&c, fake_clock);
        CHECK(r.status == ES_OK && r.usable && r.distance_mm == 800u);
    }
    es_ctx_t c; es_init(&c); g_now = 0u;            /* interrupted recovery   */
    for (uint32_t i = 0; i < ES_FAULT_STREAK; i++) run_cycle(&c, ECHO_NONE, 0u);
    cycles(&c, 800u, 2); run_cycle(&c, ECHO_NONE, 0u); cycles(&c, 800u, 2);
    CHECK(!es_read(&c, fake_clock).usable);
    cycles(&c, 800u, 1);
    CHECK(es_read(&c, fake_clock).usable);

    es_init(&c); g_now = 0u;                        /* long gap, no fault yet */
    cycles(&c, 2000u, 5);
    for (int i = 0; i < 4; i++) run_cycle(&c, ECHO_NONE, 0u);
    cycles(&c, 300u, 3);
    CHECK(!es_read(&c, fake_clock).usable);
    cycles(&c, 300u, 1);
    CHECK(es_read(&c, fake_clock).distance_mm == 300u);

    es_init(&c); g_now = 0u;                        /* glitch = out of range  */
    run_cycle(&c, ECHO_NORMAL, 20u);
    CHECK(c.cur.status == ES_OUT_OF_RANGE);
}

/* ---- required scenario, printed as a serial-style log ------------------- */
static FILE *g_log;
static void step(es_ctx_t *c, echo_t k, uint32_t mm, const char *what,
                 es_status_t expect, bool expect_usable)
{
    run_cycle(c, k, k == ECHO_NORMAL ? us_for(mm) : 0u);
    es_reading_t r = es_read(c, fake_clock);
    fprintf(g_log, "seq=%2" PRIu32 " input=%-22s cycle=%-16s now=%-16s d=%4" PRIu32
            " age_ms=%3" PRIu32 " usable=%d\n", r.seq, what,
            es_status_name(r.last_cycle), es_status_name(r.status),
            r.distance_mm, r.age_us == UINT32_MAX ? 999u : r.age_us / 1000u, r.usable);
    CHECK(r.last_cycle == expect && r.usable == expect_usable);
}
static void test_scenario(void)
{
    es_ctx_t c; es_init(&c); g_now = 0u;
    g_log = fopen("evidence/fault_sequence.log", "w");
    g_vcd = fopen("evidence/fault_sequence.vcd", "w");
    CHECK(g_log != NULL && g_vcd != NULL);
    if (!g_log || !g_vcd) exit(EXIT_FAILURE);
    g_vt = 0u;
    fputs("$timescale 1us $end\n$scope module echo $end\n"
          "$var wire 1 T trig $end\n$var wire 1 E echo $end\n"
          "$var reg 16 S fsm_state $end\n$var reg 16 Q status $end\n"
          "$var reg 16 D distance_mm $end\n$upscope $end\n$enddefinitions $end\n", g_vcd);
    step(&c, ECHO_NORMAL, 1400, "echo 140 cm", ES_NO_DATA, false);
    step(&c, ECHO_NORMAL, 1400, "echo 140 cm", ES_NO_DATA, false);
    for (int i = 0; i < 3; i++) step(&c, ECHO_NORMAL, 1400, "echo 140 cm", ES_OK, true);
    for (int i = 0; i < 3; i++) step(&c, ECHO_STUCK, 0, "line stuck HIGH", ES_STUCK_HIGH, false);
    step(&c, ECHO_NORMAL, 80, "spike 8 cm", ES_OUTLIER_REJECTED, false);
    step(&c, ECHO_NORMAL, 1400, "echo 140 cm", ES_OK, true);
    for (int i = 0; i < 4; i++) step(&c, ECHO_NONE, 0, "line stuck LOW", ES_STUCK_LOW, false);
    for (int i = 0; i < 2; i++) step(&c, ECHO_NONE, 0, "line stuck LOW", ES_SENSOR_FAULT, false);
    fclose(g_log); fclose(g_vcd); g_vcd = NULL;

    /* M1.2: the two statuses the scenario does not reach */
    es_init(&c);
    run_cycle(&c, ECHO_NEVER_FALLS, 0u); CHECK(c.cur.status == ES_NO_ECHO_TIMEOUT);
    run_cycle(&c, ECHO_NORMAL, 20u);     CHECK(c.cur.status == ES_OUT_OF_RANGE);

    /* M1.7: measurements stop completely */
    es_init(&c); g_now = 0u; cycles(&c, 1400u, 5);
    uint32_t t = c.cur.t_capture_us;
    g_now = t + ES_STALE_US + 1u;
    es_reading_t r = es_read(&c, fake_clock);
    CHECK(r.status == ES_STALE && !r.usable && es_age_us(&c, fake_clock) == ES_STALE_US + 1u);
    printf("M1.7: STALE at age %" PRIu32 " us (limit %u us)\n", r.age_us, ES_STALE_US);

    /* M1.8: latency of a genuine step, and a sustained approach */
    es_init(&c); g_now = 0u; cycles(&c, 1400u, 5);
    int n = 0;
    while (c.cur.distance_mm != 300u && n < 20) { cycles(&c, 300u, 1); n++; }
    CHECK(n == 4);
    printf("M1.8: step 1400->300 mm accepted after %d samples (%u ms)\n",
           n, (unsigned)n * (ES_PERIOD_US / 1000u));
    es_init(&c); g_now = 0u;
    for (uint32_t mm = 1400u; mm >= 200u; mm -= 100u) {   /* about 1.5 m/s */
        cycles(&c, mm, 1);
        if (mm <= 1000u) CHECK(c.cur.status == ES_OK && c.cur.distance_mm == mm + 200u);
    }
    printf("M1.8: sustained approach passes, lag 200 mm (2 samples)\n");
}

/* ---- torn reads: deterministic preemption at every word ----------------- */
static es_exchange_t g_x;
static uint32_t g_n, g_at, g_burst, g_armed;

static es_snapshot_t pattern(uint32_t n)
{
    es_snapshot_t s = { n, ~n, n * 7u, n ^ 0xA5A5A5A5u, n + 3u, n * 13u, n };
    return s;
}
static bool coherent(const es_snapshot_t *s)
{
    uint32_t n = s->seq;
    es_snapshot_t p = pattern(n);
    return s->distance_mm == p.distance_mm && s->raw_mm == p.raw_mm &&
           s->t_capture_us == p.t_capture_us && s->status == p.status &&
           s->has_value == p.has_value && s->invalid_streak == p.invalid_streak;
}
static void publish_next(void)
{
    es_snapshot_t s = pattern(++g_n);
    es_exchange_publish(&g_x, &s);
}
void es_test_hook(uint32_t i)
{
    if (g_armed && i == g_at) {
        g_armed = 0;                                /* preempt once per read  */
        for (uint32_t k = 0; k < g_burst; k++) publish_next();
    }
}
static void test_torn_deterministic(void)
{
    es_snapshot_t s;
    unsigned long torn = 0, naive_torn = 0;
    publish_next();
    for (uint32_t i = 0; i < 1000000u; i++) {
        g_at = i % ES_SNAP_WORDS; g_burst = i % 4u; g_armed = 1;
        es_exchange_read(&g_x, &s);
        if (!coherent(&s)) torn++;
    }
    /* Negative control: a single buffer without retry MUST tear. */
    uint32_t shared[ES_SNAP_WORDS], copy[ES_SNAP_WORDS];
    es_snapshot_t a = pattern(1), b = pattern(2);
    for (uint32_t cut = 0; cut + 1u < ES_SNAP_WORDS; cut++) {
        memcpy(shared, &a, sizeof a);
        for (uint32_t i = 0; i < ES_SNAP_WORDS; i++) {
            copy[i] = shared[i];
            if (i == cut) memcpy(shared, &b, sizeof b);
        }
        memcpy(&s, copy, sizeof s);
        if (!coherent(&s)) naive_torn++;
    }
    CHECK(torn == 0u);
    CHECK(naive_torn == ES_SNAP_WORDS - 1u);
    printf("deterministic: 1000000 preempted reads, torn=%lu; naive control torn=%lu/%u\n",
           torn, naive_torn, ES_SNAP_WORDS - 1u);
}

/* ---- torn reads: real threads ------------------------------------------- */
static atomic_bool g_stop;
static void *writer(void *arg)
{
    (void)arg;
    while (!atomic_load(&g_stop)) publish_next();
    return NULL;
}
static void test_torn_threads(void)
{
    pthread_t th;
    es_snapshot_t s;
    unsigned long reads = 0, torn = 0, changes = 0;
    uint32_t last = 0;
    g_armed = 0;
    atomic_store(&g_stop, false);
    CHECK(pthread_create(&th, NULL, writer, NULL) == 0);
    while (reads < 5000000u || changes < 1000u) {
        es_exchange_read(&g_x, &s);
        reads++;
        if (!coherent(&s)) torn++;
        if (s.seq != last) { changes++; last = s.seq; }
        if ((reads & 0x3FFu) == 0u) sched_yield();
    }
    atomic_store(&g_stop, true);
    pthread_join(th, NULL);
    CHECK(torn == 0u);
    printf("threads: %lu reads, %lu distinct updates seen, torn=%lu\n", reads, changes, torn);
}

int main(void)
{
    g_vcd = fopen("evidence/echo_loose_wire.vcd", "w");
    if (!g_vcd) { perror("evidence/echo_loose_wire.vcd"); return EXIT_FAILURE; }
    fputs("$timescale 1us $end\n$scope module echo $end\n"
          "$var wire 1 T trig $end\n$var wire 1 E echo $end\n"
          "$var reg 16 S fsm_state $end\n$var reg 16 Q status $end\n"
          "$var reg 16 D distance_mm $end\n$upscope $end\n$enddefinitions $end\n", g_vcd);
    {   /* exported scenario: good -> wire pulled -> reconnected */
        es_ctx_t c; es_init(&c); g_now = 0u;
        cycles(&c, 800u, 5);
        for (int i = 0; i < 6; i++) run_cycle(&c, ECHO_NONE, 0u);
        cycles(&c, 800u, 4);
        CHECK(es_read(&c, fake_clock).usable);
    }
    fclose(g_vcd);
    g_vcd = NULL;

    test_trigger_and_fsm();
    test_conversion();
    test_filter();
    test_wrap();
    test_stale();
    test_loose_wire();
    test_scenario();
    test_torn_deterministic();
    test_torn_threads();

    printf("checks=%lu failures=%lu\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
