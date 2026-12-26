/* PROOF BENCH host harness. Every test case is TC-xxx, must run at least one check,
 * and the program exits non-zero if any case fails. Also replays CSV traces:
 *   tests            run all test cases
 *   tests a.csv ...  replay traces */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "echo_sentinel.h"
#include "quad.h"
#include "step.h"
#include "os_bus.h"
#include "nav_fsm.h"
#include "nav_safety.h"
#include "nav_recovery.h"
#include "nav_monitor.h"

uint32_t step_port_lock(void) { return 0u; }
void step_port_unlock(uint32_t k) { (void)k; }

static unsigned checks, case_fails, total_fail, total;
#define CHECK(x) do { checks++; if (!(x)) { case_fails++; \
    printf("    failed line %d: %s\n", __LINE__, #x); } } while (0)

/* ---- helpers ------------------------------------------------------------- */
static uint32_t now_us;
static uint32_t clock_us(void) { return now_us; }
static es_ctx_t es;
static void es_fresh(void) { es_init(&es); now_us = 1000u; }
/* width_us: echo width, -1 = no rise, -2 = stuck high, -3 = never falls */
static void echo(long width_us)
{
    uint32_t start = now_us;
    if (es_start(&es, now_us, width_us == -2)) {
        now_us += ES_TRIG_US; es_service(&es, now_us);
        if (width_us == -1) {
            now_us += ES_RISE_TIMEOUT_US + 1u; es_service(&es, now_us);
        } else {
            now_us += 450u; es_on_edge(&es, now_us, true);
            if (width_us == -3) { now_us += ES_FALL_TIMEOUT_US + 1u; es_service(&es, now_us); }
            else { now_us += (uint32_t)width_us; es_on_edge(&es, now_us, false); }
        }
    }
    (void)es_process(&es);
    now_us = start + ES_PERIOD_US;
}
static long us_of(uint32_t mm) { return (long)((mm * 2000u + 342u) / 343u); }
static void echoes(uint32_t mm, int n) { while (n--) echo(us_of(mm)); }
static es_reading_t reading(void) { return es_read(&es, clock_us); }

static quad_ch_t q;
static const uint8_t FWD[4] = { 0u, 1u, 3u, 2u };
static unsigned qi;
static uint32_t qt;
static void q_fresh(int32_t pos) { quad_init(&q, 0u, pos, 0u); qi = 0u; qt = 0u; }
static void q_turn(int n, uint32_t dt)
{
    int dir = n < 0 ? -1 : 1;
    for (int k = 0; k < n * dir; k++) {
        qi = (qi + (unsigned)(4 + dir)) % 4u; qt += dt;
        quad_on_sample(&q, FWD[qi], qt); quad_update(&q, qt);
    }
}
static void q_wait(uint32_t ms) { while (ms >= 10u) { qt += 10000u; quad_update(&q, qt); ms -= 10u; } }

static step_engine_t st;
static uint32_t rises[2];
static int level[2];
static uint32_t seq_no;
#define MS(x) ((x) * (STEP_TICK_HZ / 1000u))
static void st_fresh(void) { step_init(&st); rises[0] = rises[1] = 0u; level[0] = level[1] = 0; }
static void st_run(uint32_t ticks)
{
    while (ticks--) {
        step_tick(&st);
        for (int i = 0; i < 2; i++) {
            if (st.ch[i].step_high && !level[i]) rises[i]++;
            level[i] = st.ch[i].step_high;
        }
    }
}
static void st_cmd(unsigned ch, int32_t v, uint32_t n, uint32_t ttl)
{
    step_cmd_t c = { ++seq_no, st.epoch, v, 20000u, n, ttl };
    (void)step_submit(&st, ch, &c);
    step_dispatch(&st);
}
static uint32_t speed(int ch) { return st.ch[ch].speed_m / 1000u; }

static bus_rx_t rx;
static bus_class_t feed(uint16_t seq, uint32_t epoch)
{
    bus_msg_t m = { BUS_T_MOTOR, BUS_SRC_NAV, seq, epoch, 0u, 0 };
    return bus_classify(&rx, &m, 1u, NULL);
}

/* ---- test cases ---------------------------------------------------------- */
#define TC(n) static void tc##n(void)
/* echo */
TC(001) { CHECK(es_us_to_mm(5831u) == 1000u); CHECK(es_us_to_mm(0u) == 0u); }
TC(002) { CHECK(es_us_to_mm(113u) == 19u); CHECK(es_us_to_mm(114u) == 20u);
          CHECK(es_us_to_mm(23326u) == 4000u); CHECK(es_us_to_mm(23327u) == 4001u); }
TC(003) { es_fresh(); echoes(800u, 2); CHECK(!reading().usable); echoes(800u, 3);
          CHECK(reading().usable && reading().distance_mm == 800u); }
TC(004) { es_fresh(); echoes(1400u, 5); echo(us_of(80u));
          CHECK(es.cur.distance_mm == 1400u && es.cur.status == ES_OUTLIER_REJECTED); }
TC(005) { es_fresh(); echoes(1400u, 5); echoes(300u, 4); CHECK(es.cur.distance_mm == 300u); }
TC(006) { es_fresh(); echoes(800u, 5); echo(-2);
          CHECK(es.cur.status == ES_STUCK_HIGH && !reading().usable); }
TC(007) { es_fresh(); echo(-1); CHECK(es.cur.status == ES_STUCK_LOW);
          echo(-3); CHECK(es.cur.status == ES_NO_ECHO_TIMEOUT); }
TC(008) { es_fresh(); echoes(800u, 5); for (int i = 0; i < 4; i++) echo(-1);
          CHECK(es.cur.status != ES_SENSOR_FAULT); echo(-1); CHECK(reading().status == ES_SENSOR_FAULT); }
TC(009) { es_fresh(); for (int i = 0; i < 5; i++) echo(-1); echoes(800u, 2); CHECK(!reading().usable);
          echoes(800u, 1); CHECK(reading().usable); }
TC(010) { es_fresh(); echoes(800u, 5); now_us = es.cur.t_capture_us + ES_STALE_US;
          CHECK(reading().usable); now_us += 1u; CHECK(reading().status == ES_STALE && !reading().usable); }
TC(011) { es_fresh(); now_us = UINT32_MAX - 3000u; echo(5831); CHECK(es.cur.raw_mm == 1000u); }
TC(012) { es_fresh(); echo(20); CHECK(es.cur.status == ES_OUT_OF_RANGE); }
/* encoder */
TC(013) { int sum = 0, bad = 0;
          for (uint8_t a = 0; a < 4; a++) for (uint8_t b = 0; b < 4; b++) {
              int r = quad_step(a, b); if (r == QUAD_INVALID) bad++; else sum += r; }
          CHECK(bad == 4 && sum == 0); CHECK(quad_step(0u, 1u) == 1 && quad_step(1u, 0u) == -1); }
TC(014) { q_fresh(100); quad_on_sample(&q, 3u, 5u);
          CHECK(quad_read(&q).position == 100 && quad_read(&q).invalid_count == 1u); }
TC(015) { q_fresh(INT32_MAX - 2); q_turn(6, 1000u);
          CHECK(quad_delta(&q, INT32_MAX - 2) == 6); }
TC(016) { q_fresh(INT32_MIN + 2); q_turn(-6, 1000u); CHECK(quad_delta(&q, INT32_MIN + 2) == -6); }
TC(017) { q_fresh(0); for (int i = 0; i < 50; i++) { q_turn(1, 100u); q_turn(-1, 100u); }
          CHECK(quad_read(&q).position == 0 && quad_read(&q).invalid_count == 0u); }
TC(018) { int32_t v = 0; q_fresh(0); quad_set_motor(&q, true, 0u); q_turn(80, 5000u);
          CHECK(quad_velocity(&q, &v) && v == 200); q_wait(500u); CHECK(!quad_velocity(&q, &v)); }
TC(019) { q_fresh(0); for (int i = 0; i < 4; i++) { qi = (qi + 2u) % 4u; quad_on_sample(&q, FWD[qi], 0u); }
          quad_update(&q, 0u); CHECK(!(q.faults & ENC_FAULT));
          qi = (qi + 2u) % 4u; quad_on_sample(&q, FWD[qi], 0u); quad_update(&q, 0u); CHECK(q.faults & ENC_FAULT); }
TC(020) { q_fresh(0); q_wait(300u); q_turn(3, 10000u); CHECK(q.faults & ENC_UNEXPECTED_MOTION); }
TC(021) { q_fresh(0); quad_set_motor(&q, true, 0u); q_turn(100, 5000u);
          quad_set_motor(&q, false, qt); q_turn(10, 15000u); CHECK(q.faults == 0u); }
/* step engine */
TC(022) { st_fresh(); st_cmd(0, 800, 0, 60000u); st_cmd(1, 300, 0, 60000u); st_run(MS(500));
          uint32_t l = rises[0], r = rises[1]; st_run(MS(10000));
          CHECK(rises[0] - l >= 7999u && rises[0] - l <= 8001u);
          CHECK(rises[1] - r >= 2999u && rises[1] - r <= 3001u); }
TC(023) { st_fresh(); st_cmd(0, 800, 400, 60000u); st_run(MS(3000));
          CHECK(rises[0] == 400u && speed(0) == 0u); }
TC(024) { st_fresh(); st_cmd(0, 800, 1, 60000u); st_run(MS(3000)); CHECK(rises[0] == 1u); }
TC(025) { st_fresh(); st_cmd(0, 800, 0, 1000u); st_run(MS(1000) - 1u);      /* TTL: not early */
          CHECK(speed(0) == 800u); st_run(1u + STEP_PROFILE_DIV); CHECK(speed(0) < 800u);
          st_run(MS(500)); CHECK(speed(0) == 0u); }
TC(026) { st_fresh(); st_cmd(0, 800, 0, 0u); CHECK(st.invalid_rejects == 1u);
          st_cmd(0, (int32_t)STEP_MAX_SPS + 1, 0, 100u); CHECK(st.invalid_rejects == 2u); }
TC(027) { st_fresh(); st_cmd(0, 2000, 0, 5000u); st_run(MS(300)); step_inhibit(&st);
          uint32_t r = rises[0]; st_run(MS(100)); CHECK(rises[0] == r);
          CHECK(!st.ch[0].step_high && !st.enabled); }
TC(028) { st_fresh(); for (int i = 0; i < 5; i++) { step_cmd_t c = { 1u, st.epoch, 800, 2000u, 0u, 5000u };
              CHECK(step_submit(&st, (unsigned)i & 1u, &c)); }
          step_inhibit(&st); CHECK(step_clear(&st)); step_dispatch(&st); st_run(MS(500));
          CHECK(st.stale_rejects == 5u && rises[0] == 0u && rises[1] == 0u); }
TC(029) { st_fresh(); step_inhibit(&st); st_cmd(0, 800, 0, 100u);
          CHECK(st.inhibit_rejects == 1u); st_run(MS(50)); CHECK(rises[0] == 0u); }
TC(030) { st_fresh(); st_cmd(0, 900, 0, 5000u); st_run(MS(200)); st_cmd(0, -900, 0, 5000u);
          uint8_t d = st.ch[0].dir; int bad = 0;
          for (uint32_t i = 0; i < MS(300); i++) { st_run(1u);
              if (st.ch[0].dir != d) { if (st.ch[0].step_high || speed(0) != 0u) bad++; d = st.ch[0].dir; } }
          CHECK(bad == 0 && d == 0u); }
TC(031) { st_fresh(); st_cmd(0, 800, 0, 5000u); st_cmd(1, 800, 0, 5000u); st_run(MS(200));
          step_freeze(&st, 1u, true); st_run(STEP_HEALTH_TICKS + 1u); uint32_t r = rises[0];
          st_run(MS(100)); CHECK(st.health_fault && rises[0] == r); CHECK(!step_clear(&st)); }
TC(032) { st_fresh(); step_cmd_t c = { 1u, 0u, 100, 100u, 0u, 100u };
          for (unsigned i = 0; i < STEP_QUEUE_LEN; i++) CHECK(step_submit(&st, 0u, &c));
          CHECK(!step_submit(&st, 0u, &c)); }
/* bus */
TC(033) { bus_rx_reset(&rx, 65535u); CHECK(feed(65535u, 1u) == BUS_IN_ORDER);
          CHECK(feed(0u, 1u) == BUS_IN_ORDER); }
TC(034) { bus_rx_reset(&rx, 0u); CHECK(feed(0u, 1u) == BUS_IN_ORDER); CHECK(feed(3u, 1u) == BUS_GAP);
          CHECK(rx.gap_total == 2u); CHECK(feed(1u, 1u) == BUS_REORDERED);
          CHECK(feed(1u, 1u) == BUS_DUPLICATE); }
TC(035) { bus_rx_reset(&rx, 0u); CHECK(feed(0u, 9u) == BUS_STALE_EPOCH); CHECK(feed(0u, 1u) == BUS_IN_ORDER); }
/* navigation and safety */
TC(036) { for (int s = 0; s < ST_COUNT; s++)
              CHECK(nav_next((nav_state_t)s, EV_FAULT) == ST_FAULT_LATCHED);
          CHECK(nav_next(ST_COUNT, EV_ARM) == ST_FAULT_LATCHED); }
TC(037) { CHECK(nav_next(ST_SAFE_IDLE, EV_DIST_CLEAR) == ST_SAFE_IDLE);
          CHECK(nav_next(ST_SAFE_IDLE, EV_ARM) == ST_CRUISE);
          CHECK(nav_next(ST_FAULT_LATCHED, EV_ARM) == ST_FAULT_LATCHED);
          CHECK(nav_next(ST_RECOVERY_WAIT, EV_RECOVERY_OK) == ST_SAFE_IDLE); }
TC(038) { nav_cmd_t c = { 4u, 400, 400 }; safety_state_t s = { ST_CRUISE, 0u, true };
          CHECK(arbiter_select(c, s, 4u).left_sps == 400); CHECK(arbiter_select(c, s, 5u).left_sps == 0);
          s.ultra_ok = false; CHECK(arbiter_select(c, s, 4u).right_sps == 0); }
TC(039) { nav_cmd_t c = { 0u, 400, 400 }; safety_state_t s = { ST_CRUISE, 1u << F_ESTOP, true };
          CHECK(arbiter_select(c, s, 0u).left_sps == 0); s.active = 0u; s.state = ST_FAULT_LATCHED;
          CHECK(arbiter_select(c, s, 0u).left_sps == 0); }
TC(040) { fault_log_t f = { 0 };                       /* three in the same tick */
          fault_report(&f, F_ESTOP, 7u); fault_report(&f, F_ULTRA_FAIL, 7u);
          fault_report(&f, F_STUCK_MOTION, 7u); fault_report(&f, F_ESTOP, 9u);
          CHECK(f.active == ((1u << F_ESTOP) | (1u << F_ULTRA_FAIL) | (1u << F_STUCK_MOTION)));
          CHECK(f.first_ms[F_ESTOP] == 7u && f.count[F_ESTOP] == 2u);
          fault_report(&f, F_COUNT, 1u); CHECK(f.active < (1u << F_COUNT)); }
/* recovery */
static recovery_t rec; static fault_log_t flog; static uint32_t ep;
static rec_result_t press(bool p, uint32_t causes, bool ok, uint32_t t)
{ return recovery_step(&rec, &flog, &ep, p, causes, ok, t, NAV_HOLD_MS); }
static void rec_fresh(void) { memset(&rec, 0, sizeof rec); memset(&flog, 0, sizeof flog); ep = 3u;
    fault_report(&flog, F_ESTOP, 1u); }
TC(041) { rec_fresh(); CHECK(press(true, 0u, true, 0u) == REC_WAITING);
          CHECK(press(false, 0u, true, NAV_HOLD_MS - 1u) == REC_DENIED); CHECK(flog.active && ep == 3u); }
TC(042) { rec_fresh(); CHECK(press(true, 1u, true, 0u) == REC_DENIED); CHECK(flog.active && ep == 3u); }
TC(043) { rec_fresh(); (void)press(true, 0u, false, 0u);
          CHECK(press(true, 0u, false, NAV_HOLD_MS) == REC_DENIED); CHECK(flog.active != 0u); }
TC(044) { rec_fresh(); (void)press(true, 0u, true, 0u);
          CHECK(press(true, 0u, true, NAV_HOLD_MS - 1u) == REC_WAITING);
          CHECK(press(true, 0u, true, NAV_HOLD_MS) == REC_OK); CHECK(!flog.active && ep == 4u); }
/* monitors */
TC(045) { CHECK(band_update(BAND_CLEAR, NAV_STOP_MM) == BAND_STOP);
          CHECK(band_update(BAND_STOP, NAV_STOP_MM + NAV_HYST_MM - 1u) == BAND_STOP);
          CHECK(band_update(BAND_STOP, NAV_STOP_MM + NAV_HYST_MM) == BAND_SLOW);
          CHECK(band_update(BAND_SLOW, NAV_SLOW_MM + NAV_HYST_MM) == BAND_CLEAR); }
TC(046) { debounce_t d = { 0 }; int n = 0;
          for (unsigned i = 0; i + 1u < NAV_DEBOUNCE_N; i++) n += debounce_update(&d, true);
          CHECK(n == 0); CHECK(debounce_update(&d, true)); CHECK(!debounce_update(&d, true)); }
TC(047) { stuck_t s = { 0 }; bool hit = false;
          for (uint32_t t = 0; t < 2000u; t += 5u) hit |= stuck_update(&s, true, t / 10u, 0, t);
          CHECK(hit); memset(&s, 0, sizeof s); hit = false;
          for (uint32_t t = 0; t < 2000u; t += 5u) hit |= stuck_update(&s, true, t / 10u, (int32_t)(t / 25u), t);
          CHECK(!hit); }
TC(048) { deadlock_det_t d = { 0 }; deadlock_t r[4];
          for (int i = 0; i < 4; i++) { r[i] = deadlock_update(&d, ST_AVOID_TURN, (uint32_t)i * 900u);
              (void)deadlock_update(&d, ST_BACKOFF, (uint32_t)i * 900u + 400u); }
          CHECK(r[0] == DL_NONE && r[1] == DL_NONE && r[2] == DL_RETRY_OTHER_WAY && r[3] == DL_LATCH); }
TC(049) { CHECK(heartbeat_ok(7u, 7u)); CHECK(!heartbeat_ok(5u, 7u)); }
TC(050) { bool l, b; fault_pattern(0u, 0u, &l, &b); CHECK(!l && !b);
          fault_pattern(1u << F_ESTOP, 500u, &l, &b); CHECK(l && !b); }
/* simultaneous: inhibit on the very tick a pulse starts, with a queued command */
TC(051) { st_fresh(); st_cmd(0, 2000, 0, 5000u); st_run(MS(300));
          while (!st.ch[0].step_high) st_run(1u);
          step_cmd_t c = { 9u, st.epoch, 500, 2000u, 0u, 500u }; CHECK(step_submit(&st, 1u, &c));
          step_inhibit(&st); step_dispatch(&st); uint32_t r = rises[0]; st_run(MS(100));
          CHECK(rises[0] == r && rises[1] == 0u && st.stale_rejects == 1u); }
/* regression: a new command restarts the TTL (guards changes to TTL logic) */
TC(052) { st_fresh(); st_cmd(0, 500, 0, 100u); st_run(MS(80)); st_cmd(0, 500, 0, 100u);
          st_run(MS(80)); CHECK(speed(0) == 500u); st_run(MS(60)); CHECK(speed(0) < 500u); }

/* regression: after a commanded move ends, the idle detector must arm again */
TC(053) { q_fresh(0); quad_set_motor(&q, true, 0u); q_turn(40, 5000u);
          quad_set_motor(&q, false, qt); q_wait(300u); CHECK(q.faults == 0u);
          q_turn(4, 10000u); CHECK(q.faults & ENC_UNEXPECTED_MOTION); }
/* regression: enabling the driver starts the settle time, and no step falls inside it */
TC(054) { st_fresh(); st_cmd(0, 2000, 0, 5000u); CHECK(st.enabled && st.en_wait == STEP_EN_WAIT);
          st_run(STEP_EN_WAIT); CHECK(rises[0] == 0u && st.en_wait == 0u); }

typedef struct { int id; const char *kind, *name; void (*fn)(void); } case_t;
static const case_t cases[] = {
#define E(id, num, kind, name) { num, kind, name, tc##id },
    E(001,1,"normal","conversion") E(002,2,"boundary","conversion limits")
    E(003,3,"normal","filter warm-up") E(004,4,"fault","8 cm outlier rejected")
    E(005,5,"normal","real step accepted") E(006,6,"fault","echo stuck high")
    E(007,7,"fault","stuck low and no echo") E(008,8,"boundary","5th invalid raises fault")
    E(009,9,"recovery","sensor recovery") E(010,10,"boundary","stale age limit")
    E(011,11,"boundary","time wrap") E(012,12,"boundary","out of range")
    E(013,13,"normal","16 transitions") E(014,14,"fault","invalid transition")
    E(015,15,"boundary","position wrap up") E(016,16,"boundary","position wrap down")
    E(017,17,"normal","reversal no phantom") E(018,18,"normal","velocity and unknown")
    E(019,19,"boundary","invalid rate fault") E(020,20,"fault","unexpected motion")
    E(021,21,"normal","stop grace period") E(022,22,"normal","independent speeds")
    E(023,23,"normal","counted move") E(024,24,"boundary","one step move")
    E(025,25,"boundary","ttl expiry") E(026,26,"fault","invalid commands")
    E(027,27,"fault","inhibit silences") E(028,28,"simultaneous","five stale after stop")
    E(029,29,"fault","command while latched") E(030,30,"boundary","dir at zero speed")
    E(031,31,"fault","frozen channel") E(032,32,"boundary","queue full")
    E(033,33,"boundary","sequence wrap") E(034,34,"fault","gap reorder duplicate")
    E(035,35,"fault","stale epoch") E(036,36,"fault","fault from every state")
    E(037,37,"normal","state transitions") E(038,38,"normal","arbiter rules")
    E(039,39,"fault","safety overrides") E(040,40,"simultaneous","three faults one tick")
    E(041,41,"recovery","short press denied") E(042,42,"recovery","cause present denied")
    E(043,43,"recovery","self-check denied") E(044,44,"recovery","valid recovery")
    E(045,45,"boundary","band hysteresis") E(046,46,"boundary","debounce")
    E(047,47,"fault","stuck motion") E(048,48,"recovery","deadlock retry then latch")
    E(049,49,"fault","heartbeat") E(050,50,"normal","fault patterns")
    E(051,51,"simultaneous","inhibit on pulse with queued cmd") E(052,52,"regression","ttl restarts")
    E(053,53,"regression","idle detector re-arms") E(054,54,"regression","driver enable settle")
};

/* ---- CSV replay: t_us,source,value ----------------------------------------
 * stimuli : echo (width us, -1 none, -2 stuck, -3 no fall) | enc (AB 0..3) | wait (ms)
 *           cmd_l / cmd_r (steps/s, ttl 200 ms) | estop (1) | clear (1) | seq (number)
 * expects : expect_mm expect_status expect_usable expect_pos expect_invalid
 *           expect_speed_l expect_speed_r expect_pulses_l expect_stale expect_class */
static int replay(const char *path)
{
    FILE *f = fopen(path, "r");
    char line[128], src[24];
    unsigned long long t, prev = 0;
    long v;
    int bad = 0, rows = 0, expects = 0;
    bus_class_t last = BUS_IN_ORDER;

    if (!f) { printf("TRACE %s cannot open\n", path); return 1; }
    es_fresh(); q_fresh(0); st_fresh(); bus_rx_reset(&rx, 0u);
    while (fgets(line, sizeof line, f)) {
        if (sscanf(line, "%llu,%23[^,],%ld", &t, src, &v) != 3) continue;
        if (t < prev) { printf("  time goes backwards: %s", line); bad++; }
        st_run((uint32_t)((t - prev) / (1000000u / STEP_TICK_HZ)));
        prev = t; rows++;
        long got = 0; int is_expect = 1;
        if (!strcmp(src, "echo")) { now_us = (uint32_t)t; echo(v); is_expect = 0; }
        else if (!strcmp(src, "wait")) { now_us += (uint32_t)v * 1000u; is_expect = 0; }
        else if (!strcmp(src, "enc")) { quad_on_sample(&q, (uint8_t)v, (uint32_t)t); is_expect = 0; }
        else if (!strcmp(src, "cmd_l") || !strcmp(src, "cmd_r")) { st_cmd(src[4] == 'r', (int32_t)v, 0u, 200u); is_expect = 0; }
        else if (!strcmp(src, "estop")) { step_inhibit(&st); is_expect = 0; }
        else if (!strcmp(src, "clear")) { (void)step_clear(&st); is_expect = 0; }
        else if (!strcmp(src, "seq")) { last = feed((uint16_t)v, 1u); is_expect = 0; }
        else if (!strcmp(src, "expect_mm")) got = (long)es.cur.distance_mm;
        else if (!strcmp(src, "expect_status")) got = (long)reading().status;
        else if (!strcmp(src, "expect_usable")) got = reading().usable;
        else if (!strcmp(src, "expect_pos")) got = quad_read(&q).position;
        else if (!strcmp(src, "expect_invalid")) got = (long)quad_read(&q).invalid_count;
        else if (!strcmp(src, "expect_speed_l")) got = (long)speed(0);
        else if (!strcmp(src, "expect_speed_r")) got = (long)speed(1);
        else if (!strcmp(src, "expect_pulses_l")) got = (long)rises[0];
        else if (!strcmp(src, "expect_stale")) got = (long)st.stale_rejects;
        else if (!strcmp(src, "expect_class")) got = (long)last;
        else { printf("  unknown source %s\n", src); bad++; is_expect = 0; }
        if (is_expect) {
            expects++;
            if (got != v) { printf("  t=%llu %s got %ld want %ld\n", t, src, got, v); bad++; }
        }
    }
    fclose(f);
    if (expects == 0) bad++;               /* a trace that checks nothing fails */
    printf("TRACE %-30s rows=%d expects=%d %s\n", path, rows, expects, bad ? "FAIL" : "PASS");
    return bad != 0;
}

int main(int argc, char **argv)
{
    if (argc > 1) {
        int bad = 0;
        for (int i = 1; i < argc; i++) bad += replay(argv[i]);
        return bad ? 1 : 0;
    }
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        checks = case_fails = 0u;
        cases[i].fn();
        int ok = case_fails == 0u && checks > 0u;
        printf("TC-%03d %-12s %-34s checks=%-4u %s\n", cases[i].id, cases[i].kind,
               cases[i].name, checks, ok ? "PASS" : "FAIL");
        total++; total_fail += !ok;
    }
    printf("TOTAL cases=%u failed=%u\n", total, total_fail);
    return total_fail ? 1 : 0;
}
