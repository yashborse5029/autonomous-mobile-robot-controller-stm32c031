/* nav_app.c - Task 5 integration. CMSIS-RTOS2 only.
 * t_safety is the ONLY owner of the state machine, fault log and recovery.
 * t_motor is the ONLY caller of step_submit, and always goes through arbiter_select. */
#include "main.h"
#include "nav_app.h"
#include "nav_fsm.h"
#include "nav_safety.h"
#include "nav_recovery.h"
#include "nav_monitor.h"
#include "echo_sentinel.h"
#include "quad.h"
#include "step.h"

extern UART_HandleTypeDef huart2;
void enc_hal_set_motor(bool moving);
void enc_hal_get(int32_t pos[2], uint32_t *faults);
void enc_hal_clear(void);
__attribute__((noreturn)) void app_start(void);

#ifndef DIAG_PUT
#define DIAG_PUT(c) do { while ((USART2->ISR & (1u << 7)) == 0u) { } USART2->TDR = (uint8_t)(c); } while (0)
#endif

#define BUMP_L_PIN  GPIO_PIN_11     /* GPIOA, pull-up, pressed = low */
#define BUMP_R_PIN  GPIO_PIN_12     /* GPIOA */
#define RECOVER_PIN GPIO_PIN_15     /* GPIOA */
#define LED_PIN     GPIO_PIN_6      /* GPIOC */
#define BUZZ_PIN    GPIO_PIN_7      /* GPIOC */

#define BACKOFF_MS   800u
#define TURN_MS      1000u
#define HB_WINDOW_MS 200u
#define HB_REQUIRED  ((1u << N_MOTOR) | (1u << N_SENSOR) | (1u << N_NAV))
#define F_ESTOP_FLAG 1u
enum { MSG_STATE = 1, MSG_FAULT, MSG_BUMP, MSG_RECOVERY };

/* test injection (stripped when NAV_TEST_HOOKS is not defined) */
#define INJ_ESTOP 1u
#define INJ_ULTRA 2u
#define INJ_BUMP  4u
#define INJ_NOTOK 8u
#define INJ_WALL  16u
static volatile uint32_t inj;
#ifdef NAV_TEST_HOOKS
static volatile uint32_t enc_sim = 1u;   /* Wokwi motors do not turn the encoders */
#else
static const uint32_t enc_sim = 0u;
#endif

static osThreadId_t tid[N_TASKS];
static osMessageQueueId_t evq;
static osEventFlagsId_t hb;

/* written by t_safety only */
static volatile nav_state_t state = ST_BOOT_SELFTEST;
static volatile uint32_t ultra_ok;
static volatile int32_t turn_dir = 1;
static fault_log_t flog;
static uint32_t safe_entries, bump_count, bump_ms;
/* command path */
static nav_cmd_t nav_cmd;                /* written by t_nav */
static uint32_t cmd_sent, cmd_passed, cmd_rejected;

static void post(uint8_t type, uint8_t a, uint8_t b, uint32_t now)
{
    nav_event_msg_t m = { type, a, b, now };
    if (osMessageQueuePut(evq, &m, 0u, 0u) != osOK) {
        fault_report(&flog, F_QUEUE_OVERFLOW, now);   /* a safety event did not fit */
    }
}

static deadlock_det_t dl;

/* Every state change goes through here. */
static void apply(nav_event_t ev, uint32_t now, uint32_t *entered)
{
    nav_state_t next = nav_next(state, ev);

    if (next == state) return;
    post(MSG_STATE, (uint8_t)state, (uint8_t)next, now);
    if (next == ST_FAULT_LATCHED && state != ST_RECOVERY_WAIT) {
        safe_entries++;                          /* Safe State entered */
        if (!g_step.latched) step_inhibit_all();
    }
    state = next;
    *entered = now;
    deadlock_t d = deadlock_update(&dl, next, now);
    if (d == DL_RETRY_OTHER_WAY) turn_dir = -turn_dir;
    if (d == DL_LATCH) fault_report(&flog, F_NAV_DEADLOCK, now);
}

void nav_exti_post(void)
{
    /* step_inhibit_all() has already run in the E-stop callback; now post the event. */
    if (tid[N_SAFETY] != 0 && (GPIOA->IDR & ESTOP_Pin) == 0u) {
        (void)osThreadFlagsSet(tid[N_SAFETY], F_ESTOP_FLAG);
    }
}

static void t_safety(void *arg)
{
    debounce_t bl = { 0 }, br = { 0 }, rb = { 0 };
    recovery_t rec = { 0 };
    stuck_t sk[2] = { { 0 } };
    band_t band = BAND_CLEAR;
    uint32_t entered = 0u, hb_time, prev_causes = 0u, hb_good = 1u;
    uint32_t prev_dir[2] = { 1u, 1u };
    (void)arg;
    DIAG_PUT('a');
    hb_time = osKernelGetTickCount() + 500u;      /* start-up grace */

    for (;;) {
        (void)osThreadFlagsWait(F_ESTOP_FLAG, osFlagsWaitAny, 5u);
        uint32_t now = osKernelGetTickCount();
        uint32_t in = inj;                        /* one read: same-tick sampling */
        uint32_t idr = GPIOA->IDR;

        bool new_bump = debounce_update(&bl, (idr & BUMP_L_PIN) == 0u);
        new_bump |= debounce_update(&br, (idr & BUMP_R_PIN) == 0u);
        static uint32_t prev_inj_bump;
        new_bump |= (in & INJ_BUMP) != 0u && prev_inj_bump == 0u;
        prev_inj_bump = in & INJ_BUMP;
        (void)debounce_update(&rb, (idr & RECOVER_PIN) == 0u);

        es_reading_t r = es_hal_read();
        ultra_ok = r.usable && r.status == ES_OK && (in & (INJ_ULTRA | INJ_NOTOK)) == 0u;
        if (r.usable) band = band_update(band, r.distance_mm);
        band_t seen_band = (in & INJ_WALL) ? BAND_STOP : band;

        if ((int32_t)(now - hb_time) >= (int32_t)HB_WINDOW_MS) {
            uint32_t got = osEventFlagsClear(hb, HB_REQUIRED);
            hb_good = (got & osFlagsError) == 0u && heartbeat_ok(got, HB_REQUIRED);
            hb_time = now;
        }
        if (hb_good) IWDG->KR = 0xAAAAu;          /* refresh only when all are fresh */

        /* live causes */
        int32_t pos[2];
        uint32_t enc_f, causes = 0u;
        enc_hal_get(pos, &enc_f);
        bool estop = (idr & ESTOP_Pin) == 0u || (in & INJ_ESTOP) != 0u;
        if (estop) causes |= 1u << F_ESTOP;
        if (r.status == ES_SENSOR_FAULT || (in & INJ_ULTRA)) causes |= 1u << F_ULTRA_FAIL;
        if (g_step.health_fault) causes |= 1u << F_STEP_HEALTH;
        if (!hb_good) causes |= 1u << F_HEARTBEAT;
        uint32_t enc_causes = 0u;
        if (enc_f & ENC_FAULT) enc_causes |= 1u << F_ENC_INVALID;
        if (enc_f & ENC_UNEXPECTED_MOTION) enc_causes |= 1u << F_ENC_UNEXPECTED;

        uint32_t fresh = (causes | enc_causes) & ~prev_causes;
        prev_causes = causes | enc_causes;

        /* stuck motion, one detector per wheel */
        for (unsigned i = 0; i < 2u; i++) {
            const step_channel_t *c = &g_step.ch[i];
            if (c->dir != prev_dir[i]) { sk[i].running = false; prev_dir[i] = c->dir; }
            int32_t enc = enc_sim ? (int32_t)(c->steps_emitted * 2u / 5u) : pos[i];
            if (stuck_update(&sk[i], c->speed_m != 0u && !g_step.latched,
                             c->steps_emitted, enc, now)) {
                fresh |= 1u << F_STUCK_MOTION;
            }
        }
        for (unsigned i = 0; i < F_COUNT; i++) {
            if (fresh & (1u << i)) {
                fault_report(&flog, (fault_id_t)i, now);
                post(MSG_FAULT, (uint8_t)i, 0u, now);
            }
        }
        if (new_bump) {                           /* recorded in every state */
            bump_count++;
            bump_ms = now;
            post(MSG_BUMP, 0u, 0u, now);
        }

        bool latched_state = state == ST_FAULT_LATCHED || state == ST_RECOVERY_WAIT;
        if (fresh != 0u || (flog.active != 0u && !latched_state)) {
            apply(EV_FAULT, now, &entered);
        }

        /* recovery: only meaningful while latched */
        latched_state = state == ST_FAULT_LATCHED || state == ST_RECOVERY_WAIT;
        if (!latched_state) {
            rec = (recovery_t){ .was_pressed = rb.stable };
        } else {
            uint32_t blocking = causes;
            if (bl.stable || br.stable) blocking |= 1u << F_ESTOP;   /* bumper held */
            bool selfcheck = ultra_ok && hb_good && !g_step.health_fault;
            uint32_t epoch = g_step.epoch;
            rec_result_t res = recovery_step(&rec, &flog, &epoch, rb.stable, blocking,
                                             selfcheck, now, NAV_HOLD_MS);
            if (res == REC_WAITING) apply(EV_RECOVERY_PRESS, now, &entered);
            if (res == REC_DENIED) {
                apply(EV_RECOVERY_PRESS, now, &entered);
                apply(EV_RECOVERY_DENIED, now, &entered);
                post(MSG_RECOVERY, 0u, 0u, now);
            }
            if (res == REC_OK) {
                step_inhibit(&g_step);            /* new epoch: old commands are stale */
                (void)step_clear(&g_step);
                enc_hal_clear();
                post(MSG_RECOVERY, 1u, 0u, now);
                apply(EV_RECOVERY_OK, now, &entered);
            }
        }

        /* normal navigation events */
        switch (state) {
        case ST_BOOT_SELFTEST:
            if (ultra_ok && g_step.ticks != 0u && causes == 0u) apply(EV_SELFTEST_OK, now, &entered);
            break;
        case ST_AVOID_TURN:
            if (now - entered >= TURN_MS) apply(EV_TURN_DONE, now, &entered);
            break;
        case ST_BACKOFF:
            if (now - entered >= BACKOFF_MS) apply(EV_BACKOFF_DONE, now, &entered);
            break;
        default:
            break;
        }
        if (new_bump) apply(EV_BUMPER, now, &entered);
        apply(seen_band == BAND_STOP ? EV_DIST_STOP :
              seen_band == BAND_SLOW ? EV_DIST_SLOW : EV_DIST_CLEAR, now, &entered);
        if (state == ST_CRUISE) (void)deadlock_update(&dl, state, now);
        if (flog.active != 0u && state != ST_FAULT_LATCHED && state != ST_RECOVERY_WAIT) {
            apply(EV_FAULT, now, &entered);       /* deadlock latched just above */
        }
#ifdef NAV_TEST_HOOKS
        if (inj & 0x100u) { inj &= ~0x100u; apply(EV_ARM, now, &entered); }
#endif
        bool led, buz;
        fault_pattern(flog.active, now, &led, &buz);
        GPIOC->BSRR = (led ? LED_PIN : (uint32_t)LED_PIN << 16) |
                      (buz ? BUZZ_PIN : (uint32_t)BUZZ_PIN << 16);
    }
}

static void t_motor(void *arg)
{
    uint32_t seq = 0u;
    (void)arg;
    DIAG_PUT('b');

    for (;;) {
        int32_t was = osKernelLock();
        nav_cmd_t cmd = nav_cmd;
        safety_state_t s = { state, flog.active, ultra_ok != 0u };
        (void)osKernelRestoreLock(was);
        uint32_t epoch = g_step.epoch;
        nav_cmd_t out = arbiter_select(cmd, s, epoch);

        if ((cmd.left_sps || cmd.right_sps) && !out.left_sps && !out.right_sps) cmd_rejected++;
        if (!g_step.latched) {
            step_cmd_t c = { ++seq, out.epoch, out.left_sps, 2000u, 0u, 100u };
            (void)step_submit(&g_step, STEP_L, &c);
            c.target_speed_sps = out.right_sps;
            (void)step_submit(&g_step, STEP_R, &c);
            if (out.left_sps || out.right_sps) cmd_passed++;
        }
        step_dispatch(&g_step);
        (void)osEventFlagsSet(hb, 1u << N_MOTOR);
        (void)osDelay(10u);
    }
}

static void t_sensor(void *arg)
{
    uint32_t next = osKernelGetTickCount(), n = 0u;
    (void)arg;
    DIAG_PUT('c');

    for (;;) {
        es_hal_poll();
        if ((n++ & 1u) == 0u) {
            enc_hal_set_motor(g_step.ch[0].speed_m != 0u || g_step.ch[1].speed_m != 0u);
            enc_hal_poll();
        }
        (void)osEventFlagsSet(hb, 1u << N_SENSOR);
        next += 5u;
        if ((int32_t)(osKernelGetTickCount() - next) >= 0) next = osKernelGetTickCount() + 1u;
        (void)osDelayUntil(next);
    }
}

/* The navigator keeps sending, whatever the state: the arbiter must protect the motors. */
static void t_nav(void *arg)
{
    (void)arg;
    DIAG_PUT('d');

    for (;;) {
        nav_cmd_t c = { g_step.epoch, NAV_CRUISE_SPS, NAV_CRUISE_SPS };
        switch (state) {
        case ST_SLOW_APPROACH: c.left_sps = c.right_sps = NAV_SLOW_SPS; break;
        case ST_AVOID_TURN: c.left_sps = NAV_TURN_SPS * turn_dir; c.right_sps = -c.left_sps; break;
        case ST_BACKOFF: c.left_sps = c.right_sps = -NAV_TURN_SPS; break;
        default: break;
        }
        int32_t was = osKernelLock();
        nav_cmd = c;
        (void)osKernelRestoreLock(was);
        cmd_sent++;
        (void)osEventFlagsSet(hb, 1u << N_NAV);
        (void)osDelay(20u);
    }
}

/* ---- logger ---- */
static char line[120];
static unsigned len;
static const char *const state_name[ST_COUNT] = { "BOOT", "SAFE_IDLE", "CRUISE", "SLOW",
    "AVOID_TURN", "BACKOFF", "RECOVERY_WAIT", "FAULT_LATCHED" };
static const char *const fault_name[F_COUNT] = { "F_ESTOP", "F_ULTRA_FAIL", "F_ENC_INVALID",
    "F_ENC_UNEXPECTED", "F_STUCK_MOTION", "F_STEP_HEALTH", "F_QUEUE_OVERFLOW",
    "F_HEARTBEAT", "F_NAV_DEADLOCK" };

static void put_s(const char *s) { while (*s && len < sizeof line - 2u) line[len++] = *s++; }
static void put_u(const char *label, uint32_t v)
{
    char d[10];
    int n = 0;
    put_s(label);
    do { d[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n > 0 && len < sizeof line - 2u) line[len++] = d[--n];
}
static void put_i(const char *label, int32_t v)
{
    put_s(label);
    if (v < 0) { put_s("-"); v = -v; }
    put_u("", (uint32_t)v);
}
static void flush(void)
{
    line[len++] = '\r';
    line[len++] = '\n';
    (void)HAL_UART_Transmit_IT(&huart2, (uint8_t *)line, (uint16_t)len);
    while (huart2.gState != HAL_UART_STATE_READY) (void)osDelay(1u);
    len = 0u;
}

static void status(void)
{
    put_u("ms=", osKernelGetTickCount()); put_s(" "); put_s(state_name[state]);
    put_i(" L=", g_step.ch[0].dir ? (int32_t)(g_step.ch[0].speed_m / 1000u) : -(int32_t)(g_step.ch[0].speed_m / 1000u));
    put_i(" R=", g_step.ch[1].dir ? (int32_t)(g_step.ch[1].speed_m / 1000u) : -(int32_t)(g_step.ch[1].speed_m / 1000u));
    put_u(" faults=", flog.active); put_u(" ultra_ok=", ultra_ok);
    put_u(" sent=", cmd_sent); put_u(" passed=", cmd_passed); put_u(" rejected=", cmd_rejected);
    flush();
}

static void table(void)
{
    for (int i = 0; i < F_COUNT; i++) {
        put_s("FAULT "); put_s(fault_name[i]);
        put_u(" active=", (flog.active >> i) & 1u);
        put_u(" count=", flog.count[i]); put_u(" first_ms=", flog.first_ms[i]); flush();
    }
    put_u("bumper count=", bump_count); put_u(" last_ms=", bump_ms);
    put_u(" safe_state_entries=", safe_entries); put_u(" epoch=", g_step.epoch);
    put_u(" enc_sim=", enc_sim); flush();
}

static void key(char k)
{
    switch (k) {
    case 's': status(); table(); break;
#ifdef NAV_TEST_HOOKS
    case 'a': inj |= 0x100u; break;                     /* arm */
    case 'e': inj ^= INJ_ESTOP; break;
    case 'u': inj ^= INJ_ULTRA; break;
    case 'b': inj ^= INJ_BUMP; break;
    case 'j': inj ^= INJ_NOTOK; break;
    case 'z': inj ^= INJ_WALL; break;
    case '5': inj |= INJ_ESTOP | INJ_ULTRA | INJ_BUMP; break;   /* one write = same tick */
    case '0': inj = 0u; break;                          /* remove all injected causes */
    case 'n': enc_sim ^= 1u; break;
    case 'h':
        if (osThreadGetState(tid[N_NAV]) == osThreadBlocked || osThreadGetState(tid[N_NAV]) == osThreadReady) {
            static uint32_t off;
            off ^= 1u;
            if (off) (void)osThreadSuspend(tid[N_NAV]); else (void)osThreadResume(tid[N_NAV]);
            put_u("t_nav suspended=", off); put_u(" at ms=", osKernelGetTickCount()); flush();
        }
        break;
#endif
    default: break;
    }
}

static void t_log(void *arg)
{
    uint32_t last = 0u;
    nav_event_msg_t m;
    (void)arg;
    DIAG_PUT('e');
    put_s(" keys: a arm  e estop  u sensor  b bumper  j notOK  z wall  5 all  0 release  n encsim  h hang  s table");
    flush();

    for (;;) {
        if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE)) __HAL_UART_CLEAR_OREFLAG(&huart2);
        if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) key((char)(huart2.Instance->RDR & 0xFFu));
        while (osMessageQueueGet(evq, &m, NULL, 0u) == osOK) {
            put_u("EV ms=", m.ms);
            if (m.type == MSG_STATE) { put_s(" STATE "); put_s(state_name[m.a]); put_s(" -> "); put_s(state_name[m.b]); }
            else if (m.type == MSG_FAULT) { put_s(" FAULT "); put_s(fault_name[m.a]); }
            else if (m.type == MSG_BUMP) { put_s(" BUMPER"); }
            else { put_s(m.a ? " RECOVERY OK" : " RECOVERY DENIED"); }
            flush();
        }
        if (osKernelGetTickCount() - last >= 1000u) { last = osKernelGetTickCount(); status(); }
        (void)osDelay(20u);
    }
}

void app_start(void)
{
    static const osThreadFunc_t entry[N_TASKS] = { t_safety, t_motor, t_sensor, t_nav, t_log };
    GPIO_InitTypeDef g = { 0 };

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Pin = BUMP_L_PIN | BUMP_R_PIN | RECOVER_PIN;
    HAL_GPIO_Init(GPIOA, &g);
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Pin = LED_PIN | BUZZ_PIN;
    HAL_GPIO_Init(GPIOC, &g);

    DIAG_PUT('S');
    (void)osKernelInitialize();
    evq = osMessageQueueNew(EVQ_LEN, sizeof(nav_event_msg_t), &nav_evq_attr);
    hb = osEventFlagsNew(&nav_hb_attr);
    DIAG_PUT('O');
    for (int i = 0; i < N_TASKS; i++) tid[i] = osThreadNew(entry[i], NULL, &nav_thread_attr[i]);
    if (!evq || !hb || !tid[N_SAFETY] || !tid[N_MOTOR] || !tid[N_SENSOR] || !tid[N_NAV] || !tid[N_LOG]) {
        DIAG_PUT('X');
        Error_Handler();
    }

    /* IWDG: LSI about 32 kHz / 32 = 1 kHz, reload 500 = 0.5 s (RM0490, IWDG chapter).
     * Wokwi does not simulate this peripheral. */
    IWDG->KR = 0xCCCCu;                   /* start */
    IWDG->KR = 0x5555u;                   /* unlock PR and RLR */
    IWDG->PR = 3u;                        /* /32 */
    IWDG->RLR = 500u;
    for (uint32_t n = 0u; n < 100000u && IWDG->SR != 0u; n++) { }
    IWDG->KR = 0xAAAAu;

    DIAG_PUT('K');
    (void)osKernelStart();
    Error_Handler();
    for (;;) {
    }
}
