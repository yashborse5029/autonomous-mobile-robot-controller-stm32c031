/* app.c - five tasks on CMSIS-RTOS2. No FreeRTOS calls in this file. */
#include "app.h"
#include "main.h"
#include "os_bus.h"
#include "echo_sentinel.h"
#include "quad.h"
#include "step.h"

extern UART_HandleTypeDef huart2;

#define F_SAFE_QUEUE    1u   /* safety flags */
#define F_SAFE_FALLBACK 2u
#define F_SAFE_INV      4u
#define F_NAV_FLOOD     1u   /* nav flags */
#define F_NAV_MEDIUM    2u
#define F_NAV_LATENCY   4u

#define EV_FLOOD 1           /* safety event codes */
#define EV_PING  2
#define BURSTS   625u        /* x 16 events = 10,000 */
#define INV_N    1000u
#define RESPONSE_BOUND_US 1000u

/* PA5: safety waits for the lock, PB8: medium task runs, PB9: low task holds the lock */
#define MARK_WAIT(on) (GPIOA->BSRR = (on) ? GPIO_PIN_5 : (uint32_t)GPIO_PIN_5 << 16)
#define MARK_MED(on)  (GPIOB->BSRR = (on) ? GPIO_PIN_8 : (uint32_t)GPIO_PIN_8 << 16)
#define MARK_HOLD(on) (GPIOB->BSRR = (on) ? GPIO_PIN_9 : (uint32_t)GPIO_PIN_9 << 16)

static osThreadId_t tid[T_COUNT];
static osMessageQueueId_t motorq, safeq;
static osEventFlagsId_t safeflags, navflags;
static osMutexId_t mutex;
static osSemaphoreId_t sem;

/* motor channel */
static bus_rx_t motor_rx;
static uint16_t motor_seq;
static uint32_t m_sent, m_rx, m_drop, m_fail;
static volatile uint32_t slow_motor, flood_busy;
/* safety channel: never dropped */
static uint32_t s_sent, s_via_q, s_via_fb, s_pending_flood, s_pending_ping;
static volatile uint32_t f_queue_overflow;
static uint32_t lat_max, lat_n;
/* inversion */
static uint32_t inv_min, inv_max, inv_sum, inv_n;
static volatile uint32_t latency_run;
static uint32_t deadline_miss[T_COUNT];

static void lock_take(void)
{
#ifdef INVERSION_DEMO
    (void)osSemaphoreAcquire(sem, osWaitForever);   /* no priority inheritance */
#else
    (void)osMutexAcquire(mutex, osWaitForever);     /* priority inheritance */
#endif
}
static void lock_give(void)
{
#ifdef INVERSION_DEMO
    (void)osSemaphoreRelease(sem);
#else
    (void)osMutexRelease(mutex);
#endif
}

static void spin_us(uint32_t us)
{
    uint32_t t = es_hal_now_us();
    while ((uint32_t)(es_hal_now_us() - t) < us) {
    }
}

/* Waits for the next release; counts a miss if the task is already late. */
static void next_period(uint32_t *release, uint32_t period, int task)
{
    *release += period;
    if ((int32_t)(osKernelGetTickCount() - *release) >= 0) {
        deadline_miss[task]++;
        *release = osKernelGetTickCount() + 1u;
    }
    (void)osDelayUntil(*release);
}

/* ---- producers ----------------------------------------------------------- */
static void send_motor(int32_t sps)
{
    bus_msg_t m = { BUS_T_MOTOR, BUS_SRC_NAV, motor_seq++, g_step.epoch, es_hal_now_us(), sps };
    bus_msg_t old;

    m_sent++;
    if (osMessageQueuePut(motorq, &m, 0u, 0u) == osOK) return;
    if (osMessageQueueGet(motorq, &old, NULL, 0u) == osOK) m_drop++;   /* newest wins */
    if (osMessageQueuePut(motorq, &m, 0u, 0u) != osOK) m_fail++;
}

static void send_safety(int32_t code)
{
    bus_msg_t m = { BUS_T_SAFETY, BUS_SRC_NAV, 0u, g_step.epoch, es_hal_now_us(), code };
    int32_t was = osKernelLock();

    s_sent++;
    if (osMessageQueuePut(safeq, &m, 0u, 0u) == osOK) {
        (void)osEventFlagsSet(safeflags, F_SAFE_QUEUE);
    } else {                                  /* full: count it, never lose it */
        if (code == EV_FLOOD) s_pending_flood++; else s_pending_ping++;
        f_queue_overflow = 1u;                /* latched */
        (void)osEventFlagsSet(safeflags, F_SAFE_FALLBACK);
    }
    (void)osKernelRestoreLock(was);
}

/* ---- tasks --------------------------------------------------------------- */
static void t_safety(void *arg)
{
    uint32_t ticks_seen = 0u, ticks_time = 0u;
    bus_msg_t m;
    (void)arg;

    for (;;) {
        uint32_t f = osEventFlagsWait(safeflags, F_SAFE_QUEUE | F_SAFE_FALLBACK | F_SAFE_INV,
                                      osFlagsWaitAny, 5u);
        if ((f & osFlagsError) == 0u && (f & F_SAFE_INV) != 0u) {
            uint32_t t0 = es_hal_now_us();
            MARK_WAIT(1);
            lock_take();
            MARK_WAIT(0);
            uint32_t d = es_hal_now_us() - t0;
            lock_give();
            if (d < inv_min) inv_min = d;
            if (d > inv_max) inv_max = d;
            inv_sum += d;
            inv_n++;
        }
        while (osMessageQueueGet(safeq, &m, NULL, 0u) == osOK) {
            s_via_q++;
            if (m.arg == EV_PING) {
                uint32_t d = es_hal_now_us() - m.t_us;
                if (d > lat_max) lat_max = d;
                lat_n++;
            }
        }
        int32_t was = osKernelLock();
        s_via_fb += s_pending_flood + s_pending_ping;
        s_pending_flood = 0u;
        s_pending_ping = 0u;
        (void)osKernelRestoreLock(was);

        /* The step interrupt itself must stay alive. */
        uint32_t now = osKernelGetTickCount();
        if (g_step.ticks != ticks_seen) {
            ticks_seen = g_step.ticks;
            ticks_time = now;
        } else if (now - ticks_time > 5u && !g_step.latched) {
            step_inhibit_all();
            L_STEP_GPIO_Port->BRR = L_STEP_Pin;
            R_STEP_GPIO_Port->BRR = R_STEP_Pin;
            MOT_EN_GPIO_Port->BSRR = MOT_EN_Pin;
        }
    }
}

static void t_motor(void *arg)
{
    bus_msg_t m;
    (void)arg;

    for (;;) {
        uint32_t wait = slow_motor ? 0u : 10u;
        if (slow_motor) (void)osDelay(50u);          /* 20 Hz service rate */
        if (osMessageQueueGet(motorq, &m, NULL, wait) == osOK) {
            m_rx++;
            bus_class_t c = bus_classify(&motor_rx, &m, g_step.epoch, NULL);
            if (c == BUS_IN_ORDER || c == BUS_GAP) {
                for (unsigned ch = 0; ch < STEP_CHANNELS; ch++) {
                    step_cmd_t cmd = { m.seq, m.epoch, m.arg, 2000u, 0u, 200u };
                    (void)step_submit(&g_step, ch, &cmd);
                }
            }
        }
        step_dispatch(&g_step);
    }
}

static void t_sensor(void *arg)
{
    uint32_t release = osKernelGetTickCount(), n = 0u;
    (void)arg;

    for (;;) {
        es_hal_poll();
        if ((n++ & 1u) == 0u) enc_hal_poll();
        next_period(&release, 5u, T_SENSOR);
    }
}

static void t_nav(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t f = osEventFlagsWait(navflags, F_NAV_FLOOD | F_NAV_MEDIUM | F_NAV_LATENCY,
                                      osFlagsWaitAny, osWaitForever);
        if (f & osFlagsError) continue;
        if (f & F_NAV_MEDIUM) {                      /* medium-priority CPU load */
            MARK_MED(1);
            spin_us(10000u);
            MARK_MED(0);
        }
        if (f & F_NAV_FLOOD) {
            uint32_t release = osKernelGetTickCount(), bursts = 0u;
            for (uint32_t i = 0; i < 2000u; i++) {   /* 200 Hz for 10 s */
                send_motor(300);
                if ((i & 1u) == 0u && bursts < BURSTS) {
                    int32_t was = osKernelLock();    /* safety cannot run: queue fills */
                    for (int k = 0; k < 16; k++) send_safety(EV_FLOOD);
                    (void)osKernelRestoreLock(was);
                    bursts++;
                }
                next_period(&release, 5u, T_NAV);
            }
            flood_busy = 0u;
        }
        if (f & F_NAV_LATENCY) {
            while (latency_run) {
                send_safety(EV_PING);
                (void)osDelay(10u);
            }
        }
    }
}

/* ---- logger: the only task that uses the UART ---------------------------- */
static char line[96];
static unsigned len;

static void put_s(const char *s)
{
    while (*s && len < sizeof line - 2u) line[len++] = *s++;
}
static void put_u(const char *label, uint32_t v)
{
    char d[10];
    int n = 0;
    put_s(label);
    do { d[n++] = (char)('0' + v % 10u); v /= 10u; } while (v != 0u);
    while (n > 0 && len < sizeof line - 2u) line[len++] = d[--n];
}
static void flush(void)
{
    line[len++] = '\r';
    line[len++] = '\n';
    (void)HAL_UART_Transmit_IT(&huart2, (uint8_t *)line, (uint16_t)len);
    while (huart2.gState != HAL_UART_STATE_READY) (void)osDelay(1u);
    len = 0u;
}

static void test_flood(void)
{
    put_s("FLOOD running 10 s"); flush();
    (void)osMessageQueueReset(motorq);
    bus_rx_reset(&motor_rx, motor_seq);
    m_sent = m_rx = m_drop = m_fail = 0u;
    s_sent = s_via_q = s_via_fb = 0u;
    f_queue_overflow = 0u;
    slow_motor = 1u;
    flood_busy = 1u;
    (void)osEventFlagsSet(navflags, F_NAV_FLOOD);
    while (flood_busy) (void)osDelay(100u);
    (void)osDelay(400u);                             /* let the queues drain */
    slow_motor = 0u;
    put_u("MOTOR sent=", m_sent); put_u(" received=", m_rx); put_u(" dropped=", m_drop);
    put_u(" queued=", osMessageQueueGetCount(motorq)); put_u(" put_fail=", m_fail); flush();
    put_u("MOTOR sent-received-queued=", m_sent - m_rx - osMessageQueueGetCount(motorq));
    put_u(" rx_gap_total=", motor_rx.gap_total); flush();
    put_u("SAFETY sent=", s_sent); put_u(" via_queue=", s_via_q);
    put_u(" via_fallback=", s_via_fb); put_u(" lost=", s_sent - s_via_q - s_via_fb);
    put_u(" F_QUEUE_OVERFLOW=", f_queue_overflow); flush();
}

static void test_sequence(void)
{
    static const uint16_t seq[] = { 65534u, 65535u, 0u, 0u, 2u, 1u, 3u };
    bus_rx_t rx;
    bus_rx_reset(&rx, 65534u);
    for (unsigned i = 0; i <= sizeof seq / sizeof seq[0]; i++) {
        int stale = i == sizeof seq / sizeof seq[0];
        bus_msg_t m = { BUS_T_MOTOR, BUS_SRC_NAV, stale ? 4u : seq[i],
                        stale ? g_step.epoch - 1u : g_step.epoch, 0u, 0 };
        uint16_t gap;
        bus_class_t c = bus_classify(&rx, &m, g_step.epoch, &gap);
        put_u("SEQ ", m.seq); put_s(" -> "); put_s(bus_class_name(c));
        if (c == BUS_GAP) put_u(" n=", gap);
        flush();
    }
}

static void test_inversion(void)
{
#ifdef INVERSION_DEMO
    put_s("INVERSION build=DEMO (semaphore, no inheritance)"); flush();
#else
    put_s("INVERSION build=FIXED (mutex, inheritance)"); flush();
#endif
    inv_min = UINT32_MAX;
    inv_max = inv_sum = inv_n = 0u;
    for (uint32_t i = 0; i < INV_N; i++) {
        lock_take();
        MARK_HOLD(1);
        (void)osEventFlagsSet(safeflags, F_SAFE_INV);   /* high blocks on the lock */
        (void)osEventFlagsSet(navflags, F_NAV_MEDIUM);  /* medium becomes ready    */
        for (int k = 0; k < 20; k++) spin_us(100u);     /* ~2 ms of CPU work       */
        MARK_HOLD(0);
        lock_give();
        (void)osDelay(3u);
    }
    put_u("samples=", inv_n); put_u(" min_us=", inv_n ? inv_min : 0u);
    put_u(" avg_us=", inv_n ? inv_sum / inv_n : 0u); put_u(" max_us=", inv_max); flush();
}

static void test_log_burst(void)
{
    lat_max = lat_n = 0u;
    latency_run = 1u;
    (void)osEventFlagsSet(navflags, F_NAV_LATENCY);
    for (uint32_t i = 0; i < 200u; i++) {
        put_u("LOG BURST line ", i); put_s(" ................................"); flush();
    }
    latency_run = 0u;
    (void)osDelay(50u);
    put_u("safety events=", lat_n); put_u(" max_response_us=", lat_max);
    put_u(" bound_us=", RESPONSE_BOUND_US);
    put_s(lat_max <= RESPONSE_BOUND_US ? " PASS" : " FAIL"); flush();
}

static void report_stacks(void)
{
    for (int i = 0; i < T_COUNT; i++) {
        uint32_t size = app_thread_attr[i].stack_size;
        uint32_t unused = osThreadGetStackSpace(tid[i]);
        put_s("STACK "); put_s(app_thread_attr[i].name); put_u(" size=", size);
        put_u(" used=", size - unused); put_u(" unused_pct=", unused * 100u / size);
        put_u(" deadline_miss=", deadline_miss[i]); flush();
    }
}

static void t_health_log(void *arg)
{
    uint32_t last = 0u;
    (void)arg;

    put_s("keys: 1 flood  2 sequence  3 inversion  4 log burst  s stacks  e stop  c clear"); flush();
    for (;;) {
        if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE)) __HAL_UART_CLEAR_OREFLAG(&huart2);
        if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
            switch ((char)(huart2.Instance->RDR & 0xFFu)) {
            case '1': test_flood(); break;
            case '2': test_sequence(); break;
            case '3': test_inversion(); break;
            case '4': test_log_burst(); break;
            case 's': report_stacks(); break;
            case 'e': step_inhibit_all(); break;
            case 'c': (void)step_clear(&g_step); break;
            default: break;
            }
        }
        if (osKernelGetTickCount() - last >= 2000u) {
            es_reading_t r = es_hal_read();
            last = osKernelGetTickCount();
            put_u("alive ms=", last); put_u(" dist_mm=", r.distance_mm);
            put_u(" usable=", r.usable); put_u(" steps_latched=", g_step.latched);
            flush();
        }
        (void)osDelay(50u);
    }
}

void app_start(void)
{
    static const osThreadFunc_t entry[T_COUNT] = { t_safety, t_motor, t_sensor, t_nav, t_health_log };
    GPIO_InitTypeDef g = { 0 };

    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Pin = GPIO_PIN_5;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    HAL_GPIO_Init(GPIOB, &g);

    (void)osKernelInitialize();
    motorq = osMessageQueueNew(MOTORQ_LEN, sizeof(bus_msg_t), &app_motorq_attr);
    safeq = osMessageQueueNew(SAFEQ_LEN, sizeof(bus_msg_t), &app_safeq_attr);
    safeflags = osEventFlagsNew(&app_safeflags_attr);
    navflags = osEventFlagsNew(&app_navflags_attr);
    mutex = osMutexNew(&app_mutex_attr);
    sem = osSemaphoreNew(1u, 1u, &app_sem_attr);
    bus_rx_reset(&motor_rx, 0u);
    for (int i = 0; i < T_COUNT; i++) tid[i] = osThreadNew(entry[i], NULL, &app_thread_attr[i]);
    if (!motorq || !safeq || !safeflags || !navflags || !mutex || !sem ||
        !tid[T_SAFETY] || !tid[T_MOTOR] || !tid[T_SENSOR] || !tid[T_NAV] || !tid[T_LOG]) {
        Error_Handler();
    }
    (void)osKernelStart();
    Error_Handler();
    for (;;) {
    }
}
