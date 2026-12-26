/* echo_sentinel.h - ECHO SENTINEL, distrustful HC-SR04 driver (Task 1).
 * Integer only, no heap, no blocking waits.
 *
 * Concurrency contract:
 *   es_start / es_service / es_on_edge : must be serialised by the caller
 *                                        (on target: interrupts masked or same-priority ISRs)
 *   es_process                         : ONE thread context only (the same one calling es_start)
 *   es_read                            : any context, lock-free
 */
#ifndef ECHO_SENTINEL_H
#define ECHO_SENTINEL_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

#define ES_TRIG_US            12u     /* HC-SR04 needs >= 10 us                 */
#define ES_PERIOD_US          65000u  /* datasheet: cycle must be over 60 ms    */
#define ES_RISE_TIMEOUT_US    5000u
#define ES_FALL_TIMEOUT_US    30000u
#define ES_MIN_MM             20u
#define ES_MAX_MM             4000u
#define ES_MEDIAN_N           5u
#define ES_MIN_FILL           3u      /* samples needed before first output     */
#define ES_SLEW_MM_PER_MS     2u      /* 2 m/s closing speed                    */
#define ES_SLEW_MARGIN_MM     50u
#define ES_GATE_CONFIRM       2u      /* 2nd consecutive jump is believed       */
#define ES_SPIKE_MM           410u    /* raw vs median: larger is a spike       */
#define ES_HISTORY_US         500000u /* older filter history is discarded      */
#define ES_STALE_US           250000u
#define ES_FAULT_STREAK       5u
#define ES_RECOVER_STREAK     3u

typedef enum {
    ES_IDLE = 0, ES_TRIGGERING, ES_WAIT_RISE, ES_WAIT_FALL, ES_COMPLETE, ES_ERROR
} es_state_t;

typedef enum {
    ES_OK = 0,
    ES_NO_DATA,        /* nothing accepted yet (also warm-up)   */
    ES_STUCK_LOW,
    ES_NO_ECHO_TIMEOUT,
    ES_STUCK_HIGH,     /* echo already high before trigger      */
    ES_OUT_OF_RANGE,
    ES_OUTLIER_REJECTED,        /* rejected by the slew gate             */
    ES_STALE,          /* computed at read time only            */
    ES_SENSOR_FAULT
} es_status_t;

typedef struct {
    uint32_t distance_mm;    /* last ACCEPTED filtered distance          */
    uint32_t raw_mm;         /* this cycle, 0 if no echo width           */
    uint32_t t_capture_us; /* time of the echo behind distance_mm      */
    uint32_t status;         /* es_status_t                              */
    uint32_t has_value;      /* distance_mm is meaningful                */
    uint32_t invalid_streak;
    uint32_t seq;            /* completed cycles                         */
} es_snapshot_t;

#define ES_SNAP_WORDS 7u
_Static_assert(sizeof(es_snapshot_t) == ES_SNAP_WORDS * sizeof(uint32_t), "snapshot size");

/* Double buffer selected by the low bit of a sequence counter. */
typedef struct {
    atomic_uint seq;
    atomic_uint word[2][ES_SNAP_WORDS];
} es_exchange_t;

typedef struct {
    /* measurement FSM */
    volatile es_state_t state;
    uint32_t trig_us, wait_us, rise_us, fall_us;
    es_status_t error;
    uint32_t spurious_edges;
    /* filter (owned by es_process) */
    uint32_t win[ES_MEDIAN_N];
    uint32_t win_count, win_next;
    uint32_t gate_rejects, valid_streak;
    uint32_t last_echo_us;   /* newest in-range echo, accepted or not */
    bool fault;
    es_snapshot_t cur;
    /* publication */
    es_exchange_t xch;
    atomic_uint stale_latch; /* cycle number already seen stale (0 = none) */
} es_ctx_t;

typedef struct {
    uint32_t distance_mm, raw_mm, age_us, seq, t_capture_us;
    es_status_t status;      /* as seen NOW (includes STALE, SENSOR_FAULT) */
    es_status_t last_cycle;  /* what the latest measurement cycle reported */
    bool usable;             /* the ONLY permission to act on distance_mm */
} es_reading_t;

typedef uint32_t (*es_clock_fn)(void);

void     es_init(es_ctx_t *c);
bool     es_start(es_ctx_t *c, uint32_t now_us, bool echo_high);
void     es_service(es_ctx_t *c, uint32_t now_us);
void     es_on_edge(es_ctx_t *c, uint32_t now_us, bool rising);
bool     es_process(es_ctx_t *c);
bool     es_trig_level(const es_ctx_t *c);
es_reading_t es_read(es_ctx_t *c, es_clock_fn clock);
uint32_t es_us_to_mm(uint32_t echo_us);
uint32_t es_age_us(es_ctx_t *c, es_clock_fn clock);
const char *es_status_name(es_status_t s);

void es_exchange_publish(es_exchange_t *x, const es_snapshot_t *s);
void es_exchange_read(const es_exchange_t *x, es_snapshot_t *out);

/* STM32 port (echo_sentinel_hal_stm32.c) */
bool         es_hal_init(void);
void         es_hal_poll(void);
es_reading_t es_hal_read(void);
uint32_t     es_hal_now_us(void);
void         es_hal_tim14_irq(void);
void         es_hal_exti_irq(void);

#endif
