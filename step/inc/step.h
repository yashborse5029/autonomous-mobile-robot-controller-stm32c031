/* step.h - STEP ENGINE: two A4988 drivers from one 20 kHz tick. Integer only. */
#ifndef STEP_H
#define STEP_H

#include <stdbool.h>
#include <stdint.h>

#define STEP_TICK_HZ      5000u  /* 200 us tick; STEP high lasts exactly 1 tick  */
#define STEP_PROFILE_DIV  5u     /* speed profile updates every 1 ms            */
#define STEP_MAX_SPS      2000u
#define STEP_MAX_ACCEL    20000u
#define STEP_DIR_WAIT     2u      /* ticks after DIR change (>= 200 ns needed)   */
#define STEP_EN_WAIT      5u     /* ticks after enabling the driver (1 ms)      */
#define STEP_HEALTH_TICKS 5u     /* missed channel ticks before inhibit (1 ms)  */
#define STEP_QUEUE_LEN    8u
#define STEP_EVENTS       16u

enum { STEP_L = 0, STEP_R = 1, STEP_CHANNELS = 2 };

typedef struct {
    uint32_t seq, epoch;
    int32_t  target_speed_sps;   /* sign = direction */
    uint32_t accel_sps2;
    uint32_t steps;              /* 0 = continuous */
    uint32_t ttl_ms;             /* 1..600000 */
} step_cmd_t;

typedef enum {
    EV_REJECT_STALE = 1, EV_REJECT_INHIBITED, EV_REJECT_INVALID,
    EV_INHIBIT, EV_CLEAR, EV_TTL, EV_HEALTH, EV_DONE
} step_event_type_t;

typedef struct { uint32_t tick, type, ch, arg; } step_event_t;

typedef struct {
    uint32_t speed_m;            /* milli-steps/s, magnitude */
    uint32_t goal_sps, accel;
    uint32_t acc, remaining, ttl_ticks;
    uint32_t steps_emitted;
    uint32_t heartbeat, seen, missed;
    uint8_t  dir, want_dir;      /* 1 = forward */
    uint8_t  step_high, dir_wait, counted, frozen;
} step_channel_t;

typedef struct {
    step_channel_t ch[STEP_CHANNELS];
    struct { uint8_t ch; step_cmd_t cmd; } q[STEP_QUEUE_LEN];
    uint32_t q_head, q_count;
    step_event_t ev[STEP_EVENTS];
    uint32_t ev_head, ev_count;
    volatile uint32_t ticks;
    uint32_t epoch, stale_rejects, inhibit_rejects, invalid_rejects;
    uint32_t en_wait;
    bool latched, health_fault, enabled;
} step_engine_t;

/* The port supplies these (interrupt mask on target). */
uint32_t step_port_lock(void);
void     step_port_unlock(uint32_t key);

void step_init(step_engine_t *e);
void step_tick(step_engine_t *e);                 /* timer ISR, 20 kHz */
bool step_submit(step_engine_t *e, unsigned ch, const step_cmd_t *cmd);
void step_dispatch(step_engine_t *e);             /* applies queued commands */
void step_inhibit(step_engine_t *e);              /* any context */
bool step_clear(step_engine_t *e);
void step_snapshot(const step_engine_t *e, uint32_t out[STEP_CHANNELS]);
bool step_pop_event(step_engine_t *e, step_event_t *out);
void step_freeze(step_engine_t *e, unsigned ch, bool frozen);  /* test hook */

/* STM32 port */
void step_hal_init(void);
void step_hal_irq(void);
void step_inhibit_all(void);                      /* ISR callable */
void step_demo_poll(void);
extern step_engine_t g_step;
extern volatile uint32_t g_step_isr_max_cycles;

#endif
