/* quad.h - QUADRATURE WITNESS. One quad_ch_t per wheel; channels share nothing.
 * quad_on_sample : the channel's ISR only (single writer)
 * quad_read/delta: any context
 * set_motor/update/velocity/faults : one thread context
 */
#ifndef QUAD_H
#define QUAD_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_config.h"

#define QUAD_INVALID           2
#define ENC_FAULT              1u
#define ENC_UNEXPECTED_MOTION  2u

typedef struct {
    int32_t  position;
    uint32_t t_edge_us;      /* time of the last valid count */
    uint32_t invalid_count;
    int32_t  direction;      /* +1, -1, 0 = none yet */
} quad_snapshot_t;

typedef struct {
    /* ISR side */
    uint8_t ab;
    uint32_t position, t_edge_us, invalid_count;
    int32_t direction;
    atomic_uint seq;
    atomic_uint word[2][4];
    /* thread side */
    bool moving, armed, vel_known;
    uint32_t stop_us, vel_t0, inv_t0, inv_mark;
    int32_t idle_mark, vel_mark, vel_cps;
    uint32_t faults, t_fault_us, t_motion_us;
} quad_ch_t;

int     quad_step(uint8_t prev_ab, uint8_t next_ab);   /* -1, 0, +1, QUAD_INVALID */
void    quad_init(quad_ch_t *c, uint8_t ab, int32_t position, uint32_t now_us);
void    quad_on_sample(quad_ch_t *c, uint8_t ab, uint32_t now_us);
quad_snapshot_t quad_read(const quad_ch_t *c);
int32_t quad_delta(const quad_ch_t *c, int32_t mark);
void    quad_set_motor(quad_ch_t *c, bool moving, uint32_t now_us);
void    quad_update(quad_ch_t *c, uint32_t now_us);
bool    quad_velocity(const quad_ch_t *c, int32_t *counts_per_s);
void    quad_clear_faults(quad_ch_t *c);

/* STM32 port */
void enc_hal_init(void);                 /* after es_hal_init (shares its 1 us clock) */
void enc_hal_poll(void);
int  enc_hal_report(char *buf, size_t n);
void enc_hal_left_irq(void);
void enc_hal_right_irq(void);

#endif
