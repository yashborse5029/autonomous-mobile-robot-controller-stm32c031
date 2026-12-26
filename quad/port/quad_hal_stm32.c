/* quad_hal_stm32.c - encoder glue. CubeMX: PB0..PB3 as EXTI (both edges, pull-up),
 * labelled ENCL_CLK, ENCL_DT, ENCR_CLK, ENCR_DT. PA1 and PA4 are set up here. */
#include "main.h"
#include "echo_sentinel.h"
#include "quad.h"
#include <stdio.h>

#define MOTOR_SW_PIN  GPIO_PIN_1   /* PA1, button to GND: held = "motor commanded on" */
#define ISR_MARK_PIN  GPIO_PIN_4   /* PA4, high while an encoder ISR runs */
#define IRQ_OVERHEAD_CYCLES 32u    /* M0+ exception entry + exit, not seen by SysTick */

static quad_ch_t s_left, s_right;
static volatile uint32_t s_isr_max_cycles, s_isr_count;
static int s_motor_override = -1;   /* -1: use the PA1 button (Task 2) */

static uint8_t pins(uint32_t idr, uint32_t clk, uint32_t dt)
{
    return (uint8_t)(((idr & clk) ? 2u : 0u) | ((idr & dt) ? 1u : 0u));
}

static void isr(quad_ch_t *c, uint32_t clk, uint32_t dt)
{
    uint32_t start = SysTick->VAL;           /* down counter at core clock */

    GPIOA->BSRR = ISR_MARK_PIN;
    /* Clear BEFORE reading, so an edge arriving later raises the IRQ again. */
    __HAL_GPIO_EXTI_CLEAR_RISING_IT(clk | dt);
    __HAL_GPIO_EXTI_CLEAR_FALLING_IT(clk | dt);
    quad_on_sample(c, pins(GPIOB->IDR, clk, dt), es_hal_now_us());
    GPIOA->BRR = ISR_MARK_PIN;

    uint32_t end = SysTick->VAL;
    uint32_t used = (start >= end) ? start - end : start + SysTick->LOAD + 1u - end;
    used += IRQ_OVERHEAD_CYCLES;
    if (used > s_isr_max_cycles) {
        s_isr_max_cycles = used;
    }
    s_isr_count++;
}

void enc_hal_left_irq(void)  { isr(&s_left,  ENCL_CLK_Pin, ENCL_DT_Pin); }
void enc_hal_right_irq(void) { isr(&s_right, ENCR_CLK_Pin, ENCR_DT_Pin); }

void enc_hal_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    g.Pin = MOTOR_SW_PIN;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = ISR_MARK_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);

    __disable_irq();
    uint32_t idr = GPIOB->IDR;
    uint32_t now = es_hal_now_us();
    quad_init(&s_left,  pins(idr, ENCL_CLK_Pin, ENCL_DT_Pin), 0, now);
    quad_init(&s_right, pins(idr, ENCR_CLK_Pin, ENCR_DT_Pin), 0, now);
    __enable_irq();
}

void enc_hal_poll(void)
{
    bool moving = (s_motor_override >= 0) ? s_motor_override != 0
                  : HAL_GPIO_ReadPin(GPIOA, MOTOR_SW_PIN) == GPIO_PIN_RESET;
    uint32_t now = es_hal_now_us();

    quad_set_motor(&s_left, moving, now);
    quad_set_motor(&s_right, moving, now);
    quad_update(&s_left, now);
    quad_update(&s_right, now);
}

static int channel(char *buf, size_t n, char name, const quad_ch_t *c)
{
    quad_snapshot_t s = quad_read(c);
    int32_t v = 0;
    char vel[12] = "UNK";

    if (quad_velocity(c, &v)) {
        snprintf(vel, sizeof vel, "%ld", (long)v);
    }
    return snprintf(buf, n, "%c=%ld v=%s inv=%lu f=%lu tf=%lu tm=%lu | ", name,
                    (long)s.position, vel, (unsigned long)s.invalid_count,
                    (unsigned long)c->faults, (unsigned long)(c->t_fault_us / 1000u),
                    (unsigned long)(c->t_motion_us / 1000u));
}

int enc_hal_report(char *buf, size_t n)
{
    int len = snprintf(buf, n, "ms=%lu ", (unsigned long)(es_hal_now_us() / 1000u));

    len += channel(buf + len, n - (size_t)len, 'L', &s_left);
    len += channel(buf + len, n - (size_t)len, 'R', &s_right);
    len += snprintf(buf + len, n - (size_t)len, "mv=%d isr=%lu cyc=%lu\r\n",
                    (int)s_left.moving, (unsigned long)s_isr_count,
                    (unsigned long)s_isr_max_cycles);
    return len;
}

/* Added for Task 5. Call these from the same task as enc_hal_poll, except get. */
void enc_hal_set_motor(bool moving) { s_motor_override = moving ? 1 : 0; }

void enc_hal_get(int32_t pos[2], uint32_t *faults)
{
    pos[0] = quad_read(&s_left).position;
    pos[1] = quad_read(&s_right).position;
    *faults = s_left.faults | s_right.faults;
}

void enc_hal_clear(void)
{
    quad_clear_faults(&s_left);
    quad_clear_faults(&s_right);
}
