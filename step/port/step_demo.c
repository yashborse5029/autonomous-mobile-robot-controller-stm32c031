/* step_demo.c - one-key scenarios typed in the serial monitor. Not part of the engine. */
#include "main.h"
#include "step.h"
#include <stdio.h>

extern UART_HandleTypeDef huart2;

static uint32_t s_seq, s_last_print, s_tick_seen, s_tick_ms;
static bool s_hold;

static void cmd(unsigned ch, int32_t sps, uint32_t accel, uint32_t steps, uint32_t ttl)
{
    step_cmd_t c = { ++s_seq, g_step.epoch, sps, accel, steps, ttl };
    (void)step_submit(&g_step, ch, &c);
}

static void key(char k)
{
    switch (k) {
    case '1': cmd(STEP_L, 800, 2000, 0, 5000);  cmd(STEP_R, 300, 2000, 0, 5000); break;
    case '2': cmd(STEP_L, 800, 2000, 400, 5000); cmd(STEP_R, 300, 1000, 200, 5000); break;
    case '3': cmd(STEP_L, 800, 2000, 0, 1000);  cmd(STEP_R, 800, 2000, 0, 1000); break;
    case 'd': cmd(STEP_L, -500, 2000, 0, 3000); cmd(STEP_R, -500, 2000, 0, 3000); break;
    case 'x': cmd(STEP_L, 0, 2000, 0, 1000);    cmd(STEP_R, 0, 2000, 0, 1000); break;
    case 'q': /* five commands held in the queue */
        s_hold = true;
        for (int i = 0; i < 5; i++) cmd((unsigned)(i & 1), 800, 2000, 0, 5000);
        break;
    case 'g': s_hold = false; break;
    case 'e': step_inhibit_all(); break;
    case 'c': (void)step_clear(&g_step); break;
    case 'f': step_freeze(&g_step, STEP_R, true); break;
    case 'u': step_freeze(&g_step, STEP_R, false); break;
    default: break;
    }
}

static const char *event_name(uint32_t t)
{
    static const char *const n[] = { "?", "REJECT_STALE", "REJECT_INHIBITED",
        "REJECT_INVALID", "INHIBIT", "CLEAR", "TTL_EXPIRED", "HEALTH", "DONE" };
    return (t < sizeof n / sizeof n[0]) ? n[t] : "?";
}

void step_demo_poll(void)
{
    static char line[128];
    step_event_t ev;
    uint32_t now = HAL_GetTick();

    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
    }
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
        key((char)(huart2.Instance->RDR & 0xFFu));
    }
    if (!s_hold) {
        step_dispatch(&g_step);
    }
    /* Second line of defence: the tick interrupt itself has stopped. */
    if (g_step.ticks != s_tick_seen) {
        s_tick_seen = g_step.ticks;
        s_tick_ms = now;
    } else if (now - s_tick_ms > 5u && !g_step.latched) {
        step_inhibit_all();
        L_STEP_GPIO_Port->BRR = L_STEP_Pin;
        R_STEP_GPIO_Port->BRR = R_STEP_Pin;
        MOT_EN_GPIO_Port->BSRR = MOT_EN_Pin;
    }

    if (huart2.gState != HAL_UART_STATE_READY) {
        return;
    }
    int n = 0;
    if (step_pop_event(&g_step, &ev)) {
        n = snprintf(line, sizeof line, "EVENT t=%lu ms %s ch=%c arg=%lu epoch=%lu\r\n",
                     (unsigned long)(ev.tick / (STEP_TICK_HZ / 1000u)), event_name(ev.type),
                     ev.ch ? 'R' : 'L', (unsigned long)ev.arg, (unsigned long)g_step.epoch);
    } else if (now - s_last_print >= 500u) {
        uint32_t s[STEP_CHANNELS];
        step_snapshot(&g_step, s);
        s_last_print = now;
        n = snprintf(line, sizeof line,
                     "L=%lu@%lu R=%lu@%lu ep=%lu lat=%d stale=%lu inh=%lu cyc=%lu\r\n",
                     (unsigned long)s[0], (unsigned long)(g_step.ch[0].speed_m / 1000u),
                     (unsigned long)s[1], (unsigned long)(g_step.ch[1].speed_m / 1000u),
                     (unsigned long)g_step.epoch, (int)g_step.latched,
                     (unsigned long)g_step.stale_rejects,
                     (unsigned long)g_step.inhibit_rejects,
                     (unsigned long)g_step_isr_max_cycles);
    }
    if (n > 0) {
        HAL_UART_Transmit_IT(&huart2, (uint8_t *)line, (uint16_t)n);
    }
}
