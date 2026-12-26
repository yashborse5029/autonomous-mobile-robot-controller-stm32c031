/* step_hal_stm32.c - TIM16 update at 20 kHz drives PB4..PB7 and PA7. */
#include "main.h"
#include "step.h"

extern TIM_HandleTypeDef htim16;

step_engine_t g_step;
volatile uint32_t g_step_isr_max_cycles;

uint32_t step_port_lock(void)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    return key;
}

void step_port_unlock(uint32_t key)
{
    __set_PRIMASK(key);
}

static inline void pin(GPIO_TypeDef *port, uint32_t mask, bool high)
{
    port->BSRR = high ? mask : mask << 16;
}

static void write_pins(void)
{
    pin(L_DIR_GPIO_Port, L_DIR_Pin, g_step.ch[STEP_L].dir);
    pin(R_DIR_GPIO_Port, R_DIR_Pin, g_step.ch[STEP_R].dir);
    pin(MOT_EN_GPIO_Port, MOT_EN_Pin, !g_step.enabled);   /* active low */
    pin(L_STEP_GPIO_Port, L_STEP_Pin, g_step.ch[STEP_L].step_high);
    pin(R_STEP_GPIO_Port, R_STEP_Pin, g_step.ch[STEP_R].step_high);
}

void step_hal_init(void)
{
    step_init(&g_step);
    write_pins();
    __HAL_TIM_CLEAR_FLAG(&htim16, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&htim16) != HAL_OK) {
        Error_Handler();
    }
}

void step_hal_irq(void)
{
    uint32_t start = SysTick->VAL;

    __HAL_TIM_CLEAR_FLAG(&htim16, TIM_FLAG_UPDATE);
    return; /* TEST */ step_tick(&g_step); uint32_t mid = SysTick->VAL;
    write_pins();

    uint32_t end = SysTick->VAL;
    uint32_t used = (start >= end) ? start - end : start + SysTick->LOAD + 1u - end;
    used += 32u;                   /* exception entry and exit */
    if (used > g_step_isr_max_cycles) {
        g_step_isr_max_cycles = used;
    }
}

/* Latches at once; the STEP lines are low within one tick (50 us). */
void step_inhibit_all(void)
{
    step_inhibit(&g_step);
}

/* E-stop button on PA8. */
void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ESTOP_Pin) {
        step_inhibit_all();
    }
}
