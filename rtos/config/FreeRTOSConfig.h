/* FreeRTOSConfig.h - STM32C031C6 (Cortex-M0+), static allocation only, CMSIS-RTOS2. */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>
extern uint32_t SystemCoreClock;

#ifndef CMSIS_device_header
#define CMSIS_device_header                     "stm32c0xx.h"
#endif

#define configCPU_CLOCK_HZ                      (SystemCoreClock)
#define configTICK_RATE_HZ                      1000
#define configUSE_PREEMPTION                    1
#define configUSE_TIME_SLICING                  1
#define configMAX_PRIORITIES                    56   /* required by CMSIS-RTOS2 */
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0    /* M0+ has no CLZ */
#define configMINIMAL_STACK_SIZE                96   /* words */
#define configMAX_TASK_NAME_LEN                 12
#define configTICK_TYPE_WIDTH_IN_BITS           TICK_TYPE_WIDTH_32_BITS
#define configENABLE_MPU                        0

/* No heap: every object is supplied by the application. */
#define configSUPPORT_STATIC_ALLOCATION         1
#define configSUPPORT_DYNAMIC_ALLOCATION        0
#define configKERNEL_PROVIDED_STATIC_MEMORY     1    /* idle task memory */

#define configUSE_MUTEXES                       1    /* priority inheritance */
#define configUSE_RECURSIVE_MUTEXES             1
#define configUSE_COUNTING_SEMAPHORES           1
#define configQUEUE_REGISTRY_SIZE               0
#define configUSE_TASK_NOTIFICATIONS            1
#define configUSE_TRACE_FACILITY                1
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_TICKLESS_IDLE                 0

/* Software timers are not used (saves a task and its stack). */
#define configUSE_TIMERS                        0
#define configTIMER_TASK_STACK_DEPTH            96   /* unused; the kernel source names it */
#define configTIMER_TASK_PRIORITY               2
#define configTIMER_QUEUE_LENGTH                4
#define configUSE_OS2_TIMER                     0
#define configUSE_OS2_EVENTFLAGS_FROM_ISR       0    /* ISRs use thread flags or queues */

#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskAbortDelay                 1
#define INCLUDE_xTaskDelayUntil                 1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_eTaskGetState                   1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xSemaphoreGetMutexHolder        1

#define configCHECK_HANDLER_INSTALLATION 0

static inline void rtos_report(char c)
{
    while ((*(volatile uint32_t *)0x4000441CUL & 0x80UL) == 0UL) { }
    *(volatile uint32_t *)0x40004428UL = (uint32_t)c;
}

#define configASSERT(x) do { if (!(x)) { rtos_report('!'); rtos_report('A'); __asm volatile("cpsid i"); for (;;) {} } } while (0)

/* cmsis_os2.c owns SysTick_Handler and calls the kernel tick under this name. */
#define SysTick_Handler                         xPortSysTickHandler

#endif