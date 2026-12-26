#ifndef APP_H
#define APP_H
#include "cmsis_os2.h"

/* Call once from main() after all hardware init. Never returns. */
__attribute__((noreturn)) void app_start(void);

/* rtos_storage.c: every RTOS object's memory is defined there. */
enum { T_SAFETY, T_MOTOR, T_SENSOR, T_NAV, T_LOG, T_COUNT };
extern const osThreadAttr_t app_thread_attr[T_COUNT];
extern const osMessageQueueAttr_t app_motorq_attr, app_safeq_attr;
extern const osEventFlagsAttr_t app_safeflags_attr, app_navflags_attr;
extern const osMutexAttr_t app_mutex_attr;
extern const osSemaphoreAttr_t app_sem_attr;

#define MOTORQ_LEN 4u
#define SAFEQ_LEN  8u
#endif
