/* rtos_storage.c - static memory for all RTOS objects. This is the only application
 * file that includes FreeRTOS headers, and only for the control-block TYPES. */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "app.h"
#include "os_bus.h"

/* Stack sizes in bytes. Tune from the 's' report: keep at least 25 % unused. */
#define SZ_SAFETY 640u
#define SZ_MOTOR  640u
#define SZ_SENSOR 640u
#define SZ_NAV    640u
#define SZ_LOG    896u

static StaticTask_t tcb[T_COUNT];
static uint64_t st_safety[SZ_SAFETY / 8u], st_motor[SZ_MOTOR / 8u],
                st_sensor[SZ_SENSOR / 8u], st_nav[SZ_NAV / 8u], st_log[SZ_LOG / 8u];

#define ATTR(i, nm, stack, prio) { .name = nm, .cb_mem = &tcb[i], .cb_size = sizeof tcb[i], \
    .stack_mem = stack, .stack_size = sizeof stack, .priority = prio }

const osThreadAttr_t app_thread_attr[T_COUNT] = {
    [T_SAFETY] = ATTR(T_SAFETY, "t_safety", st_safety, osPriorityRealtime),
    [T_MOTOR]  = ATTR(T_MOTOR,  "t_motor",  st_motor,  osPriorityHigh),
    [T_SENSOR] = ATTR(T_SENSOR, "t_sensor", st_sensor, osPriorityAboveNormal),
    [T_NAV]    = ATTR(T_NAV,    "t_nav",    st_nav,    osPriorityNormal),
    [T_LOG]    = ATTR(T_LOG,    "t_health", st_log,    osPriorityLow),
};

static StaticQueue_t motorq_cb, safeq_cb;
static uint8_t motorq_mem[MOTORQ_LEN * sizeof(bus_msg_t)];
static uint8_t safeq_mem[SAFEQ_LEN * sizeof(bus_msg_t)];
const osMessageQueueAttr_t app_motorq_attr = { .cb_mem = &motorq_cb, .cb_size = sizeof motorq_cb,
    .mq_mem = motorq_mem, .mq_size = sizeof motorq_mem };
const osMessageQueueAttr_t app_safeq_attr = { .cb_mem = &safeq_cb, .cb_size = sizeof safeq_cb,
    .mq_mem = safeq_mem, .mq_size = sizeof safeq_mem };

static StaticEventGroup_t safeflags_cb, navflags_cb;
const osEventFlagsAttr_t app_safeflags_attr = { .cb_mem = &safeflags_cb, .cb_size = sizeof safeflags_cb };
const osEventFlagsAttr_t app_navflags_attr = { .cb_mem = &navflags_cb, .cb_size = sizeof navflags_cb };

static StaticSemaphore_t mutex_cb, sem_cb;
const osMutexAttr_t app_mutex_attr = { .attr_bits = osMutexPrioInherit,
    .cb_mem = &mutex_cb, .cb_size = sizeof mutex_cb };
const osSemaphoreAttr_t app_sem_attr = { .cb_mem = &sem_cb, .cb_size = sizeof sem_cb };
