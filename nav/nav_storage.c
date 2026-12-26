/* nav_storage.c - static memory for every RTOS object used by Task 5. */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "event_groups.h"
#include "nav_app.h"

static StaticTask_t tcb[N_TASKS];
static uint64_t s0[96], s1[72], s2[80], s3[56], s4[112];   /* 8-byte units */

#define ATTR(i, nm, st, pr) { .name = nm, .cb_mem = &tcb[i], .cb_size = sizeof tcb[i], \
    .stack_mem = st, .stack_size = sizeof st, .priority = pr }

const osThreadAttr_t nav_thread_attr[N_TASKS] = {
    ATTR(N_SAFETY, "t_safety", s0, osPriorityRealtime),
    ATTR(N_MOTOR,  "t_motor",  s1, osPriorityHigh),
    ATTR(N_SENSOR, "t_sensor", s2, osPriorityAboveNormal),
    ATTR(N_NAV,    "t_nav",    s3, osPriorityNormal),
    ATTR(N_LOG,    "t_log",    s4, osPriorityLow),
};

static StaticQueue_t evq_cb;
static uint8_t evq_mem[EVQ_LEN * sizeof(nav_event_msg_t)];
const osMessageQueueAttr_t nav_evq_attr = { .cb_mem = &evq_cb, .cb_size = sizeof evq_cb,
    .mq_mem = evq_mem, .mq_size = sizeof evq_mem };

static StaticEventGroup_t hb_cb;
const osEventFlagsAttr_t nav_hb_attr = { .cb_mem = &hb_cb, .cb_size = sizeof hb_cb };
