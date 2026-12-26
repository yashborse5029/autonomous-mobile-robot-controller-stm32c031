#ifndef NAV_APP_H
#define NAV_APP_H
#include <stdint.h>
#include "cmsis_os2.h"

enum { N_SAFETY, N_MOTOR, N_SENSOR, N_NAV, N_LOG, N_TASKS };
typedef struct { uint8_t type, a, b; uint32_t ms; } nav_event_msg_t;
#define EVQ_LEN 8u

extern const osThreadAttr_t nav_thread_attr[N_TASKS];
extern const osMessageQueueAttr_t nav_evq_attr;
extern const osEventFlagsAttr_t nav_hb_attr;

/* Call from the END of EXTI4_15_IRQHandler: posts the E-stop event to the supervisor. */
void nav_exti_post(void);
#endif
