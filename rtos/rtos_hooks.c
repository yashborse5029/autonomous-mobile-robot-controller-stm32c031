#include "FreeRTOS.h"
#include "task.h"

/* A stack overflow is unrecoverable: stop with interrupts off. */
void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}
