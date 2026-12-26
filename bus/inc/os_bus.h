/* os_bus.h - message format and wrap-safe sequence classification (portable). */
#ifndef OS_BUS_H
#define OS_BUS_H

#include <stdint.h>

enum { BUS_T_MOTOR = 1, BUS_T_SAFETY = 2 };
enum { BUS_SRC_NAV = 1, BUS_SRC_SENSOR = 2 };

typedef struct {
    uint8_t  type, src;
    uint16_t seq;
    uint32_t epoch;
    uint32_t t_us;
    int32_t  arg;           /* motor speed or safety event code */
} bus_msg_t;

typedef enum {
    BUS_IN_ORDER, BUS_GAP, BUS_DUPLICATE, BUS_REORDERED, BUS_STALE_EPOCH, BUS_CLASSES
} bus_class_t;

typedef struct {
    uint16_t last;          /* newest sequence number seen */
    uint32_t seen;          /* bit i set: (last - i) has been received */
    uint32_t count[BUS_CLASSES];
    uint32_t gap_total;     /* messages skipped, summed over all gaps */
} bus_rx_t;

/* expected = the first sequence number that should arrive */
void bus_rx_reset(bus_rx_t *r, uint16_t expected);
bus_class_t bus_classify(bus_rx_t *r, const bus_msg_t *m, uint32_t epoch, uint16_t *gap);
const char *bus_class_name(bus_class_t c);

#endif
