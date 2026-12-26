#include "os_bus.h"
#include <string.h>

void bus_rx_reset(bus_rx_t *r, uint16_t expected)
{
    memset(r, 0, sizeof *r);
    r->last = (uint16_t)(expected - 1u);
    r->seen = 0xFFFFFFFFu;
}

bus_class_t bus_classify(bus_rx_t *r, const bus_msg_t *m, uint32_t epoch, uint16_t *gap)
{
    bus_class_t c;
    uint16_t ahead = (uint16_t)(m->seq - r->last);   /* modulo 65536 */

    if (gap) *gap = 0u;
    if (m->epoch != epoch) {
        c = BUS_STALE_EPOCH;             /* does not move the sequence window */
    } else if (ahead != 0u && ahead < 0x8000u) {
        c = (ahead == 1u) ? BUS_IN_ORDER : BUS_GAP;
        if (c == BUS_GAP) {
            r->gap_total += ahead - 1u;
            if (gap) *gap = (uint16_t)(ahead - 1u);
        }
        r->seen = (ahead < 32u) ? (r->seen << ahead) | 1u : 1u;
        r->last = m->seq;
    } else {
        uint16_t behind = (uint16_t)(r->last - m->seq);
        if (behind < 32u && (r->seen & (1uL << behind)) != 0u) {
            c = BUS_DUPLICATE;
        } else {
            c = BUS_REORDERED;           /* late arrival of a missing message */
            if (behind < 32u) r->seen |= 1uL << behind;
        }
    }
    r->count[c]++;
    return c;
}

const char *bus_class_name(bus_class_t c)
{
    static const char *const n[BUS_CLASSES] =
        { "IN_ORDER", "GAP", "DUPLICATE", "REORDERED", "STALE_EPOCH" };
    return ((unsigned)c < BUS_CLASSES) ? n[c] : "?";
}
