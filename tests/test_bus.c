#include "os_bus.h"
#include <stdio.h>

static unsigned checks, fails;
#define CHECK(x) do { checks++; if (!(x)) { fails++; printf("FAIL line %d\n", __LINE__); } } while (0)

static bus_rx_t rx;
static void feed(uint16_t seq, uint32_t epoch, bus_class_t want, uint16_t want_gap)
{
    bus_msg_t m = { BUS_T_MOTOR, BUS_SRC_NAV, seq, epoch, 0u, 0 };
    uint16_t gap;
    bus_class_t c = bus_classify(&rx, &m, 7u, &gap);
    printf("  seq=%5u epoch=%u -> %-11s gap=%u\n", seq, (unsigned)epoch, bus_class_name(c), gap);
    CHECK(c == want && gap == want_gap);
}

int main(void)
{
    printf("M4.3 classification\n");
    bus_rx_reset(&rx, 65533u);
    feed(65533u, 7u, BUS_IN_ORDER, 0u);
    feed(65534u, 7u, BUS_IN_ORDER, 0u);
    feed(65535u, 7u, BUS_IN_ORDER, 0u);
    feed(0u,     7u, BUS_IN_ORDER, 0u);      /* wrap */
    feed(0u,     7u, BUS_DUPLICATE, 0u);
    feed(2u,     7u, BUS_GAP, 1u);           /* 1 missing */
    feed(1u,     7u, BUS_REORDERED, 0u);     /* arrives late */
    feed(1u,     7u, BUS_DUPLICATE, 0u);
    feed(3u,     6u, BUS_STALE_EPOCH, 0u);
    feed(3u,     7u, BUS_IN_ORDER, 0u);
    feed(10u,    7u, BUS_GAP, 6u);
    bus_rx_reset(&rx, 65530u);
    feed(4u,     7u, BUS_GAP, 10u);          /* gap across the wrap */
    bus_rx_reset(&rx, 0u);                   /* every value, two full wraps */
    for (uint32_t i = 0; i < 140000u; i++) {
        bus_msg_t m = { BUS_T_MOTOR, BUS_SRC_NAV, (uint16_t)i, 7u, 0u, 0 };
        CHECK(bus_classify(&rx, &m, 7u, NULL) == BUS_IN_ORDER);
    }
    printf("checks=%u failures=%u\n", checks, fails);
    return fails != 0u;
}
