#include <stdio.h>
#include "nav_monitor.h"

static int fails;
#define CHECK(x) do { if (!(x)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)

/* time until a stuck wheel is reported, or 0; counts_pct = encoder health */
static uint32_t drive(uint32_t sps, uint32_t counts_pct)
{
    stuck_t s = { 0 };
    for (uint32_t t = 0; t <= 20000u; t += 5u) {
        uint32_t steps = sps * t / 1000u;
        int32_t enc = (int32_t)(steps * 2u / 5u * counts_pct / 100u);
        if (stuck_update(&s, true, steps, enc, t)) return t;
    }
    return 0u;
}

int main(void)
{
    CHECK(band_update(BAND_CLEAR, 501u) == BAND_CLEAR);
    CHECK(band_update(BAND_CLEAR, 500u) == BAND_SLOW);
    CHECK(band_update(BAND_SLOW, 549u) == BAND_SLOW);      /* hysteresis */
    CHECK(band_update(BAND_SLOW, 550u) == BAND_CLEAR);
    CHECK(band_update(BAND_SLOW, 250u) == BAND_STOP);
    CHECK(band_update(BAND_STOP, 299u) == BAND_STOP);
    CHECK(band_update(BAND_STOP, 300u) == BAND_SLOW);

    debounce_t d = { 0 };
    int presses = 0;
    const bool bounce[] = { 1,0,1,1,0,1,1,1,1,1,0,1,1,1,0,0,0,0,1,1,1,1 };
    for (unsigned i = 0; i < sizeof bounce; i++) presses += debounce_update(&d, bounce[i]);
    CHECK(presses == 2);

    for (uint32_t sps = 50u; sps <= 800u; sps += 50u) {
        uint32_t t = drive(sps, 0u);                       /* dead encoder */
        CHECK(t != 0u && t <= NAV_STUCK_GRACE_MS + NAV_STUCK_STEPS * 1000u / sps + 30u);
        CHECK(drive(sps, 100u) == 0u && drive(sps, 50u) == 0u);
    }
    printf("stuck: 100 sps detected at %u ms, 400 sps at %u ms\n",
           (unsigned)drive(100u, 0u), (unsigned)drive(400u, 0u));

    deadlock_det_t dl = { 0 };
    int retries = 0, latches = 0;
    for (int i = 0; i < 4; i++) {
        deadlock_t r = deadlock_update(&dl, ST_AVOID_TURN, (uint32_t)i * 1000u);
        retries += r == DL_RETRY_OTHER_WAY;
        latches += r == DL_LATCH;
        (void)deadlock_update(&dl, ST_BACKOFF, (uint32_t)i * 1000u + 500u);
    }
    CHECK(retries == 1 && latches == 1);
    dl = (deadlock_det_t){ 0 };                            /* progress resets */
    for (uint32_t i = 0; i < 10u; i++) {
        CHECK(deadlock_update(&dl, ST_AVOID_TURN, i * 5000u) == DL_NONE);
        (void)deadlock_update(&dl, ST_CRUISE, i * 5000u + 100u);
        (void)deadlock_update(&dl, ST_CRUISE, i * 5000u + 2200u);
    }

    CHECK(heartbeat_ok(0xFu, 0xFu) && !heartbeat_ok(0xBu, 0xFu));
    bool led, buz;
    fault_pattern(0u, 0u, &led, &buz);                 CHECK(!led && !buz);
    fault_pattern(1u << F_ESTOP, 700u, &led, &buz);    CHECK(led && !buz);
    fault_pattern(1u << F_HEARTBEAT, 70u, &led, &buz); CHECK(!led);

    printf("nav_monitor tests: %d failure(s)\n", fails);
    return fails != 0;
}
