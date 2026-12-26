#!/bin/sh
# Each mutant plants one bug in a copy of the core; the tests MUST fail for it.
mkdir -p build/mut evidence
bad=0
run() {
    sed "$2" echo/src/echo_sentinel_core.c > build/mut/m.c
    if cmp -s build/mut/m.c echo/src/echo_sentinel_core.c; then echo "$1: PATTERN NOT FOUND"; bad=1; return; fi
    if ! gcc -std=c11 -O2 -Iecho/inc -DES_TEST_HOOKS -pthread build/mut/m.c tests/test_echo_sentinel.c -o build/mut/m; then echo "$1: BUILD ERROR"; bad=1; return; fi
    if timeout 120 ./build/mut/m >/dev/null 2>&1; then echo "$1: SURVIVED"; bad=1; else echo "$1: killed"; fi
}
run no_retry      's/} while (before != after);/} while (0 \&\& before != after);/'
run truncation    's/343u + 1000u/343u/'
run stale_edge    's/r.age_us > ES_STALE_US/r.age_us > ES_STALE_US + 1u/'
run no_wrap_safe  's/(uint32_t)(now_us - c->trig_us) >= ES_TRIG_US/now_us >= c->trig_us + ES_TRIG_US/'
run no_gate       's/jump > limit \&\&/0 \&\&/'
run no_median     's|return s\[(n - 1u) / 2u\];|return v[n - 1u] + 0u * s[0];|'
run no_fault      's/invalid_streak >= ES_FAULT_STREAK/invalid_streak > 1000u/'
run late_edge_ok  's|es_service(c, now_us); /\* a late.*|(void)0;|'
exit $bad
