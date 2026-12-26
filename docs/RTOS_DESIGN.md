# RTOS design

> File check: Both `C:\AMR\Autonomous_Mobile_Robot\docs\RTOS_DESIGN.md` and `C:\AMR\task4_clean\docs\RTOS_DESIGN.md` are present at `2145` bytes—keep them in sync before final submission.

## Tasks (deadline-monotonic: shorter deadline = higher priority)
| Task | Priority | Period | Deadline | Stack | Why |
|---|---|---|---|---|---|
| t_safety | Realtime | event-driven, up to 5 ms wait | 1 ms response | 640 B | preempts other tasks for safety handling |
| t_motor | High | event-driven, up to 10 ms wait | 10 ms | 640 B | consumes motor commands and dispatches steps |
| t_sensor | AboveNormal | 5 ms (encoders every 10 ms) | 5 ms | 640 B | runs echo timeouts, filtering, and encoder polls |
| t_nav | Normal | 5 ms while active | 5 ms | 640 B | generates test commands until Task 5 |
| t_health_log | Low | 50 ms | none | 896 B | handles UART logs; safe to defer |

Hardware step pulses and ultrasonic/encoder edge interrupts stay inside ISRs. No ISR calls RTOS primitives; E-stop inhibits motor outputs directly in hardware/ISR.

## Messages
Each frame carries `{type, src, seq (uint16), epoch, t_us, arg}`. Ordering uses wrap-around modulo-65536 distance (ahead less than 32768 counts as newer) paired with a 32-bit receive bitmap to separate duplicates from out-of-order arrivals. Mismatched epochs return `STALE_EPOCH` without advancing the receive window.

## Overflow policy
- **Motor commands:** 4-slot queue using drop-oldest (newest wins), incrementing the drop counter when evicted.
- **Safety events:** 8-slot queue; on saturation, per-event pending counters and an event flag wake the handler while latching `F_QUEUE_OVERFLOW` so bursts are counted rather than merged.
- **Sensor telemetry:** Double-buffered snapshots (`es_read`, `quad_read`) for lock-free reads.

## Configuration
Configured for CMSIS-RTOS2 on Cortex-M0+ with a 1000 Hz tick, preemption, 56 priority levels, static-only allocation (no heap), mutex priority inheritance, stack overflow checking method 2, and software timers disabled. Critical sections mask interrupts globally on Cortex-M0+.

## Priority inversion
A low-priority task holds the lock for roughly 2 ms of CPU work while a high-priority task waits, and a medium-priority task spins for ~10 ms. Without inheritance (`DEMO` semaphore), high-priority wait time includes the medium task; with mutex priority inheritance (`FIXED`), blocking is bounded primarily by the critical section.

| Build | samples | min us | avg us | max us |
|---|---|---|---|---|
| DEMO | `<paste Wokwi DEMO samples>` | `<min>` | `<avg>` | `<max>` |
| FIXED | `<paste Wokwi FIXED samples>` | `<min>` | `<avg>` | `<max>` |

## Safety response bound: 1000 us. Measured max: `<paste max_response_us from key 4>`
## Stack high-water marks: `<paste report_stacks() output from key s>`