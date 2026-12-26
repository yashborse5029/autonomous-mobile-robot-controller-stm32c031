# Task 3 derivations (rewrite in your own words)

Design: TIM16 update at 20 kHz (48 MHz / 48 / 50), one phase accumulator per motor.
TIM14 (1 us clock) and TIM17 (trigger) were already used. One interrupt gives one
place to inhibit and one execution time to bound.

A4988 datasheet (Allegro, logic interface timing): STEP high >= 1 us, low >= 1 us,
DIR setup and hold >= 200 ns. Here: high = 1 tick = 50 us, low >= 9 ticks,
DIR setup 2 ticks = 100 us, changed only at zero speed with STEP low.

Speed: milli-steps/s. Every 1 ms speed changes by accel milli-steps/s.
Each tick acc += speed; a step when acc >= 20,000,000. Average rate is exact;
a single period jitters by up to 50 us.
Maximum rate: tick limit 10,000 steps/s; engine cap 2,000 steps/s.

Counted move: speed <= sqrt(2 * accel * remaining); speed is zeroed on step N.
It must start from rest.

Bounds
- Inhibit: no new rising edge once latched; a high STEP falls on the next tick (50 us).
- E-stop pin to latch: step ISR plus earlier priority-1 ISRs; bound used 200 us.
- TTL: deceleration starts within TTL + 1 ms.
- Frozen channel: 20 missed ticks + 1 = 1.05 ms. If the whole tick stops, the main
  loop inhibits after about 5 ms (this path is not covered by the host tests).

Safe state: both STEP low and ENABLE high (no holding torque).

Measured ISR WCET: __13892____ cycles (includes 32 estimated entry/exit).
CPU load = 20000 * WCET / 48,000,000 = ___578.8___ %
Highest tick rate at 100 % CPU = 48,000,000 / WCET = ___3,455___ Hz, so the step limit
at one step per 2 ticks is half of that(1,728 steps/s, rounded from 1,727.6).
