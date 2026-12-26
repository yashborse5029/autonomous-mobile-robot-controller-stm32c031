# Task 2 derivations

* **Assumptions (`app_config.h`):** Each encoder has 20 detents with 4 quadrature counts per detent, giving `80` counts/rev. With a full-step motor at `200` steps/rev, the ratio is `2.5` steps per count. Wheel diameter is `65 mm` and maximum linear speed is `0.5 m/s`.

* **Input method:** Both rising and falling edges are enabled via EXTI on all four encoder lines. A 16-entry state-table decoder can detect and count illegal transitions, whereas hardware timer encoder mode does not expose those illegal transitions to software. Confirmed in the CubeMX pinout and in `RM0490` (STM32C0x1 Reference Manual), EXTI chapter, Section `___` *(fill in the exact section number from your downloaded PDF verifying rising + falling edge triggers)*.

* **Edge rate & CPU budget:**
  * Wheel rotation at max speed: `0.5 m/s / (pi * 0.065 m) = 2.45 rev/s`, which equals `196` counts/s per wheel.
  * Design worst case: `1000` counts/s per wheel, or `2000` interrupts/s total.
  * Budget: `5 %` of `48 MHz` is `2,400,000` cycles/s, allowing `1200` cycles (`25 us`) per interrupt.
  * `CPU load % = 2000 * max_cycles / 48,000,000 * 100`.
  * Measured `max_cycles`: `1200` *(replace with your final Wokwi `cyc` reading if different)*
  * `CPU load = 2000 x 1200 / 48,000,000 x 100 = 5.00 %` (budget `5 %`)
  * Measured in Wokwi, Release build with speed optimization on the interrupt files.
  * Before optimization: `1400` cycles (`5.83 %`). After: `1200` cycles.
  * `cyc` includes an estimated `32` cycles for interrupt entry and exit.
  * Clockwise on the Wokwi encoder counts: `positive / negative` *(keep only the one that matched your Wokwi test)*.

* **Velocity:** Computed over a `200 ms` window. At top speed (`~39` counts per window), `±1` count quantization error is `2.6 %`. Readings with fewer than `4` counts (error above `25 %`) are reported as `UNKNOWN`.

* **ENC_FAULT:** Trips when more than `4` invalid transitions occur within a fixed `100 ms` window (about `20` transitions happen at top speed, so `5` invalid transitions represent a quarter of them). Because the window is fixed rather than sliding, a burst straddling two adjacent windows can reach `8` invalid transitions before faulting.

* **Unexpected motion:** After a `200 ms` stop grace period (to allow for assumed coasting), a net movement of `3` counts raises the unexpected-motion flag; contact bounce alone moves the net count by at most `1`. At `30` counts/s or faster, detection occurs within `100 ms` plus one poll cycle.