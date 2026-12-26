# Task 1 derivations

* **Sensor timing:** Based on the Elec Freaks HC-SR04 datasheet, the trigger pulse must be at least $10\ \mu\text{s}$ and the recommended cycle period is over $60\ \text{ms}$. I set the measurement period to $65\ \text{ms}$ and the trigger pulse to $12\ \mu\text{s}$ for margin.
* **Capture choice:** Both-edge EXTI handles echo timing against a $1\ \mu\text{s}$ TIM14 base. A TIM17 one-pulse update interrupt ends the trigger, with a main-loop check as fallback, so nothing busy-waits. *(Note: This replaces the earlier compare assumption after `cc=0` in Wokwi and still needs confirmation in screenshot 3.)* Wokwi documents EXTI simulation rather than hardware input capture, and interrupt jitter adds error (~$1\ \mu\text{s} \approx 0.17\ \text{mm}$).
* **Conversion:** Distance uses half-up integer rounding: `mm = (us * 343 + 1000) / 2000`, assuming $343\ \text{m/s}$ speed of sound. The datasheet's $340\ \text{m/s}$ figure differs by about $0.9\%$ ($|343 - 340| / 340 \approx 0.88\%$).
* **Timeouts:** Rise timeout is $5\ \text{ms}$ (covering an 8-cycle $40\ \text{kHz}$ burst $= 200\ \mu\text{s}$). Fall timeout is $30\ \text{ms}$ (above the $23.326\ \text{ms}$ longest valid echo). Worst-case cycle time is $35.012\ \text{ms} < 65\ \text{ms}$.
* **Detection bound:** Stuck-low is bounded by $\le 65 + 5\ \text{ms}$ ($70\ \text{ms}$); stuck-high is bounded by $\le 65 + 30\ \text{ms}$ ($95\ \text{ms}$).
* **STALE (250 ms):** Three periods ($3 \times 65 = 195\ \text{ms}$, two missed cycles) plus $23.2\ \text{ms}$ echo variation equals $218.2\ \text{ms}$, rounded up to $250\ \text{ms}$ for guard margin.
* **Filter:** Median-of-5 window, producing the first output after 3 samples.
* **Slew gate:** Allows $50\ \text{mm} + 2\ \text{mm/ms}$ (matching a $2\ \text{m/s}$ closing speed); a second consecutive jump is accepted.
* **Spike flag:** Flags `|raw - median| > 410 mm`, derived from $50\ \text{mm} + 2\ \text{mm/ms} \times 3\text{ periods}$ ($50 + 2 \times 195 = 440\ \text{mm}$, rounded down to $410\ \text{mm}$).
* **Large step latency:** 4 samples $= 260\ \text{ms}$ (plus up to one period and the echo duration).
* **Sustained approach lag:** 2 samples.
* **Fault & recovery:** 5 consecutive invalid cycles ($5 \times 65 = 325\ \text{ms}$) trigger a fault; 3 consecutive valid cycles clear it. Samples older than $500\ \text{ms}$ are discarded from history.