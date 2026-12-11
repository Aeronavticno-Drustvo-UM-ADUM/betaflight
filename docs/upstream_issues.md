# Upstream issues

Defects found in upstream Betaflight code. Fork workarounds are isolated and reference the entry.

## U-1: STM32F1/F4 SPL I2C driver can hang the MCU

- **Library:** Betaflight 4.3 (base of this fork), `src/main/drivers/bus_i2c_stm32f10x.c`; the same loops are in current
  master `src/platform/STM32/bus_i2c_stm32f4xx.c`.
- **Symptom:** `i2c_er_handler` waits `while (CR1 & START)` and `while (CR1 & STOP)`, `i2c_ev_handler` waits
  `while (CR1 & START)`, all unbounded, in ISRs at NVIC priority 0. With SDA or SCL held low the bits never clear: the
  MCU hangs (IWDG reset). An event that the handler does not clear can re-fire the ISR without end (comment "constant
  BTF"). Before each transfer a STOP wait in thread mode lasts up to 10 ms.
- **Reproduction:** not reproduced yet; expected with SDA shorted to GND during a transfer (bench test, TODO Y).
- **Proposed fix:** bound every wait; cap ISR entries per transfer; abort the transfer on timeout.
- **Fork workaround:** `bus_i2c_stm32f10x.c` under `USE_SERVO_DRIVER` (TODO Y): waits bounded to 50 us, storm guard,
  I2C switched off after 3 faults in a row.
