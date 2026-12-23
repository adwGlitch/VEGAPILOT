# VEGAPILOT Phase 7.1 — HAL Interface Matrix

Cross-reference of `firmware/hal/vp_hal.h` against ARIES v3.0 / THEJAS32 capabilities:

| HAL Capability | Current `vp_hal.h` Contract | ARIES v3.0 / THEJAS32 Resource | Gap / Documentation Status |
| :--- | :--- | :--- | :--- |
| Timekeeping | `vp_hal_micros()`, `vp_hal_millis()` | `TIMER0–2` (32-bit countdown @ 100 MHz) | **PARTIALLY VERIFIED** — need prescaler/free-run rollover check |
| Critical sections | `vp_hal_critical_enter()` / `exit(saved_mie)` | RV32IM `mstatus.MIE` CSR (`csrrci`/`csrs`) | **UNVERIFIED on target** — simulator stubs only; NMI unmasked |
| PWM | `vp_hal_pwm_init/write_us/disarm_all/set_auth_callback` | `PWM0–7` (`0x1040_0000`) | **PARTIALLY VERIFIED** — shadow-register sync & divider regs missing |
| ADC (battery) | `vp_hal_read_battery()` | `U9` I2C ADC on `I2C2` (`0x1000_1000`), reported `ADS1015` | **UNVERIFIED** (`UNK-05`: confirm `U9` IC + PDB divider ratio) |
| UART | `vp_hal_telem_write/read()`, `vp_hal_log()` | `UART0` (USB), `UART1`, `UART2` | **VERIFIED** (`UNK-03`: only 2 external UARTs for GNSS + telem + RC) |
| SPI | Required by concrete IMU/baro drivers | `SPI0`, `SPI1`, `SPI2` (`SPI3` = boot flash) | **VERIFIED** bus; sensor IC blocked (`UNK-01`, `UNK-02`) |
| I2C | Required by mag/baro/ADC drivers | `I2C0`, `I2C1` (`I2C2` = `U9` ADC), master-only | **VERIFIED** bus; pull-ups need schematic check (`UNK-07`) |
| GPIO | Needed for RC PPM, contact switch, kill/status | `GPIO0–21` safe (`GPIO25–31` boot-strapped!) | **VERIFIED** — avoid loading `GPIO25–31` externally |
| Watchdog | `vp_hal_watchdog_kick()`, `vp_hal_watchdog_tripped()` | **None documented in THEJAS32** | **BLOCKED** — external watchdog supervisor IC required |
| Reset cause | Not yet in `vp_hal.h` | Not documented in `THEJAS32_Datasheet.pdf` | **UNVERIFIED** — add in Phase 7 once silicon behavior confirmed |
