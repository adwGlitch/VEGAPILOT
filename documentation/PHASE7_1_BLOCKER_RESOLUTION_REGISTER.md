# VEGAPILOT Phase 7.1 — Blocker Resolution Register

| Blocker ID | Description | Severity | Unblock Action |
| :--- | :--- | :---: | :--- |
| **BLK-01** | No RISC-V cross-compiler (`riscv32-vega-elf-gcc`) or flasher (`vegaxmodem`/`vegaflasher`) installed on host | **HIGH** | Install C-DAC `riscv32-vega-elf-gcc` + verify `CMake` toolchain file compiles `.elf` |
| **BLK-02** | Physical ARIES v3.0 board not available for bring-up | **HIGH** | Procure board; verify `BOOT_SEL` (`J12`), `UART0` console, and pinouts |
| **BLK-03** | Official `cdac-vega/vega-sdk` HTTP 404 (access-restricted) | **MEDIUM** | Request C-DAC GitLab access or write clean-room drivers from MIT `platform.h` |
| **BLK-04** | Sensor BOM unconfirmed (`UNK-01` IMU, `UNK-02` baro, `UNK-03` RC UART conflict, `UNK-04` GNSS, `UNK-05` `U9` ADC IC) | **HIGH** | Finalize organiser/team BOM & verify 3.3 V I/O levels |
| **BLK-05** | Full ARIES v3.0 electrical schematics PDF unavailable (`UNK-07`) | **MEDIUM** | Request schematic from C-DAC or bench-verify pull-ups/protection |
| **BLK-06** | No internal hardware watchdog or DMA documented; PLIC priority regs & PWM shadow-reg sync undocumented (`UNK-08`, `UNK-10`) | **HIGH** | Design external watchdog supervisor IC + bench-verify PWM oscilloscope waveforms |
| **BLK-07** | No exposed JTAG header on ARIES v3.0 (`UNK-09`) | **MEDIUM** | Plan `UART0` diagnostic logging & fault-dump workflow |
| **BLK-08** | MAVLink v2 SHA-256 signing & replay storage unimplemented | **MEDIUM** | Implement prior to any RF/outdoor flight testing |
