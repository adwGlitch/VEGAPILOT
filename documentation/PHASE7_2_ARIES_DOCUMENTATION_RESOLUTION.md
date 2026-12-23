# VEGAPILOT Phase 7.2 — ARIES v3 Documentation Resolution

**Status:** **`PARTIALLY VERIFIED`** (`BLK-05`, `BLK-06`, `BLK-07` remain open)  
**Sources:** Locally archived C-DAC PDFs (`research/vega_official/`), `M2_HARDWARE_RESEARCH.md`, `cdac-vega.gitlab.io`, `riscv-vega/vega-bsp`

## Register & Peripheral Evidence Matrix

| Peripheral / Feature | Base Address / Range | Evidence Status | Notes & Unresolved Gaps |
| :--- | :--- | :---: | :--- |
| **Core / ISA** | VEGA ET1031 (`RV32IM`, no FPU, `100 MHz`) | **VERIFIED** | `DS-VEGA_ET1031_V1.0.pdf` §1.1–1.3; `THEJAS32_Datasheet.pdf` §2.2.1–2.2.3 |
| **Internal SRAM** | `0x0020_0000`–`0x0023_FFFF` (`256 KB`, `250 KB` boot limit) | **VERIFIED** | `THEJAS32_Datasheet.pdf` Table 4; `THEJAS32_Flash_Programming_manual.pdf` |
| **UART0 / 1 / 2** | `0x1000_0100` / `0x1000_0200` / `0x1000_0300` | **VERIFIED** | `UART0` = `CP2102N` USB-UART + XMODEM boot (`115200 8N1`); `UART1/2` external |
| **SPI0 / 1 / 2 / 3** | `0x1000_0600` / `0x1000_0700` / `0x1020_0100` / `SPI3` internal | **VERIFIED** | `SPI3` reserved for `2 MB` boot flash (`U5`) |
| **I2C0 / 1 / 2** | `0x1000_0800` / `0x1000_0900` / `0x1000_1000` | **VERIFIED** | Master-only; `I2C2` reserved for on-board `U9` ADC IC (reported `ADS1015`) |
| **TIMER0 / 1 / 2** | `0x1000_0A00` / `0x1000_0A14` / `0x1000_0A28` | **PARTIALLY VERIFIED** | 32-bit countdown; prescaler/rollover latency needs **REQUIRES PHYSICAL HARDWARE** check |
| **GPIO0–31** | `0x1008_0000`–`0x101C_0000` | **VERIFIED** | `GPIO25–31` boot-strapped for `UART0` baud — do not load externally |
| **PWM0–7** | `0x1040_0000`–`0x1040_00FF` (IRQ 24–31) | **PARTIALLY VERIFIED** | 32-bit period & ON/OFF counters; divider & shadow-register sync **UNVERIFIED** |
| **PLIC** | `0x2001_0000`–`0x2001_FFFF` (32 active-high IRQs) | **PARTIALLY VERIFIED** | Priority register bit widths & threshold layout **UNVERIFIED** |
| **Hardware Watchdog** | None documented | **BLOCKED** | Not in `THEJAS32_Datasheet.pdf` Table 1 or Table 4; external WDT IC required |
| **DMA Controller** | None documented | **BLOCKED** | Not in `THEJAS32_Datasheet.pdf` Table 1 or Table 4 (polling/ISR only) |
| **JTAG Header** | Pins 21–23, 28–30 RFIU/NC/GND | **VERIFIED** *(unavailable)* | No exposed JTAG header on ARIES v3.0 (`BLK-07`) |
| **Full Board Schematics** | Not published publicly | **UNVERIFIED** | Request from C-DAC (`vega@cdac.in`) (`BLK-05`) |
