# VEGAPILOT Phase 7.2 — Proposed Sensor BOM (NOT Confirmed Installed)

> **Important:** Every component below is a **PROPOSED CANDIDATE** only. Nothing is declared installed in VEGAPILOT hardware until the physical Team VAZA / NIDAR BOM is confirmed (`BLK-04`).

## 1. Proposed Candidates & Bus Allocation

| Role | Proposed Candidate(s) | Bus / Pins | Voltage | Rate | Driver Complexity | Safety / Integration Notes |
| :--- | :--- | :--- | :---: | :---: | :---: | :--- |
| **IMU** | `ICM-42688-P` or `BMI088` | `SPI0` (`J1_5–8`) | `3.3 V` | `>= 1 kHz` | Medium | Dedicated SPI bus avoids I2C lockup; vibration isolation required |
| **Barometer** | `BMP388` or `MS5611` | `SPI1` (`J7_2–4,6`) | `3.3 V` | `>= 50 Hz` | Low | Prefer SPI over shared I2C; foam windscreen required |
| **GNSS + Mag** | `u-blox SAM-M10Q` (`UBX`) + `IST8310` / `LIS3MDLTR` | `UART1` (`J2_13,15`) + `I2C0` (`J10_10,12`) | `3.3 V` TTL (`5 V` VCC if reg.) | `5–10 Hz` | Medium | Confirm external `10K` pull-ups on `I2C0` |
| **AGL Rangefinder** | `TFmini-S` / `VL53L1X` (short-range indoor/low-alt) | `I2C1` (`J1_1,2`) | `3.3 V` I/O | `50–100 Hz` | Low | Required for production autonomous touchdown; characterize surface/tilt limits |
| **Battery V/I Monitor** | On-board `U9` (`I2C2`, reported `ADS1015`) + PDB shunt/divider | `I2C2` (`0x1000_1000`, internal) | `3.3 V` | `50 Hz` | Low | Confirm `U9` part number & divider scaling (`UNK-05`) |
| **RC Receiver** | PPM receiver OR MAVLink-bridged link | **GPIO** (`GPIO0–11` IRQ) for PPM | `3.3 V` | `50 Hz` | Low–Med | **Resolves UART conflict**: `UART1` = GNSS, `UART2` = Telemetry, `UART0` = USB/Boot |

## 2. Resource Conflict Resolution Summary

- `UART0`: USB console / XMODEM bootloader (keep free).
- `UART1`: GNSS.
- `UART2`: MAVLink telemetry radio.
- **RC UART conflict avoided** by using PPM on an interrupt-capable `GPIO0–11` (or multiplexing over MAVLink if approved).
- `SPI3` reserved for boot flash; `I2C2` reserved for `U9` ADC; `GPIO25–31` reserved for boot baud strapping.
