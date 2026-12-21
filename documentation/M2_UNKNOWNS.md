# M2 Hardware & Sensor Unknowns Register

**Branch:** `feature/m2-sensor-drivers`  
**Purpose:** Track all unverified or missing specifications blocking physical ARIES v3 and concrete sensor IC driver implementation.

---

## 1. Critical Unknowns Blocking Concrete Sensor IC Drivers

| ID | Item | Current Status | Impact | Unblock Requirement |
| :--- | :--- | :--- | :--- | :--- |
| **UNK-01** | **Prescribed IMU Part Number & Bus** | **UNKNOWN** (Rulebook §7 mentions `"prescribed IMU"` without part number in Ann. 7) | Cannot write register-level IMU SPI/I2C driver (`ICM-42688-P` vs `BMI088` vs `MPU-6050` etc.) | Organiser hardware kit / BOM clarification |
| **UNK-02** | **Barometer Part Number & Bus** | **UNKNOWN** (Not listed in Rulebook v2.2) | Cannot write register-level barometer driver (`BMP280`/`BMP388`/`MS5611` etc.) | Organiser kit / team BOM selection |
| **UNK-03** | **RC Receiver Wire Protocol & UART Conflict** | **REPORTED** (`TARANG-RC`: MAVLink over UART; `REC BT-101`: SBUS/PPM/PWM); exact Rx voltage & wiring unverified | ARIES v3 has **only 2 external UARTs** (`UART1`, `UART2`); GNSS + Telemetry already occupy both | Confirm selected RC Rx protocol (prefer PPM on `GPIO0–11` or shared MAVLink) + 3.3V compatibility |
| **UNK-04** | **GNSS Voltage Level & Exact Selected Model** | `BotNavigator V1` (`u-blox M10` + `LIS3MDLTR`) OR `Orbit Sam` (`SAM-M10Q` + `IST8310`), `5 V` supply / `3.3 V` TTL reported | Need confirmed baud rate (`38400` vs `115200`), UBX vs NMEA configuration, and 3.3V I/O safety | Bench verification with module datasheet |
| **UNK-05** | **On-Board I2C ADC IC (`U9`) & PDB Voltage Divider** | `ARIESv3_0_Datasheet` names `"I2C ADC IC"` (`U9` on `I2C2`); `vega-bsp` implies `ADS1015` (**REPORTED**) | Cannot finalize battery voltage/current calibration without confirming `U9` IC + PDB scaling factor | ARIES v3 board inspection / schematic + PDB datasheet |

---

## 2. ARIES v3 / THEJAS32 Silicon & SDK Unknowns (Phase 7 Blockers)

| ID | Item | Current Status | Impact |
| :--- | :--- | :--- | :--- |
| **UNK-06** | **Restricted `cdac-vega/vega-sdk` & `FreeRTOS`** | **BLOCKED** (`HTTP 404` without C-DAC GitLab approval) | Must rely on public `riscv-vega/vega-bsp` + official datasheets until C-DAC GitLab access is granted |
| **UNK-07** | **ARIES v3.0 Full Board Schematic** | **UNKNOWN** (Not published on `vegaprocessors.in`) | Pin protection, pull-up resistors on `I2C0/I2C1`, and `CP2102N` contention on `UART0` unverified |
| **UNK-08** | **PLIC Priority Registers & Hardware Watchdog** | **UNKNOWN** (No WDT or DMA documented in `THEJAS32_Datasheet.pdf`; PLIC register map absent) | Must verify whether external watchdog IC is needed or if `TIMER0–2` serve as software supervision only |
| **UNK-09** | **No Exposed JTAG Header on ARIES v3.0** | **VERIFIED LIMITATION** (JTAG pins `21–23, 28–30` tied off/NC on ARIES v3.0) | Live step-debugging impossible on target; requires `UART0` diagnostics and rigorous desktop SIL first |
| **UNK-10** | **`RV32IM` Soft-Float WCET & `PWM` Clock Divider** | **UNKNOWN** (`DS`/`THEJAS32` lack `PWM` divider/register tables; `RV32IM` has no FPU) | Cannot verify `250 Hz` / `400 Hz` loop WCET or ESC PWM pulse accuracy without physical board |
