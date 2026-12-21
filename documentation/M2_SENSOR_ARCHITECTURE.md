# M2 Sensor Architecture & Compatibility Matrix

**Branch:** `feature/m2-sensor-drivers`  
**Scope:** Sensor selection, bus allocation, calibration, health/timestamp policy, and hardware compatibility for NIDAR PS3 (`VEGAPilot`).  
**Status Legend:** `Completed` | `Implemented (Host SIL Only)` | `Designed (Not Implemented)` | `Blocked (Missing Hardware/Info)` | `Deferred`

---

## 1. Sensor Compatibility Matrix (NIDAR Rulebook v2.2 & Vendor Research)

| Sensor Role | Exact Model | Bus / Protocol | Operating / I/O Voltage | Driver Status | Authoritative Source |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **IMU (Accel + Gyro)** | **UNKNOWN** *(Rulebook §7 refers to `"prescribed IMU"` without part number in Annexure 7)* | **UNKNOWN** (`SPI0–2` or `I2C0–1` on ARIES v3) | Must interface with `3.3 V` ARIES v3 I/O | Interface + `vp_imu_sim` **Implemented (Host SIL Only)**; hardware IC driver **Blocked (Missing Info)** | [NIDAR-26-27-Rulebook-Ver_2_2.pdf](../research/nidar_official/NIDAR-26-27-Rulebook-Ver_2_2.pdf) §7 p. 42, Ann. 7 p. 50 |
| **Barometer** | **UNKNOWN** *(Not listed in Rulebook v2.2 or Annexure 7)* | **UNKNOWN** (expected `I2C` or `SPI`) | Must interface with `3.3 V` I/O | Interface + `vp_baro_sim` **Implemented (Host SIL Only)**; hardware IC driver **Blocked (Missing Info)** | [NIDAR-26-27-Rulebook-Ver_2_2.pdf](../research/nidar_official/NIDAR-26-27-Rulebook-Ver_2_2.pdf) |
| **GNSS Module (Option A)** | `BotNavigator GNSS V1 Module` *(Botlabs Dynamics)* — **REPORTED** `u-blox M10` (`UBX-M10050`) | **REPORTED** UART (`UBX`/`NMEA`, default `115200 bps`) | **UNKNOWN / REPORTED** `5 V` module power with `3.3 V` TTL UART/I2C (verify datasheet before wiring!) | Interface + `vp_gnss_sim` **Implemented (Host SIL Only)**; UART NMEA/UBX parser **Designed (Not Implemented)** | Rulebook Ann. 7 p. 50; Botlabs/distributor listings |
| **GNSS Module (Option B)** | `Orbit Sam` *(AeroAtoms / Vyomastra)* — **REPORTED** `u-blox SAM-M10Q` | **REPORTED** UART (`38400` default / `115200` configurable) | **REPORTED** `5 V` VCC (`< 40 mA`), `3.3 V` UART/I2C logic | Interface + `vp_gnss_sim` **Implemented (Host SIL Only)**; UART NMEA/UBX parser **Designed (Not Implemented)** | Rulebook Ann. 7 p. 50; AeroAtoms product specification |
| **Magnetometer (Option A/B)** | **REPORTED** `LIS3MDLTR` (on `BotNavigator V1`) or `IST8310` (on `Orbit Sam`); standalone mag **UNKNOWN** | **REPORTED** `I2C` (`SDA`/`SCL` on GNSS harness) | `3.3 V` I2C (verify pull-ups on ARIES `I2C0`/`I2C1`) | Interface + `vp_mag_sim` **Implemented (Host SIL Only)**; IC driver **Blocked (Missing Info)** | Rulebook Ann. 7 p. 50; AeroAtoms / Botlabs listings |
| **RC Receiver (Option A)** | `TARANG-RC` *(Enercomp)* | **REPORTED** MAVLink `RC_CHANNELS_OVERRIDE` over UART (`865–867 MHz`); exact local Rx pinout/protocol **UNKNOWN** | **UNKNOWN** (`3.3 V` vs `5 V` TTL unverified) | Interface + `vp_rc_sim` **Implemented (Host SIL Only)**; hardware parser **Blocked (Missing Info)** | Rulebook Ann. 7 p. 50; Enercomp product pages |
| **RC Receiver (Option B)** | `REC BT-101` *(Recnaile)* | **REPORTED** `867.5 MHz` LoRa Rx supporting `SBUS`, `PPM`, or `PWM` | **UNKNOWN** (`3.3 V` vs `5 V` unverified) | Interface + `vp_rc_sim` **Implemented (Host SIL Only)**; hardware parser **Blocked (Missing Info)** | Rulebook Ann. 7 p. 50; Recnaile product listing |
| **Telemetry Radio** | `TARANG TELE 86520` *(Enercomp)* or `FxMesh V1.2` *(FxUAV)* | `UART` (`57600 bps` default on TARANG; `3.3 V` TTL on FxMesh) | `3.3–5 V` TTL (`TARANG`); `3.3 V` TTL (`FxMesh`, `9–55 V` supply) | **Deferred** to M5 / Phase 6 (`communication/`) | Rulebook Ann. 7 p. 50; Enercomp & FxUAV product pages |
| **Battery Monitor** | `4S 4200 mAh` via PDB (`RD PDB 150A` / `SVMFG` / `REC`) + ARIES `ADC_CH0–CH3` | On-board `I2C2` (`0x1000_1000`) ADC IC `U9` (**REPORTED** `ADS1015`) | `3.3 V` ADC domain — **requires external resistor divider** for 4S (`16.8 V` max)! | M1 `vp_battery_sample_t` validation **Completed**; ADC driver **Blocked (Confirm U9 IC & PDB divider ratio)** | Rulebook Ann. 7 p. 50; `ARIESv3_0_Datasheet` p. 13, 16; `vega-bsp` |

---

## 2. ARIES v3.0 Bus Allocation Risk & Preliminary Plan

Verified ARIES v3.0 external peripheral counts (`ARIESv3_0_Datasheet_14-10-24.pdf` p. 13–15):
- **External UARTs: ONLY 2 (`UART1`, `UART2`)** (`UART0` is hard-wired to `CP2102N` USB-UART `U10`).
- **External SPIs: 3 (`SPI0`, `SPI1`, `SPI2`)** (`SPI3` is hard-wired to `U5` Boot Flash).
- **External I2Cs: 2 (`I2C0`, `I2C1`)** (`I2C2` is hard-wired to `U9` ADC IC; Master-only, requires `10K` pull-ups).

### Critical Bus Allocation Constraint (UART Scarcity)
- `UART1` (`J2_13/15`) -> **GNSS** (`BotNavigator` / `Orbit Sam`)
- `UART2` (`J5_1/2`) -> **Telemetry Radio** (`TARANG TELE 86520` / `FxMesh V1.2`)
- **RC Receiver Bus Conflict:** Because only 2 user UARTs exist, an `SBUS`-only or standalone-`UART` RC receiver (`REC BT-101` in SBUS mode, or `TARANG-RC` if separate from telemetry) cannot get a 3rd dedicated hardware UART without either:
  1. Using **PPM** input on an interrupt-capable GPIO (`GPIO0–GPIO11`, PLIC IRQ `10–22`) measured via 32-bit `TIMER`, OR
  2. Receiving RC over MAVLink (`RC_CHANNELS_OVERRIDE`) via the shared `TARANG` telemetry UART if using the integrated TARANG GCS/radio architecture, OR
  3. Reassigning `UART0` in flight (undesirable because `CP2102N` shares `UART0` pins).

### Safe Preliminary Bus Map (Subject to Hardware Verification)
- **IMU:** `SPI0` (`J1_5..8`) preferred for deterministic high-rate acquisition (`250–400 Hz`), fallback `I2C0` (`J10_10,12`).
- **Barometer:** `I2C0` or `SPI1` (depending on final IC).
- **Magnetometer (on GNSS module):** `I2C1` (`J1_1..2`) separated from IMU bus to prevent EMI/bus stalls.
- **PWM ESCs (4× `RD S-Series 25A`):** `PWM0–PWM3` (`J2_5, J2_3, J2_1, J1_10`).
- **Boot-Strap Safety:** Keep `GPIO25–GPIO31` (`J9`) unloaded/unconstrained because `THEJAS32` samples them at reset to set `UART0` boot baud rate!

---

## 3. Sensor Calibration, Filtering & Health Architecture

1. **IMU (`firmware/drivers/imu/`):**
   - Calibration struct (`vp_imu_calib_t`): 3-axis accel bias & scale, 3-axis gyro bias; rejects zero/negative scale or non-finite values.
   - Health & Validation: `valid == true`, `NaN`/`Inf` rejected, configurable accel/gyro range bounds (`VP_DRV_ERR_RANGE`), freshness (`<= 20 ms`, bounded future skew `<= 4000 us`), `>= 3` consecutive comm errors -> `VP_DRV_STATE_DISCONNECTED`.
   - Filtering (2nd-order Butterworth LPF) & static gyro bias estimation at boot: **Designed (Not Implemented)** — scheduled for next M2 coding stage (`firmware/sensors/`).
2. **Barometer (`firmware/drivers/barometer/`):**
   - Physical bounds `[30,000, 120,000] Pa` and `[-55, +100] °C`; sea-level reference configurable; computes barometric altitude (`m`); rejects `NaN`/stale (`> 200 ms`).
3. **Magnetometer (`firmware/drivers/magnetometer/`):**
   - Hard-iron offset & soft-iron scale calibration (`vp_mag_calib_t`); field-norm plausibility check (`[min_field_ut, max_field_ut]`, e.g., `20–80 uT`) to detect severe motor/EMI magnetic interference.
4. **GNSS (`firmware/drivers/gnss/`):**
   - Validates lat/lon/alt finiteness & geographic bounds, `HDOP > 0 && <= 3.0`, `fix_type >= 3`, `satellites >= 6`, and freshness (`<= 2000 ms`). Degraded fix (`< 3D` or low sats) forces `out->base.valid = false` and records `VP_DRV_ERR_RANGE`.
5. **RC Input (`firmware/drivers/rc/`):**
   - Protocol-agnostic normalized frame (`roll, pitch, yaw in [-1, 1]`, `throttle in [0, 1]`) + explicit `failsafe_active` and `link_ok` flags + freshness (`<= 1000 ms`).
