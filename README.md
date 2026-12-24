<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/header-dark.svg">
  <source media="(prefers-color-scheme: light)" srcset="assets/header-light.svg">
  <img alt="15 kW 3-Phase Motor Protection and Dual-Core SCADA Controller" src="assets/header-light.svg" width="880">
</picture>

# Industrial 3-Phase 15 kW Compressor Motor Protection & Dual-Core SCADA HMI

[![Protection & Modbus Verification CI](https://github.com/oktafianbp/industrial-3phase-motor-protection-scada/actions/workflows/ci.yml/badge.svg)](https://github.com/oktafianbp/industrial-3phase-motor-protection-scada/actions/workflows/ci.yml)
[![Live Digital Twin](https://img.shields.io/badge/Live_Digital_Twin-oktafianbp.github.io-0B5D4E)](https://oktafianbp.github.io/scada/)

**Hardware-Isolated Field Protection Prototype & Dual-Core ESP32 Telemetry Controller**
Author: **Oktafian Bayu Prakosa, S.T.** ([Case Study (/projects/motor-scada/)](https://oktafianbp.github.io/projects/motor-scada/) · [ISA-101 Control Room (/scada/)](https://oktafianbp.github.io/scada/) · [PLC & Modbus Studio (/plc-studio/)](https://oktafianbp.github.io/plc-studio/) · [Lab 02 WASM](https://oktafianbp.github.io/labs/02-iec60947-motor-inrush-ct/wasm/) · [Retrospective ADRs](docs/adr/) · [LinkedIn](https://linkedin.com/in/oktafianbp))
Standards Referenced: **IEC 60947-4-1** (AC-3 Contactor Switching), **ISA-101 (IEC 63303)** (HMI Presentation), **IEC 62053-21** (Class 1.0 Metering), **IEC 60751** (PT100 RTD), **EIA/TIA-485-A**

![Dual-Core FreeRTOS and EMC Panel Isolation Architecture](docs/diagrams/architecture_dualcore_emc.svg)

---

## 1. Executive Overview

Industrial 15 kW (20 HP, 380 VAC line-to-line, 50 Hz) air compressor motors experience phase unbalance, voltage sags, mechanical overload, and stator overheating. Single-loop microcontroller monitors risk delayed trip actuation whenever Wi-Fi reconnection or HTTP serving stalls the main loop.

This prototype pins deterministic protection polling (`500 ms` cadence) and non-volatile fault latching (`NVS`) onto **ESP32 FreeRTOS Core 1**, while serving the local Web SCADA HMI (`10 ms` handler tick) and MQTT uplink asynchronously on **Core 0**. The public repository retains anonymized reference parameters for NDA compliance.

---

## 2. Evidence-Tier Verification Matrix

| Verification Claim / Parameter | Evidence Tier | Measured / Modeled Value & Scope |
| :--- | :---: | :--- |
| **Dual-Core FreeRTOS Task Cadence** | **Bench** | Core 0 Web HMI handler tick `10 ms` (`WEB_HANDLER_MS = 10UL`); Core 1 Modbus + PT100 poll `500 ms` (`SENSOR_POLL_MS = 500UL`); sustained fault latch `7.0 s` (`FAULT_VALIDATION_MS = 7000UL`) |
| **As-Built Firmware Trip Constants** | **Bench / Automated CI** | As-built prototype: `I_nom = 25.64 A`, overcurrent pickup `>= 29.49 A` (`115%`), active power overload `>= 16.50 kW`, undervoltage `< 342.0 VAC`, overvoltage `> 399.0 VAC`, PT100 overheat `>= 100.0 C` |
| **Realistic IE3 380 V Reference** | **Engineering Audit** | At `PF = 0.85` and `eta = 0.92`, input power `P_in = 16.30 kW` and `I_nom = 29.14 A` (see Section 5 for Rev B nameplate recalibration) |
| **180 A DOL Startup Ride-Through (`7.0 s`)** | **Bench (7.0 s) / Simulation (180 A)** | Custom fixed-time `7.0 s` debounce (bench-verified on ESP32) rides through simulated `6x-7x` (`180 A`) exponential startup decay (`<= 4.5 s`); no live compressor oscilloscope capture is published |
| **300/5 A vs 50/5 A CT Saturation Study** | **Simulation** | Lab 02 models burden-dependent `50/5 A` saturation vs `300/5 A` headroom; steady-state accuracy caveat noted in Section 5 |
| **Modbus CRC-16, Float32 & Firmware Build** | **Automated CI** | `unittest` verifies CRC-16, `ABCD/CDAB` Float32, 64-bit Wh decoding, and NVS state machine; `arduino-cli` compiles `firmware/sistemproteksimotor_pm2230.ino` for `esp32:esp32:esp32` |

---

## 3. Arc42 / C4 Architecture, Pinout & Bench Prototype Hardware

```mermaid
flowchart LR
  PM["Schneider PM2230<br/>RS485 Modbus (500 ms poll)"] --> C1["ESP32 Core 1<br/>Protection &amp; NVS Latch"]
  RTD["MAX31865 + 3-Wire PT100"] --> C1
  C1 -->|"Custom 7.0 s Fixed-Time Debounce"| RL["EL817 5 kV Relay -> Fuji SC-N2 40 A AC-3 (Ith 60 A)"]
  C1 -->|"Shared Atomic Telemetry"| C0["ESP32 Core 0<br/>Web SCADA (10 ms tick) + MQTT"]
```

![C4 Model Architecture](docs/c4_architecture.svg)

| Microcontroller & Expansion Shield | RS485 Modbus & MAX31865 Sensing | 5 kV Optocoupler Relay Stage |
| :---: | :---: | :---: |
| ![ESP32 Shield Assembly](assets/p1_esp32_shield.png) | ![MAX485 RS485 Bus and RTD Interface](assets/p1_max485_rs485.png) | ![EL817 Optocoupler Relay Stage](assets/p1_optocoupler_relays.png) |

### Hardware & GPIO Pinout Summary

Interactive wiring and annotated pinout reference (`pinout_01_motor_scada.svg`, also archived at `docs/pinout_01_motor_scada.svg`) is published on the [Motor SCADA Case Study page](https://oktafianbp.github.io/projects/motor-scada/?view=pinout) alongside [`docs/terminal_block_wiring_schedule.csv`](docs/terminal_block_wiring_schedule.csv).

| Subsystem | Hardware Selected | GPIO / Bus Allocation | Engineering Role |
| :--- | :--- | :--- | :--- |
| **Power Meter** | Schneider EasyLogic PM2230 (`METSEPM2230`) | UART2 `GPIO 16` (RX), `GPIO 17` (TX), `9600 8N1` (default, manual Serial `SCAN`) | True-RMS 3-phase V, I, kW, PF, Hz, and 64-bit Wh via Modbus RTU |
| **Current Transformers** | 3x Schneider `METSECT5MA030` (`300/5 A`, Class 0.5) | Secondary S1/S2 -> PM2230 current inputs | High-headroom inrush measurement (see Section 5 steady-state caveat) |
| **Main Line Contactor** | Fuji Electric `SC-N2` (`18.5 kW / 40 A AC-3`, `Ith 60 A`) | `GPIO 26` -> `EL817` 5 kV opto relay -> `220 VAC` coil | AC-3 switching stage isolated from `3.3 V` MCU logic |
| **Stator Thermal RTD** | `MAX31865` + 3-Wire Platinum `PT100` | SPI `CS=5`, `SCK=18`, `MISO=19`, `MOSI=23` | Lead-compensated stator winding sensing (`+/-0.5 C`, `>= 100.0 C` trip) |
| **Local HMI & Annunciators** | `16x2 I2C LCD`, Active Buzzer, Panel Lamp Relay | `SDA=21`, `SCL=22`, `BUZZER=27`, `LAMP=32` | Local fault code readout and latched alarm indication |

![DOL Inrush Ride-Through vs 7.0 s Sustained Trip Curve (Simulation / Bench)](docs/diagrams/inrush_debounce_curve.svg)

---

## 4. Retrospective Architecture Decision Records (MADR v4.0)

* [ADR-0001 (Retrospective)](docs/adr/0001-architecture.md): Dual-Core FreeRTOS isolation separating Core 1 `500 ms` protection / `7.0 s` fault latching from Core 0 `10 ms` Web HMI serving.
* [ADR-0002 (Retrospective)](docs/adr/0002-iec60947-300-5a-ct-and-dol-debounce.md): `300/5 A` CT selection, custom `7.0 s` fixed-time debounce, and as-built vs IE3 reference boundaries.
* [ADR-0003 (Retrospective)](docs/adr/0003-5kv-opto-and-nvs-fault-latch.md): `5 kV` EL817 opto-isolation, LV/HV panel duct separation, NVS fault latching, and Rev B `GPIO 16` level shifting.

---

## 5. Known Limitations & Rev B Engineering Roadmap

1. **As-Built Constants vs Realistic IE3 380 V Nameplate:** The prototype firmware uses `I_nom = 25.64 A`, `OVERCURRENT_A = 29.49 A`, and `OVERLOAD_W = 16.50 kW` (calculated from 15 kW shaft power at `PF = 0.889`, theoretical `eta = 1.00`). Under a realistic IE3 15 kW 380 V motor (`PF = 0.85`, `eta = 0.92`), input power is `P_in = 16.30 kW` (`I_nom = 29.14 A`), leaving only `+1.2%` margin below `16.50 kW`. **Rev B** calibrates pickup thresholds directly to verified motor nameplate FLA and input kW.
2. **Custom Fixed-Time Debounce vs Inverse-Time Thermal Relay:** The `7.0 s` fault validation timer is a custom fixed-time firmware debounce, not an IEC 60947-4-1 Class 10/20 inverse-time thermal curve; upstream thermal overload protection remains mandatory on production panels.
3. **300/5 A CT Steady-State Accuracy (~10% In):** At `25.64-29.14 A`, a `300/5 A` CT runs at `8.5%-9.7% In`, slightly below the `10% In` lower accuracy bound of IEC 61869-2. **Rev B** evaluates `100/5 A` or `150/5 A` Class 0.5S / 5P10 CTs with verified burden VA calculations.
4. **Rev B 5 V -> 3.3 V Level Shifter on MAX485 RX (`GPIO 16`):** Standard 5 V MAX485 modules can drive `5 V` on `RO` into ESP32 `GPIO 16` (`3.3 V` max). **Rev B** adds a `5 V -> 3.3 V` level shifter (or `1k/2k` voltage divider) on `GPIO 16`, or replaces the module with a native `3.3 V` MAX3485 transceiver.

---

## 6. Documentation Map (Diataxis) & Local Verification

### Tutorial (Quickstart)

1. Run deterministic unit tests locally:
   ```bash
   python -m unittest discover -s tests -v
   ```
2. Open [Colab Lab 02](https://colab.research.google.com/github/oktafianbp/industrial-3phase-motor-protection-scada/blob/main/notebooks/02_iec60947_motor_inrush_and_ct_coordination.ipynb) or [Browser WASM Lab 02](https://oktafianbp.github.io/labs/02-iec60947-motor-inrush-ct/wasm/) to inspect simulated DOL inrush and burden-dependent CT saturation models.

### How-To Guides

* Copy `firmware/secrets.h.example` locally before setting plant Wi-Fi/MQTT credentials; never commit real secrets.
* Verify `firmware/sistemproteksimotor_pm2230.ino` builds cleanly in CI via `arduino-cli` (`esp32:esp32:esp32`, `ArduinoJson@6.21.4`, `PubSubClient`, `LiquidCrystal I2C`, `Adafruit MAX31865 library`).

### Reference

* [`docs/FMEA_and_IEC60947_sizing.md`](docs/FMEA_and_IEC60947_sizing.md) · [`docs/modbus_pm2230_register_map.csv`](docs/modbus_pm2230_register_map.csv) · [`docs/terminal_block_wiring_schedule.csv`](docs/terminal_block_wiring_schedule.csv) · [`docs/motor_trip_envelope.json`](docs/motor_trip_envelope.json)
* [`firmware/pt100_filter_coeffs.h`](firmware/pt100_filter_coeffs.h) · [`docs/colab_02_motor_ct_coordination.svg`](docs/colab_02_motor_ct_coordination.svg)
* [SECURITY.md](SECURITY.md) · [CHANGELOG.md](CHANGELOG.md) · [GitLab Mirror](https://gitlab.com/oktafianbp)

### Explanation

Separating Core 1 `500 ms` protection evaluation from Core 0 `10 ms` Web HMI traffic guarantees deterministic local trip supervision even under degraded plant Wi-Fi or MQTT outages, while explicit Rev B boundaries document every step required to move from bench prototype to certified panel hardware.

## License

Released under the [MIT License](LICENSE). Copyright (c) 2026 Oktafian Bayu Prakosa, S.T.
