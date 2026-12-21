<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/header-dark.svg">
  <source media="(prefers-color-scheme: light)" srcset="assets/header-light.svg">
  <img alt="15 kW 3-Phase Motor Protection & Dual-Core SCADA Controller" src="assets/header-light.svg" width="880">
</picture>

# Industrial 3-Phase 15 kW Compressor Motor Protection & Dual-Core SCADA HMI

[![Protection & Modbus Verification CI](https://github.com/oktafianbp/industrial-3phase-motor-protection-scada/actions/workflows/ci.yml/badge.svg)](https://github.com/oktafianbp/industrial-3phase-motor-protection-scada/actions/workflows/ci.yml)
[![Live Digital Twin](https://img.shields.io/badge/Live_Digital_Twin-oktafianbp.github.io-0B5D4E)](https://oktafianbp.github.io/scada/)

**Hardware-Isolated Field Protection & Real-Time Telemetry Controller**  
Author: **Oktafian Bayu Prakosa, S.T.** ([ISA-101 Control Room (/scada/)](https://oktafianbp.github.io/scada/) · [PLC & Modbus Studio (/plc-studio/)](https://oktafianbp.github.io/plc-studio/) · [Case Study](https://oktafianbp.github.io/projects/motor-scada/) · [Zero-Login Lab 02](https://oktafianbp.github.io/labs/02-iec60947-motor-inrush-ct/) · [ADRs](docs/adr/) · [LinkedIn](https://linkedin.com/in/oktafianbp))  
Standards Referenced: **IEC 60947-4-1** (AC-3 Motor Switching), **ISA-101 (IEC 63303)** (High-Performance HMI), **IEC 62053-21** (Class 1.0 Metering), **IEC 60751** (PT100 RTD), **EIA/TIA-485-A**

![Dual-Core FreeRTOS & EMC Panel Isolation Architecture](docs/diagrams/architecture_dualcore_emc.svg)

---

## 1. Operational Failure Mode Addressed

Heavy shop-floor 3-phase induction motors driving 15 kW (20 HP, 380 VAC line-to-line, **25.64 A nominal**) air compressors draw **150 to 180 A** during Direct-On-Line (DOL) startup and suffer rapid stator insulation breakdown when phase unbalance, undervoltage sags, mechanical compressor jams, or blocked cooling airflow go undetected.

Conventional single-loop microcontroller monitors introduce a critical hazard: HTTP web requests, Wi-Fi reconnections, or MQTT broker timeouts block the main execution thread and delay contactor trip actuation.

---

## 2. Dual-Core FreeRTOS Architecture & 7.0 s DOL Debounce Curve

Firmware `IEC 60947-4-1` pins protection and network HMI workloads onto separate physical ESP32 cores so Wi-Fi stalls can never delay contactor opening, while a **7.0 s** startup validation timer prevents nuisance trips on 180 A DOL startup inrush.

![IEC 60947-4-1 Inrush Ride-Through vs 7.0 s Sustained Trip Curve](docs/diagrams/inrush_debounce_curve.svg)

* **Interactive Browser Simulation:** [Launch 3-Phase Motor SCADA & Modbus RTU Digital Twin](https://oktafianbp.github.io/scada/)

---

## 3. Commissioned Hardware Assembly & Wiring Verification

| Microcontroller & Expansion Shield | RS485 Modbus & MAX31865 Sensing | 5 kV Optocoupler Relay Stage |
| :---: | :---: | :---: |
| ![ESP32 Shield Assembly](assets/p1_esp32_shield.png) | ![MAX485 RS485 Bus & RTD Interface](assets/p1_max485_rs485.png) | ![EL817 Optocoupler Relay Stage](assets/p1_optocoupler_relays.png) |

| Subsystem | Hardware Selected | Verified Rating | Engineering Rationale |
| :--- | :--- | :--- | :--- |
| **Power & Energy Meter** | Schneider EasyLogic PM2220 / PM2230 | 35 to 480 VAC L-L, Class 1.0 (IEC 62053-21), RS485 | True-RMS 3-phase voltage, current, active power, power factor, frequency, and 64-bit Wh energy |
| **Current Transformers** | 3x Schneider METSECT5MA030 | 300/5 A ratio (60x), Class 0.5, 3 kV insulation | Prevents magnetic core saturation during 6x to 7x (180 A) DOL motor startup inrush |
| **Main Line Contactor** | Fuji Electric SC-N2 | 18.5 kW / 40 A AC-3 (`Ith 60 A`), 220 VAC coil | Provides a **+35% AC-3 switching margin** above the 15 kW compressor shaft load |
| **Stator Thermal Sensing** | MAX31865 + 3-Wire Platinum PT100 | IEC 60751, +/-0.5 °C accuracy, 3.0 s glitch filter | Compensates lead-wire resistance across panel routing and detects open/shorted RTD faults |
| **Galvanic & EMC Isolation** | MAX485 + EL817 Optocouplers (5 kV) | EIA/TIA-485-A common tied to PM2230 Term 25 | Isolates 3.3 V MCU logic from 220 VAC contactor coil switching transients (Right LV / Left HV ducts) |

---

## 4. Autonomous 5-Parameter Protection Matrix

| Fault Category | Monitored Source | Trip Threshold (`7.0 s` Debounce) | NVS Latch Identifier |
| :--- | :--- | :--- | :--- |
| **Phase Overcurrent** | PM2230 (`I_R`, `I_S`, `I_T`) | `>= 29.49 A` (115% of `25.64 A` Inom) | `OC-R`, `OC-S`, `OC-T`, `OC-RST` |
| **Undervoltage Sag** | PM2230 (`V_RS`, `V_ST`, `V_TR`) | `< 342.0 VAC` (380 VAC - 10%) | `UNDERVOLTAGE` |
| **Overvoltage Swell** | PM2230 (`V_RS`, `V_ST`, `V_TR`) | `> 399.0 VAC` (380 VAC + 5%) | `OVERVOLTAGE` |
| **Mechanical Jam / Overload** | PM2230 (`P_total`) | `>= 16.50 kW` active shaft power | `OVERLOAD` |
| **Stator Winding Overheat** | MAX31865 3-Wire PT100 | `>= 100.0 °C` winding temperature | `OVERHEAT` |
| **Telemetry / Probe Loss** | Modbus CRC / SPI Fault Byte | `> 3.0 s` continuous loss | `METER_SENSOR_ERROR` / `PT100_SENSOR_ERROR` |

---

## 5. Verification Suite & Repository Layout

Every commit runs deterministic unit tests verifying Modbus RTU CRC-16 frame assembly, IEEE-754 `ABCD/CDAB` decoding, 64-bit Wh energy scaling, 180 A DOL startup ride-through inside `7.0 s`, sustained `>= 29.49 A` trip locking, and NVS manual reset safety interlocks.

```text
industrial-3phase-motor-protection-scada/
├── .github/workflows/ci.yml              # Automated GitHub Actions unit test workflow
├── assets/                               # Bench-validated panel hardware photography
├── docs/
│   ├── diagrams/                         # Dual-Core EMC architecture & DOL inrush curve SVGs
│   ├── FMEA_and_IEC60947_sizing.md       # Rated margin sizing and failure mode controls
│   ├── modbus_pm2230_register_map.csv    # Schneider PM2230 register & word-order table
│   └── terminal_block_wiring_schedule.csv# ESP32 GPIO and LV/HV cable duct routing schedule
├── firmware/sistemproteksimotor_pm2230.ino
├── tools/protection_logic_verifier.py    # Deterministic mirror of IEC 60947-4-1 trip logic
├── tests/test_protection_engine.py       # Automated CI verification suite
└── platformio.ini
```

### Run Automated Verification Locally

```bash
python -m unittest discover -s tests -v
```

## License

Released under the [MIT License](LICENSE). Copyright (c) 2026 Oktafian Bayu Prakosa, S.T.

---

## Architecture Overview

```mermaid
flowchart LR
  PM["Schneider PM2230<br/>RS485 Modbus (500 ms)"] --> C1["ESP32 Core 1<br/>Protection &amp; NVS Latch"]
  RTD["MAX31865 + 3-Wire PT100"] --> C1
  C1 -->|"7.0 s DOL Debounce"| RL["EL817 5 kV Relay -> Fuji SC-N2 40 A AC-3 (Ith 60 A)"]
  C1 -->|"Shared Atomic Telemetry"| C0["ESP32 Core 0<br/>Web SCADA (< 10 ms) + MQTT"]
```

## Interactive Google Colab Computational Lab

[![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/oktafianbp/industrial-3phase-motor-protection-scada/blob/main/notebooks/02_iec60947_motor_inrush_and_ct_coordination.ipynb)

* **Notebook:** [`notebooks/02_iec60947_motor_inrush_and_ct_coordination.ipynb`](notebooks/02_iec60947_motor_inrush_and_ct_coordination.ipynb) (15 kW DOL `180 A` inrush simulation, `300/5 A` vs `50/5 A` CT saturation proof, IEC 60947-4-1 `7.0 s` debounce coordination, Schneider PM2230 IEEE-754 Float32 Modbus decoder & Sparkplug B `NDEATH` verifier).
* **Exported 300 DPI Vector Plot:** [`docs/colab_02_motor_ct_coordination.svg`](docs/colab_02_motor_ct_coordination.svg)

## Governance, Decisions & Dual-Forge Mirror

* **Architecture Decision Record:** [ADR 0001](docs/adr/0001-architecture.md)
* **Security & Changelog:** [SECURITY.md](SECURITY.md) | [CHANGELOG.md](CHANGELOG.md)
* **GitLab Dual-Forge Profile:** [gitlab.com/oktafianbp](https://gitlab.com/oktafianbp) (automated push sync via `.github/workflows/mirror-gitlab.yml`)

<!-- DIATAXIS_V7_START -->
---

## 6. Documentation Map (Diataxis)

### Tutorial (Quickstart)

1. Run `python -m unittest discover -s tests -v` to validate trip matrices (`>= 29.49 A`, `7.0 s` DOL debounce).
2. Open [Colab 02](https://colab.research.google.com/github/oktafianbp/industrial-3phase-motor-protection-scada/blob/main/notebooks/02_iec60947_motor_inrush_and_ct_coordination.ipynb) or [WASM Lab 02](https://oktafianbp.github.io/labs/02-iec60947-motor-inrush-ct/wasm/) to simulate CT saturation.
[![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/oktafianbp/industrial-3phase-motor-protection-scada/blob/main/notebooks/02_iec60947_motor_inrush_and_ct_coordination.ipynb)

### How-To Guides

- Include `firmware/pt100_filter_coeffs.h` (0.25 Hz IIR Butterworth filter) and copy `firmware/secrets.h.example` prior to `pio run`.
- Verify `5 kV` EL817 optocoupler isolation between logic `3.3 V` and Fuji SC-N2 `220 VAC` coil (`40 A AC-3`, `Ith 60 A`).

### Reference

- [C4 Model Architecture Diagram](docs/c4_architecture.svg)
- `firmware/pt100_filter_coeffs.h` & `docs/motor_trip_envelope.json`
- `tests/test_protection_engine.py`
![C4 Model Architecture](docs/c4_architecture.svg)

### Explanation

Pinning real-time Modbus RTU + protection evaluation on ESP32 FreeRTOS Core 1 isolates deterministic `2 Hz` tripping from Core 0 Wi-Fi/WebSocket HMI traffic.
<!-- DIATAXIS_V7_END -->
