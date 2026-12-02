# Industrial 3-Phase 15 kW Compressor Motor Protection & Dual-Core SCADA HMI

**Hardware-Isolated Field Protection & Real-Time Telemetry Controller**  
Author: **Oktafian Bayu Prakosa, S.T.** ([Portfolio](https://bit.ly/oktafianbp-portfolio) · [LinkedIn](https://linkedin.com/in/oktafianbp))  
Standards Referenced: **IEC 60947-4-1** (AC-3 Motor Switching), **IEC 62053-21** (Class 1.0 Metering), **IEC 60751** (PT100 RTD), **EIA/TIA-485-A**

---

## 1. Operational Failure Mode Addressed

Heavy shop-floor 3-phase induction motors driving 15 kW (20 HP, 380 VAC line-to-line, **25.64 A nominal**) air compressors draw **150 to 180 A** during Direct-On-Line (DOL) startup and suffer rapid stator insulation breakdown when phase unbalance, undervoltage sags, mechanical compressor jams, or blocked cooling airflow go undetected.

Conventional single-loop microcontroller monitors introduce a critical hazard: HTTP web requests, Wi-Fi reconnections, or MQTT broker timeouts block the main execution thread and delay contactor trip actuation.

---

## 2. Dual-Core FreeRTOS Deterministic Architecture

To guarantee deterministic trip timing regardless of network load, firmware `PROD_PM2230_V19` pins protection and telemetry onto separate physical cores of the ESP32:

```text
+-------------------------------+     +------------------------------------+     +-------------------------------+
|  380 VAC Field Power & Sense  |     |   ESP32 Dual-Core FreeRTOS Node    |     |  Actuation & Triple-Layer HMI |
|                               |     |                                    |     |                               |
|  Schneider EasyLogic PM2230   |====>| Core 1: Deterministic Safety Loop  |====>| EL817 Optocoupler Relays (5kV)|
|  + 3x CT METSECT5MA030 300/5A |RS485| - 500 ms Modbus RTU (Float32)      |GPIO | -> Fuji SC-N2 Contactor (50A) |
|                               |     | - 5-Param Trip + 7.0 s Debounce    |     | -> Fail-Safe SPDT Pilot Lamps |
|  MAX31865 + 3-Wire RTD PT100  |====>| - NVS Flash Fault Latch            |====>| Local 16x2 I2C Door LCD       |
|  Stator Winding Probe (+-0.5C)| SPI | - 8-Page Local Panel LCD           | I2C | + Panel Acoustic Buzzer       |
|                               |     |                                    |     |                               |
|  Fuji Electric SC-N2 (AC-3)   |     | Core 0: Async HMI & Cloud Uplink   |====>| Sub-10 ms Local Web SCADA HMI |
|  18.5 kW Rating (+35% Margin) |     | - Dual-Mode Wi-Fi (STA + SoftAP)   |Wi-Fi| + 2 s ThingsBoard MQTT Stream |
+-------------------------------+     +------------------------------------+     +-------------------------------+
```

---

## 3. Component Sizing & Industrial Margin Justification

| Subsystem | Hardware Selected | Verified Rating | Engineering Rationale |
| :--- | :--- | :--- | :--- |
| **Power & Energy Meter** | Schneider EasyLogic PM2220 / PM2230 | 35 to 480 VAC L-L, Class 1.0 (IEC 62053-21), RS485 | True-RMS 3-phase voltage, current, active power, power factor, frequency, and energy |
| **Current Transformers** | 3x Schneider METSECT5MA030 | 300/5 A ratio (60x), Class 0.5, 3 kV insulation | Prevents magnetic core saturation during 6x to 7x (180 A) DOL motor startup inrush |
| **Main Line Contactor** | Fuji Electric SC-N2 | 18.5 kW / 40 A AC-3 (`Ith 60 A`), 220 VAC coil | Provides a **+35% AC-3 switching margin** above the 15 kW compressor shaft load |
| **Stator Thermal Sensing** | MAX31865 + 3-Wire Platinum PT100 | IEC 60751, +/-0.5 °C accuracy, 3.0 s glitch filter | Compensates lead-wire resistance across panel routing and detects open/shorted RTD faults |
| **Galvanic & EMC Isolation** | MAX485 + EL817 Optocouplers (5 kV) | EIA/TIA-485-A common tied to PM2230 Term 25 | Isolates 3.3 V MCU logic from 220 VAC contactor coil switching transients |

---

## 4. Autonomous 5-Parameter Protection Matrix

Electrical and mechanical overload trips apply a **7.0-second startup debounce window** to ride through normal compressor inrush before de-energizing Contactor K1, activating the panel alarm, and latching the fault code in non-volatile NVS Flash across power cycles.

| Fault Category | Monitored Source | Trip Threshold | NVS Latch Identifier |
| :--- | :--- | :--- | :--- |
| **Phase Overcurrent** | PM2230 (`I_R`, `I_S`, `I_T`) | `>= 29.49 A` (115% of `25.64 A` Inom) | `OC-R`, `OC-S`, `OC-T`, `OC-RST` |
| **Undervoltage Sag** | PM2230 (`V_RS`, `V_ST`, `V_TR`) | `< 342.0 VAC` (380 VAC - 10%) | `UNDERVOLTAGE` |
| **Overvoltage Swell** | PM2230 (`V_RS`, `V_ST`, `V_TR`) | `> 399.0 VAC` (380 VAC + 5%) | `OVERVOLTAGE` |
| **Mechanical Jam / Overload** | PM2230 (`P_total`) | `>= 16.50 kW` active shaft power | `OVERLOAD` |
| **Stator Winding Overheat** | MAX31865 3-Wire PT100 | `>= 100.0 °C` winding temperature | `OVERHEAT` |
| **Telemetry / Probe Loss** | Modbus CRC / SPI Fault Byte | `> 3.0 s` continuous loss | `METER_SENSOR_ERROR` / `PT100_SENSOR_ERROR` |

---

## 5. Field Commissioning & EMC Layout Features

* **Modbus RTU IEEE-754 Register Map (9600 bps, 8-N-1, Slave ID 1):** Polls holding registers `3020/3022/3024` (L-L Voltages), `3000/3002/3004` (Phase Currents), `3060` (Total kW), `3084` (PF), `3110` (Hz), and `3204` (Total kWh). Includes runtime Web HMI toggles for 0-based/1-based PDU addressing (`-1 / 0`) and word-order swapping (`ABCD / CDAB`) to speed up multi-meter commissioning.
* **Physical Low-Voltage / High-Voltage Separation:** Low-voltage buses (`RS485 GPIO 16/17/4`, `SPI GPIO 5/18/19/23`, `I2C GPIO 21/22`) route exclusively along the right cable duct, physically separated from left-duct 220 VAC coil and pilot-lamp relays (`GPIO 25/26/27/32`).
* **Digital-Twin Pre-Validation:** Control state machines and fault debounce timers were validated in **PlatformIO** and **Wokwi** simulation environments prior to live 380 VAC bench testing.

---

## Repository Contents

* [`firmware/sistemproteksimotor_pm2230.ino`](firmware/sistemproteksimotor_pm2230.ino): Production dual-core ESP32 firmware (all network credentials replaced with safe configuration placeholders).
* [`platformio.ini`](platformio.ini): Reproducible PlatformIO build configuration for `esp32dev`.

## License

Released under the [MIT License](LICENSE). Copyright (c) 2026 Oktafian Bayu Prakosa, S.T.
