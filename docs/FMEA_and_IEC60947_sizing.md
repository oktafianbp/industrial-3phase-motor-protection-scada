# Hardware Sizing, IEC Alignment & Failure Mode Analysis (FMEA)

**Target Machine:** 3-Phase Industrial Air Compressor (15 kW / 20 HP, 380 VAC Line-to-Line, 50 Hz)
**Firmware Reference:** `firmware/sistemproteksimotor_pm2230.ino` (`v1.0.0-iec60947`)

## 1. As-Built Firmware Constants vs Realistic IE3 380 V Reference

| Parameter | As-Built Firmware Prototype (`sistemproteksimotor_pm2230.ino`) | Realistic IE3 15 kW 380 V Reference | Engineering Audit Note |
| :--- | :--- | :--- | :--- |
| **Assumed PF / Efficiency** | `PF = 0.889`, theoretical `eta = 1.00` (shaft basis) | `PF = 0.85`, `eta = 0.92` | As-built prototype calculated `I_nom` directly from 15 kW shaft output before motor efficiency losses |
| **Input Active Power (`P_in`)** | `15.00 kW` baseline; trip `>= 16.50 kW` (`OVERLOAD_W`) | `16.30 kW` (`15 / 0.92`) | As-built `16.50 kW` leaves only `+1.2%` margin above IE3 `P_in`; Rev B rescales overload pickup to real nameplate `P_in` |
| **Nominal Line Current (`I_nom`)** | `25.64 A` | `29.14 A` (`16304.35 / (sqrt(3)*380*0.85)`) | Rev B updates `OVERCURRENT_A` to 115% of verified motor nameplate FLA |
| **Overcurrent Pick-Up** | `>= 29.49 A` (`115%` of `25.64 A`) | `115%` of verified nameplate FLA | Custom firmware threshold, not an IEC 60947-4-1 inverse-time curve |
| **Fault Validation Timer** | Custom fixed-time `7.0 s` debounce (`FAULT_VALIDATION_MS = 7000UL`) | IEC 60947-4-1 Class 10/20 inverse-time thermal relay | Bench / Simulation validated for `180 A` DOL inrush ride-through; physical panel retains upstream thermal overload coordination |

## 2. Switching, Sensing & Accuracy Caveats

- **Main Line Contactor (`IEC 60947-4-1` AC-3):** Fuji Electric `SC-N2` (`18.5 kW / 40 A` AC-3, `Ith = 60 A`, `220 VAC` coil), providing rated switching margin above the 15 kW compressor motor.
- **Current Transformers (`300/5 A`, Schneider `METSECT5MA030`):** Selected to preserve headroom during high DOL startup currents (`6x-7x I_nom`, `~150-180 A`, modeled in Bench / Simulation). **Accuracy caveat:** At steady-state `25.64-29.14 A`, a `300/5 A` CT operates at `8.5%-9.7% In`, just below the typical `10% In` lower accuracy bound of IEC 61869-2 Class 0.5/1.0 CTs. Comparison against `50/5 A` CT saturation in Lab 02 is a burden-dependent **Simulation** (actual saturation depends on secondary burden VA and ALF).
- **Voltage Bounds (`380 VAC` Nominal):** Undervoltage `< 342.0 VAC` (`-10%`) and Overvoltage `> 399.0 VAC` (`+5%`).
- **Thermal Sensing (`IEC 60751`):** 3-wire Platinum `PT100` via `MAX31865` (`+/-0.5 C`), tripping at `>= 100.0 C` with `3.0 s` fault validation.
- **Execution Cadence Separation:** Core 0 serves the local Web SCADA HMI at `10 ms` tick (`WEB_HANDLER_MS = 10UL`); Core 1 polls PM2230 + MAX31865 every `500 ms` (`SENSOR_POLL_MS = 500UL`) and latches sustained faults after `7.0 s` (`FAULT_VALIDATION_MS = 7000UL`).

## 3. Failure Mode & Effects Analysis (FMEA) & Rev B Mitigations

| Failure Mode | Operational Hazard | As-Built Control & Rev B Mitigation |
| :--- | :--- | :--- |
| **Single-loop HTTP/Wi-Fi stall blocks overcurrent trip** | Delayed contactor opening damages stator windings | **As-Built:** ESP32 Core 1 pinned to `500 ms` Modbus + SPI protection; Core 0 handles `10 ms` Web HMI & MQTT via FreeRTOS mutexes |
| **5 V TTL RS485 module driving 3.3 V ESP32 GPIO 16** | Long-term overvoltage stress on ESP32 UART2 RX pin | **Rev B Hardware Mitigation:** Add bidirectional `5 V -> 3.3 V` level shifter (or `1k/2k` resistor divider) on MAX485 `RO -> GPIO 16`, or use native `3.3 V` MAX3485 transceiver |
| **Coil switching transient corrupts RS485 CRC frames** | False `METER_SENSOR_ERROR` or noisy telemetry | **As-Built:** `EL817` 5 kV optocoupler relays; EIA/TIA-485-A common tied to PM2230 Terminal 25; Right LV / Left 220 VAC duct separation |
| **Auto-restart after power-cycle into locked mechanical jam** | Repeated high-inrush shocks and operator injury | **As-Built:** Trip state and fault code latch into non-volatile ESP32 `NVS Flash`; contactor stays open until explicit operator reset under healthy telemetry |
| **Vendor/meter PDU addressing mismatch on commissioning** | Zero/NaN register reads during replacement | **As-Built:** Runtime Web SCADA toggles for `-1 / 0` PDU base offset and `ABCD / CDAB` Float32 word swap without reflashing |
