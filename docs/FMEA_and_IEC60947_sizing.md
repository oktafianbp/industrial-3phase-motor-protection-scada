# Hardware Sizing, IEC Alignment & Failure Mode Analysis (FMEA)

**Target Machine:** 3-Phase Industrial Air Compressor (15 kW / 20 HP, 380 VAC Line-to-Line, 50 Hz)  
**Firmware Reference:** `PROD_PM2230_V19` (`firmware/sistemproteksimotor_pm2230.ino`)

## 1. Rated Current & Protection Margin Sizing

- **Nominal Line Current:** Under 3-phase 380 VAC, 15 kW shaft output at compressor full-load power factor and efficiency yields `I_nom = 25.64 A`.
- **Overcurrent Pick-Up (`115%` Inom):** `25.64 A * 1.15 = 29.49 A` (`Threshold::OVERCURRENT_A = 29.49f`).
- **DOL Startup Inrush Accommodation:** Direct-On-Line induction motors draw `6x` to `7x` nominal current (`~150 A to 180 A`) during rotor acceleration. Three `300/5 A` Schneider `METSECT5MA030` CTs (Class 0.5, 3 kV insulation) prevent magnetic core saturation during startup, while `TimeCfg::FAULT_VALIDATION_MS = 7000UL` rides through normal 4-5 s startup spikes before tripping on sustained faults.
- **Main Line Contactor Sizing (`IEC 60947-4-1` AC-3):** Selected Fuji Electric `SC-N2` (`18.5 kW / 40 A` AC-3, `Ith = 60 A`, `220 VAC` coil), providing a `+35%` rated switching margin above 15 kW.
- **Voltage Bounds (`380 VAC` Nominal):** Undervoltage `< 342.0 VAC` (`-10%`) and Overvoltage `> 399.0 VAC` (`+5%`) protect compressor stator insulation from phase-drop or utility swell damage.
- **Thermal Limit (`IEC 60751` Class A/B):** Stator winding monitored continuously by a 3-wire Platinum `PT100` via `MAX31865` (`+/-0.5 C`), compensating lead resistance across enclosure runs and tripping at `>= 100.0 C`.

## 2. Failure Mode & Effects Analysis (FMEA) Summary

| Failure Mode | Operational Hazard | Implemented Hardware & Firmware Control |
| :--- | :--- | :--- |
| **Single-loop HTTP/Wi-Fi stall blocks overcurrent trip** | Delayed contactor opening burns stator windings | ESP32 Core 1 pinned strictly to 500 ms Modbus + SPI protection; Core 0 handles Web SCADA & MQTT asynchronously via FreeRTOS mutexes |
| **Coil switching transient corrupts RS485 CRC frames** | False `METER_SENSOR_ERROR` or noisy telemetry | `EL817` 5 kV optocoupler relays; EIA/TIA-485-A common ground tied to PM2230 Terminal 25; physical separation of Right LV and Left 220 VAC ducts |
| **Auto-restart after power-cycle into locked mechanical jam** | Repeated high-inrush shocks & operator injury | Trip state, fault reason, and code are latched into non-volatile ESP32 `NVS Flash`; contactor stays open until explicit fault clearance when live telemetry confirms safe band |
| **Vendor/meter PDU addressing mismatch on commissioning** | Zero/NaN register reads during replacement | Runtime Web SCADA toggles for `-1 / 0` PDU base offset and `ABCD / CDAB` Float32 word swap without reflashing firmware |
