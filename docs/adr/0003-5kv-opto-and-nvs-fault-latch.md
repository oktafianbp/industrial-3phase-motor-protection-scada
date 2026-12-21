# ADR-0003: 5 kV EL817 Galvanic Opto-Isolation, Duct Separation & NVS Fault Latch

- **Status:** Accepted
- **Date:** 2026-09-14
- **Live Interactive Proof:** [PLC & Modbus Studio (/plc-studio/)](https://oktafianbp.github.io/plc-studio/)

## Context
Switching an inductive `40 A AC-3` (`Ith 60 A`) Fuji SC-N2 contactor coil beside `3.3 V / 5 V` ESP32 SPI buses (MAX31865 PT100) radiates broadband EMI capable of resetting the MCU or poisoning single RTD samples, while transient power drops could clear an active mechanical jam fault silently.

## Decision
1. Enforce physical left/right panel duct separation (`220/380 VAC` left vs `3.3/5 VDC` right).
2. Drive the `40 A AC-3` (`Ith 60 A`) Fuji SC-N2 contactor coil (`+35%` AC-3 switching margin above 15 kW / `25.64 A`) through `5 kV` EL817 optocouplers.
3. Persist trip state to ESP32 non-volatile storage (`NVS`) requiring explicit operator reset after cooling/inspection (`I_rms < 29.49 A`).

## Alternatives Rejected
- Non-isolated GPIO relay driver transistors sharing AC neutral routing.
- Volatile RAM fault flag (clears accidentally on brownouts, risking unsafe auto-restart).

## Consequences
Zero ghost MCU resets during contactor switching and fail-safe post-trip latch retention across power cycles.
