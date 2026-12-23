# ADR-0003: 5 kV EL817 Galvanic Opto-Isolation, Duct Separation & NVS Fault Latch (Retrospective ADR)

- **Status:** Accepted with Rev B Hardware Note (Retrospective ADR, updated 2026-12-22)
- **Original Date:** 2026-09-14
- **Live Interactive Proof:** [PLC & Modbus Studio (/plc-studio/)](https://oktafianbp.github.io/plc-studio/)

## Context
Switching an inductive `40 A AC-3` (`Ith 60 A`) Fuji SC-N2 contactor coil beside `3.3 V / 5 V` ESP32 SPI buses (MAX31865 PT100) radiates EMI capable of resetting the MCU or poisoning RTD reads, while power drops could silently clear a mechanical jam fault.

## Decision
1. Enforce physical left/right panel duct separation (`220/380 VAC` left vs `3.3/5 VDC` right).
2. Drive the `40 A AC-3` (`Ith 60 A`) Fuji SC-N2 contactor coil through `5 kV` EL817 optocouplers.
3. Persist trip state to ESP32 non-volatile storage (`NVS`) requiring explicit operator reset after inspection confirms safe telemetry.

## Known Limitation & Rev B Mitigation
- **As-Built 5 V -> 3.3 V UART Interface:** When powering a standard 5 V MAX485 breakout module from the 5 V header rail, its `RO` output can drive `5 V` into ESP32 `GPIO 16` (rated `3.3 V` max). **Rev B** mandates a `5 V -> 3.3 V` level shifter (or `1k/2k` resistor divider) on `GPIO 16`, or migrating to a native `3.3 V` MAX3485 transceiver.

## Consequences
Prevents coil-switching MCU resets and guarantees fail-safe post-trip latch retention across power cycles, with clear Rev B GPIO electrical hardening.
