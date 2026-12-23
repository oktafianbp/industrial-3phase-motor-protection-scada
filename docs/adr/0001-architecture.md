# ADR-0001: Dual-Core FreeRTOS Task Isolation Between Protection and SCADA HMI (Retrospective ADR)

- **Status:** Accepted (Retrospective ADR, updated 2026-12-22)
- **Owner:** Oktafian Bayu Prakosa, S.T.

## Context & Decision

Pin deterministic `500 ms` Modbus RS485 + SPI PT100 polling, 5-parameter auto-trip evaluation, custom `7.0 s` fixed-time DOL startup debounce, and NVS fault latching strictly to ESP32 Core 1, while serving local HTTP Web SCADA (`10 ms` handler tick) and MQTT telemetry on Core 0.

## Consequences

Wi-Fi reconnects, browser bursts, or broker dropouts on Core 0 cannot block or delay Core 1 safety polling (`500 ms`) or sustained-fault contactor trip actuation (`7.0 s`).
