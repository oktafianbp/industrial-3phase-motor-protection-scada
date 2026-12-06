# ADR 0001: Dual-Core FreeRTOS Task Isolation Between Protection and SCADA HMI

* **Status:** Accepted (2026-12-06)
* **Owner:** Oktafian Bayu Prakosa, S.T.

## Context & Decision

Pin deterministic Modbus RS485 polling, 5-parameter auto-trip, 7.0 s DOL inrush debounce, and NVS fault latching strictly to ESP32 Core 1, while serving local HTTP Web SCADA (< 10 ms) and MQTT telemetry on Core 0.

## Consequences

Wi-Fi reconnects, browser bursts, or broker dropouts cannot block or delay safety trip actuation.
