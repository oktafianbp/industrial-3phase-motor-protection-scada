# ADR-0002: 300/5 A Class 0.5 CT Selection & Custom 7.0 s Fixed-Time DOL Debounce (Retrospective ADR)

- **Status:** Accepted with Rev B Caveats (Retrospective ADR, updated 2026-12-22)
- **Original Date:** 2026-09-12
- **Live Interactive Proof:** [ISA-101 SCADA Control Room (/scada/)](https://oktafianbp.github.io/scada/) | [IEC Motor API (/api/calc-motor)](https://oktafianbp-portfolio.pages.dev/api/calc-motor?kw=15&v=380)

## Context
The 15 kW (380 VAC) compressor prototype uses as-built firmware constants `I_nom = 25.64 A`, overcurrent pickup `>= 29.49 A` (`115%`), and overload pickup `>= 16.50 kW` (whereas a realistic IE3 380 V reference at `PF = 0.85, eta = 0.92` yields `P_in = 16.30 kW, I_nom = 29.14 A`). Direct-On-Line (DOL) startup draws `6x-7x` inrush (~`150-180 A`) for `<= 4.5 s` (modeled in Bench / Simulation).

## Decision
1. Specify `300/5 A` Class 0.5 current transformers (`METSECT5MA030`) with Schneider PM2230 power metering over RS-485 (`9600 8E1`).
2. Enforce a custom fixed-time `7.0 s` startup debounce window (`FAULT_VALIDATION_MS = 7000UL`) before latching sustained overcurrent/overload faults. (This is a custom fixed-time firmware debounce, not an IEC 60947-4-1 inverse-time curve.)
3. Validate bounds programmatically via CI unit tests and Lab 02 simulation.

## Caveats & Rev B Roadmap
- **Steady-State CT Accuracy:** At `25.64-29.14 A`, a `300/5 A` CT operates at `8.5%-9.7% In` (just below the `10% In` lower accuracy bound of IEC 61869-2). Rev B evaluates `100/5 A` or `150/5 A` Class 0.5S / 5P10 CTs with verified burden VA calculations.
- **Burden-Dependent 50/5 A Comparison:** The `50/5 A` saturation curve in Lab 02 is a burden-dependent **Simulation**, not a field oscilloscope trace.
- **IE3 Nameplate Calibration:** Rev B rescales `OVERCURRENT_A` and `OVERLOAD_W` directly to physical nameplate FLA and `P_in` (`16.30 kW` / `29.14 A` reference).

## Consequences
Provides linear headroom through simulated `180 A` DOL startup peaks while tripping sustained overcurrent faults past `7.0 s`, with documented Rev B calibration improvements.
