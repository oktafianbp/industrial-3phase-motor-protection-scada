# ADR-0002: IEC 60947-4-1 300/5 A Class 0.5 CT Selection & 7.0 s DOL Debounce

- **Status:** Accepted
- **Date:** 2026-09-12
- **Live Interactive Proof:** [ISA-101 SCADA Control Room (/scada/)](https://oktafianbp.github.io/scada/) · [IEC Motor API (/api/calc-motor)](https://oktafianbp-portfolio.pages.dev/api/calc-motor?kw=15&v=380)

## Context
The 15 kW (380 VAC) compressor motor draws `25.64 A` nominal steady-state current, whereas Direct-On-Line (DOL) startup draws `6x-7x` inrush (~`180 A`) for `<= 4.5 s`. Using tight `50/5 A` CTs causes magnetic core saturation during starting peaks and nuisance false trips on instantaneous overcurrent gates.

## Decision
1. Specify `300/5 A` Class 0.5 current transformers (`METSECT5MA030`) with Schneider PM2230 power metering over RS-485 (`9600 8E1`).
2. Enforce a `7.0 s` startup debounce window before latching sustained thermal/locked-rotor trip (`>= 29.49 A`, `115% I_nom`).
3. Validate bounds programmatically via CI unit tests and live browser simulations.

## Alternatives Rejected
- `50/5 A` CTs (saturate magnetically above ~`70-90 A` inrush, corrupting RMS waveform capture).
- Fixed `0.5 s` trip delay without DOL debounce (causes repeated compressor start trips).

## Consequences
Linear RMS measurement through full `180 A` startup transients while reliably tripping locked-rotor sustained faults (`>= 29.49 A` past `7.0 s`).
