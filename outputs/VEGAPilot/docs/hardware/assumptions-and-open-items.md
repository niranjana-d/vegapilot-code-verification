# Hardware assumptions and open items

The selected parts below come from the project brief and have not been independently validated for exact revisions, electrical compatibility, wiring, configuration, or behavior.

## ESP32 development/test drone

Brief inputs: ESP32 DevKit V1, ICM-42688-P module, MS5611 module, Holybro M10 GNSS/compass, RadioLink R8EF using preferred SBUS-to-UART, four ReadyToSky 40A OPTO ESCs, four Pro-Range 2212 920KV motors, 1045B propellers, 3S 8000mAh LiPo, and a 433 MHz telemetry radio of unspecified exact model.

Before hardware drivers or bench wiring are implemented, record exact revisions, datasheets, pin mapping, bus/protocol settings, logic levels, power limits, sensor orientation, calibration requirements, output signal requirements, receiver inversion details, telemetry model, and battery measurement design. No value is inferred from a generic product name.

## NIDAR final platform

Brief inputs: ARIES V3 / VEGA ET1031, S500, Darkmatter 60A 4-in-1 ESC, four Reflex RD3115 900KV motors, Swiftwing Edge M10 GNSS/compass, 4S 6800mAh LiPo, QBM 300W/20A NA505B DC-DC, and Simplifly SiK 100mW 433 MHz telemetry.

The official VEGA/C-DAC software package and documentation must establish the compiler, SDK/BSP, startup/linker integration, peripheral APIs, pin map, interrupts, timers, and supported interfaces. Until then the ARIES backend is not implemented. The final architecture assigns all flight-critical computation exclusively to ARIES V3.

## Evidence tracking

For each item, retain the exact source/document revision, verified electrical conditions, test procedure, and result. Keep ESP32 test-drone evidence separate from NIDAR hardware evidence and maintain a BOM traceability record for the applicable competition requirements.
