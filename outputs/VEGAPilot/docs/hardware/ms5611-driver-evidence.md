# MS5611 driver evidence and boundary

The first Phase 5 driver slice implements the MS5611 command-byte construction, conservative conversion deadlines, PROM CRC-4 validation, and datasheet compensation in portable C. It contains no ESP32 bus configuration and does not configure a pin or sensor.

The supported sensor IC has both SPI and I²C interfaces, but the project brief does not identify the external module revision, protocol-select wiring, bus, address strap, supply/logic level, or ESP32 pin map. The concrete bus transport is therefore still blocked on hardware inspection. The driver core accepts only the MS5611 protocol facts documented by TE; it does not assert that a particular test-drone breakout uses either interface.

The compensation output is pressure in Pa and temperature in 0.01 °C. Pressure-derived altitude is not emitted because it needs a selected reference pressure and explicit altitude datum/home policy. Timestamping and conversion scheduling will be added with the nonblocking bus adapter; this core does not claim an acquisition timestamp.

## Verification vectors

`tests/unit/test_ms5611.c` includes the TE AN520 CRC-4 reference PROM vector and the MS5611 datasheet compensation example (D1=9085466, D2=8569150; C1..C6=40127, 36924, 23317, 23282, 33464, 28312). Expected pressure/temperature are 100009 Pa and 2007 centi-degrees Celsius.

## Sources

- [TE MS5611-01BA03 datasheet](https://www.te.com/commerce/DocumentDelivery/DDEController?Action=srchrtrv&DocFormat=pdf&DocLang=English&DocNm=MS5611-01BA03&DocType=Data+Sheet&PartCntxt=MS561101BA03-50)
- [TE AN520 CRC-4 reference](https://www.te.com/commerce/DocumentDelivery/DDEController?Action=srchrtrv&DocFormat=pdf&DocLang=English&DocNm=AN520_C-code_example_for_MS56xx&DocType=Specification+Or+Standard&PartCntxt=CAT-BLPS0003)
