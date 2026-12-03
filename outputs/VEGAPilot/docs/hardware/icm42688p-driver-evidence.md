# ICM-42688-P driver evidence and boundary

This driver slice implements identity validation, decoding of the 14-byte temperature/accelerometer/gyroscope output block, and conversion for an explicitly selected full-scale range. The datasheet register map lists temperature at 0x1D, accelerometer data at 0x1F–0x24, and gyroscope data at 0x25–0x2A; each axis is represented by a high byte followed by a low byte. WHO_AM_I is register 0x75 with expected value 0x47. Temperature conversion uses the documented `TEMP_DATA / 132.48 + 25` formula. Full-scale choices reflect the datasheet selectable ranges.

This code does not configure or access a bus, set ODR/filter/power mode, handle interrupts/FIFO, apply a sensor-to-body mounting transform, timestamp acquisition, or check board-level electrical compatibility. The exact test module, bus wiring, pins, voltage levels, desired ODR/filter/full-scale, and orientation still need verification. Conversion output is in g and degrees per second; the platform adapter must apply the verified mounting transform and convert to the common interface's SI units.

## Verification vectors

`tests/unit/test_icm42688p.c` checks WHO_AM_I acceptance/rejection, big-endian signed decoding including extrema, and representative temperature/scale conversions. These host tests have not been run in this environment because no C compiler/CMake was available during the prior environment check.

## Sources

- [TDK InvenSense ICM-42688-P product page and current datasheet link](https://www.invensense.tdk.com/en-us/products/6-axis/icm-42688-p)
- [TDK InvenSense ICM-42688-P datasheet, DS-000347 revision 1.6](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf)
