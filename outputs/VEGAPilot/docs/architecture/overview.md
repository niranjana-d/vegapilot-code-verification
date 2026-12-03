# Architecture overview

## Layering

1. **Portable application:** estimation, control, flight modes, failsafe, navigation, missions, MAVLink application logic, parameters, logging and health policy.
2. **Portable HAL contracts:** bounded sensor/actuator/time/storage/communication interfaces expressed in platform-neutral C types. The time provider is the first implemented HAL contract.
3. **Platform backends:** ESP-IDF implementation for the development drone; a separate ARIES V3 backend using only verified VEGA/C-DAC SDK and BSP interfaces.
4. **Device drivers:** isolated by device and by hardware configuration. A test-drone driver is never silently reused as the NIDAR hardware driver.

Dependencies point from platform implementations toward portable contracts. Portable code must not include `esp_*`, FreeRTOS, or VEGA SDK headers. `firmware/system/startup` defines a callback-driven high-level startup sequence; platform bindings must keep algorithms in their own modules.

## Safety state at the current milestone

The executable currently reads and logs a boot-relative timestamp through the portable time contract. The portable startup sequencer is not bound in `app_main`, and the MS5611 protocol/math core is not connected to a physical bus. The firmware does not configure sensor/actuator pins and cannot arm, estimate vehicle state, control flight, or send actuator signals. A flight-capable claim requires verified hardware interfaces plus completed implementation and validation gates.

## HAL implementation status

The portable time contract is `firmware/platform/hal/vp_time.h`. The ESP32 adapter uses ESP-IDF `esp_timer_get_time()` and is wired into startup. It supplies a boot-relative monotonic microsecond value only; it does not establish sensor sample timestamps or define task periods. No ARIES clock adapter exists yet.

## ARIES boundary

`firmware/platform/aries_v3/` is reserved for platform-specific code. Until the official toolchain, SDK, BSP, startup files, linker setup, and peripheral documentation are obtained and checked, it contains no fabricated implementation. The portable application remains processor-independent.
