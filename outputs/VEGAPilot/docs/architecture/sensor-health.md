# Sensor health tracker

The portable tracker evaluates one sensor stream at a time. Callers configure a required-field mask, maximum sample age, and number of consecutive read/timestamp failures that produce `FAULT`. Thresholds are supplied by the application; this module does not select flight rates, redundancy, arming policy, or failsafe actions.

`OK` samples require a valid acquisition timestamp that is no later than `now_us` and strictly newer than the prior accepted sample. A timestamp of zero is valid when `timestamp_valid` is true. Samples missing configured required fields are accepted as `DEGRADED` and still advance the timestamp. A complete sample clears the consecutive failure count. `NOT_READY` does not increment that count. Other read errors, missing timestamps, future timestamps, and duplicate/backward timestamps do increment it.

Freshness is computed when a snapshot is requested. An age greater than the configured maximum produces `STALE`, unless the failure threshold has already produced `FAULT`. A new accepted sample can recover a stale/faulted stream; higher-level safety policy must decide whether that recovery is sufficient for the vehicle state. Callers must use acquisition timestamps and `now_us` from the same monotonic time domain.

This tracker does not validate numeric sensor ranges, detect stuck-but-increasing values, compare redundant sensors, debounce recovery, arbitrate criticality, or initiate failsafes. Those behaviors require verified system requirements and belong in later application policy.

## Phase 51: GNSS health policy binding

`system/gnss_health_binding` maps one sensor-health snapshot to `gnss_valid` for failsafe policy. A snapshot is usable only when it has a sample, is `HEALTHY` or `DEGRADED`, and includes both position and fix fields. `STALE`, `FAULT`, missing samples, and incomplete position/fix data clear the flag. The generic tracker still needs a GNSS driver to validate fix semantics, coordinate ranges, and acquisition timestamps; the binding does not establish estimator navigation validity or choose a recovery action. The RTL/landing safety-cycle variant binds this snapshot alongside battery and MAVLink health before evaluating policy. Host test source covers usable, stale, incomplete, absent, and invalid-status snapshots; execution remains unavailable.

## Phase 52: IMU and barometer policy binding

`system/motion_sensor_health_binding` maps the IMU health snapshot to `readiness.imu_healthy` only when both gyro and accelerometer fields are present and the snapshot remains `HEALTHY` or `DEGRADED`. An unusable IMU while armed also raises the critical-control failsafe input; while disarmed it inhibits readiness without latching that runtime fault. It maps barometer altitude-field health to both arm/mode altitude readiness and failsafe altitude validity. The composed RTL/landing safety-cycle entry point applies this altitude validity to the landing runtime input as well as binding IMU, barometer, and GNSS snapshots with battery and MAVLink health. Raw IMU health does not imply estimator or attitude validity; altitude datum/range checks and all tracker thresholds remain caller configured. Host test source covers valid, stale, incomplete, and invalid-status inputs; execution remains unavailable.
