# Standard MAVLink telemetry producer

The portable producer builds Common HEARTBEAT, ATTITUDE, GLOBAL_POSITION_INT, GPS_RAW_INT, and BATTERY_STATUS payloads from caller-owned snapshots. It is intended to be supplied as the builder callback to the existing telemetry publisher.

Four explicit stream IDs select the message type. Each stream has a separate validity gate. Estimated global position and raw GNSS use distinct fields and flags so raw receiver readings cannot be mistaken for the estimator output. Coordinates, heading/course, fix type, and finite attitude values receive basic range checks before serialization.

Battery status is also supplied explicitly, including cell count/voltages, consumed quantities, current, identification, chemistry type and remaining percentage. Unused per-cell voltage fields are emitted with the MAVLink unknown-value sentinel; a count over ten or remaining percentage outside -1 to 100 is rejected. The module does not infer battery chemistry, number of cells, calibration, or freshness.

This module does not poll sensors, estimate state, check snapshot freshness, choose stream periods or priorities, select mode/status values, perform generated-dialect CRC lookup, or configure a transport. The application must supply fresh validated values, register intended rates with the scheduler, and connect the producer to the publisher and runtime. No defaults are invented for vehicle-specific fields.

`vp_gnss_telemetry_binding_map()` maps a validated GNSS sample into the raw-GPS portion of an existing snapshot. It maps WGS84 coordinates, MSL altitude, fix, satellite count, accuracy, and NED velocity-derived speed/course where those fields are valid. Unknown MAVLink raw GPS fields use the protocol's `UINT16_MAX`/`UINT8_MAX` sentinels. The caller supplies `gps_time_usec` in the selected MAVLink time basis and remains responsible for freshness; the binding leaves the rest of the snapshot unchanged and commits only after validation succeeds.

The EKF-attitude binding requires a healthy estimate, an attitude-valid readiness decision, and a gyro sample from the exact estimator epoch; it converts the quaternion and bias-corrects body rates. The battery binding consumes only a healthy/fresh battery-health snapshot and caller-supplied metadata for fields absent from the pack-level battery interface. Both update only their snapshot fields, and both require caller-owned freshness/publication wiring.

The EKF position binding maps a readiness-qualified local-NED estimate to global position only when the captured home datum is MSL. It uses the bounded navigation inverse, checks MAVLink integer ranges, and emits unknown heading when attitude quality is unavailable. The caller still sets `time_boot_ms` and applies freshness before publication.

Regression source is registered in the host CMake project but has not been compiled or run.
