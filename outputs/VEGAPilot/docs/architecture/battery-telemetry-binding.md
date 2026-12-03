# Battery telemetry binding

`vp_battery_telemetry_binding_map()` maps a healthy, fresh battery-health snapshot into the battery portion of a MAVLink telemetry snapshot. It converts pack current from amperes to centiamperes and consumed capacity from mAh to whole mAh. Missing optional current or consumed-capacity readings use MAVLink's `-1` unknown value.

The generic battery interface does not provide per-cell voltage, temperature, energy consumed, cell count, battery function/type, or remaining percentage. These stay caller-supplied in `vp_battery_telemetry_fields_t`; use protocol unknown sentinels when the application has no validated measurement or configuration. The mapper never derives cell voltages from pack voltage or estimates remaining percent from low/critical state.

Stale/unhealthy input or malformed/unrepresentable values clear `battery_valid` so an older snapshot cannot continue to publish. Other snapshot fields are preserved. Regression source is registered but has not been built or run in this environment.
