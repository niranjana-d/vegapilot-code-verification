# MAVLink telemetry freshness gate

`vp_mavlink_telemetry_freshness_apply()` clears attitude, estimated-position, raw-GPS, and battery validity when a sample timestamp is absent, lies in the future, or is older than its caller-configured maximum age. The comparison uses one caller-owned monotonic time basis and includes the exact maximum-age boundary as fresh.

The helper only clears validity; it never restores it. Callers must first update the snapshot from current validated sources, then apply freshness before publishing. Heartbeat has no sensor sample timestamp and is left to the heartbeat producer policy. The helper does not select limits, schedule streams, mutate payload data, or guarantee the application invokes it.

Regression source is registered for fresh boundary, stale, absent timestamp, future timestamp, and preservation of heartbeat/payload data. It has not been built or run in this environment.
