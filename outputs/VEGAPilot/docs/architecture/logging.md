# Logging queue

Phase 21 adds a fixed-size record envelope and a bounded priority queue. Records carry a caller-supplied monotonic timestamp, record type, event ID, priority and up to 64 bytes of payload. Event payload layouts are application-defined; producers must encode armed/mode state, sensor and estimator health, vehicle state, battery/RC/mission/failsafe state, actuator/controller diagnostics and timing data where available.

## Producer and drain behavior

`vp_logging_emit` validates and copies into RAM only. It performs no I/O, allocation, waiting or blocking storage operation. A required caller-supplied try-lock must return immediately; contention returns `NOT_READY`. Queue mutation is bounded by the configured capacity (at most 64 records), including a bounded shift when a lower-priority record is evicted. Calls are safe across producer/drain contexts only when they share the configured try-lock.

The logger task calls `vp_logging_drain_one`, which hands the highest-priority queued record to a bounded nonblocking sink. A sink returns `NOT_READY` when full. The queue then latches storage-full, drops records below SAFETY priority, and retains safety records in RAM. Producers may continue adding safety records until the configured queue fills; at that point an incoming safety record is rejected rather than replacing an existing safety record. Once storage is available, integration calls `vp_logging_storage_recovered` and resumes draining. Other sink errors retain the record and increment an error counter.

## Integration limits

The platform/application must supply the try-lock and sink, schedule the drain outside flight-critical work, persist records, define payload schemas, and surface dropped/error counters. The sink runs while the queue lock is held and therefore must be fast, bounded, nonblocking and non-reentrant. This module has no flash/filesystem implementation, log rotation, timestamp source, or automatic hooks into modes/failsafe/sensors/controllers. Queue capacity is configurable; RAM and timing use must be measured for the target. A finite queue cannot guarantee retention if safety records exceed its capacity.

## Persistent record envelope

Phase 99 adds `log_record_codec`, a deterministic variable-length record envelope for a platform sink. Version 1 encodes `VPLG`, version, record type, priority, payload length, monotonic timestamp (u64 little-endian), event ID (u16 little-endian), payload bytes, and CRC-32/ISO-HDLC over all preceding bytes. The maximum encoded record is 86 bytes. The decoder requires an exact record length, supported version/type/priority, bounded payload length, and valid CRC before producing a record. Storage framing, append atomicity, rotation, retention, and recovery remain responsibilities of the platform sink; version 1 is an internal VEGAPilot format, not a cross-project standard.

`vp_log_record_codec_sink_initialize` adapts `vp_logging_sink_t` to a caller-supplied atomic encoded-record append callback. The callback runs from the existing lower-priority drain path while the logger lock is held; it must remain bounded and nonblocking. The host regression source covers queue-to-encoded-append integration and decoding the stored record, in addition to codec corruption checks.

## EKF diagnostics producer

Phase 66 adds `system/ekf_diagnostics_logging_binding`, which converts changes in the EKF rejection counters into `VP_LOG_RECORD_CONTROL_DIAGNOSTIC` records. Event ID `0x6501` uses a 9-byte payload: source ID (`0` IMU, `1` GNSS position, `2` GNSS velocity, `3` barometer altitude, `4` stationary velocity, `5` compass yaw), followed by the cumulative count and delta as unsigned 32-bit little-endian integers. It baselines the first initialized estimator output and retries queue-full/lock-contention failures without advancing the affected source counter. It does not connect a storage sink, define an external log format, or publish telemetry.

## Failsafe decision records

Phase 148 adds `system/failsafe_logging_binding`, which accepts one completed safety-cycle output and enqueues a `VP_LOG_PRIORITY_SAFETY` event only when its decision changes. Event ID `0xF501`, schema version 1, uses 13 payload bytes: version, action, arbitration priority, flags, target-mode byte (`0xFF` when absent), selected reason (`u32` little-endian), and active-reason mask (`u32` little-endian). Flag bits 0 through 4 represent target present, mission abort required, disarm required, mode commands blocked, and critical latch. The binding advances its deduplication/timestamp state only after logger queue acceptance, so lock contention and queue-full outcomes can be retried. It is a caller-invoked producer; storage sink and safety-cycle scheduling remain application responsibilities.
