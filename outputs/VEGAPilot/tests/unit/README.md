# Host unit tests

Phase 159 registers `test_mission_store` for complete waypoint-policy round-trip, CRC, version, and length rejection with destination preservation, output-capacity handling, and explicit empty snapshots. It has not been compiled or run.

Phase 160 extends `test_mavlink_mission_upload` for storage failure rollback, retry of a failed durable final-item commit, replacement persistence, and explicit clear persistence. The target has not been compiled or run because the host build tools are unavailable.

Phase 161 extends the same target for first-boot empty storage, successful mission restoration, corrupt/read-error rejection, fail-closed mission-change handling, write-only configuration bypass rejection, and preservation of an existing mission when restore fails. It remains uncompiled and unrun.

Phase 162 registers `test_parameter_readiness_binding` for pre-load arming rejection, successful arming after defaults load, storage-fault arming rejection, the parameter pre-arm failure bit, and preservation of unrelated readiness fields. It has not been compiled or run.

Phase 163 registers `test_esp32_nvs_store` against a host mock of ESP-IDF NVS. It covers parameter/mission/calibration callback round trips, calibration key separation, empty-store results, initialization failure propagation, and failed-commit stability. It is uncompiled and unrun; the mock does not verify ESP-IDF NVS recovery or power-loss behavior, target partition configuration, or flash wear.


The tests here are plain C host tests and do not require ESP-IDF or board hardware. Coverage includes sensor, receiver, and battery health; receiver, battery, GNSS, IMU, barometer, and EKF-output snapshot-to-policy bindings; failsafe mode/action; guarded external mode and arm commands; transactional mission-abort binding; the composed receiver-to-failsafe safety cycle including active-mission abort; battery critical-mode routing and stale-data arm inhibition through the composed cycle; actuator-safe landed disarm, actuator-fault readiness propagation and recovery-to-readiness/re-arming, repeated safe-output attempts for armed actuator faults, actuator armed-state gating/safe-output behavior, failsafe event handling, and explicit disarmed-only actuator recovery; protocol cores; scalar/vector/quaternion math; EKF prediction/covariance behavior; PID and cascaded controllers (including altitude, bounded setpoint mapping, ALT_HOLD reference coordination and portable mode adaptation); mixer bounds; mode/arming and failsafe policy; coordinate conversion/home lifecycle; RTL climb/return and automatic landing handoff; landing descent/flare, bounded controller routing, persistent touchdown confirmation, and composed RTL/landing plus battery/MAVLink/GNSS/IMU/barometer/EKF safety-cycle disarm retry; transactional mission behavior; MAVLink framing/authorization; parameter policy; logging priority/locking; scheduler deadline/release arithmetic; and startup ordering/failure safety.

Phases 54–57 add registered host test source for the GNSS-to-EKF binding, including local-NED conversion, optional velocity fusion, exact epoch and health-sample checks, stale/unhealthy/incomplete health rejection, fix/datum rejection, horizontal/vertical accuracy quality gates, explicit configured-variance fallback, and atomic rollback when one observation update fails.

Phase 58 registers barometer-to-EKF coverage for scalar positive-down correction, compatible and home-relative altitude conversion, stale/mismatched health, incompatible datums, out-of-epoch input, and configured altitude bounds.

Phase 59 registers stationary-initializer coverage for successful bounded-window statistics, bias/tilt seed output with uncertain yaw, caller-reported motion reset, invalid acceleration, timestamp-gap reset, and minimum yaw-variance enforcement.

Phase 80 registers delayed-compass replay coverage for exact retained-attitude tilt compensation, replay with an earlier accepted aiding event, and live EKF/history rollback after an innovation rejection. This test source is not compiled or run here because CMake and a C compiler are unavailable.

Phase 81 registers delayed GNSS/barometer replay cases for paired GNSS position/velocity fusion, prior-event replay, and transactional rollback after barometer or GNSS velocity gate rejection. The source remains uncompiled and unexecuted because CMake and a C compiler are unavailable here.

Phase 82 registers history replay edge cases for missing/unsupported epochs, incomplete or truncated journals, live/history mismatch, short staging buffers, journal overflow, and ring-buffer wraparound. This source has not been compiled or run because the host toolchain is unavailable.

Phase 83 registers delayed zero-velocity fusion coverage for accepted exact-sample replay, unconfirmed/stale/nonmatching sample rejection, and rollback after the stationary-velocity innovation gate rejects. The test source has not been compiled or run because the host toolchain is unavailable.

Phase 84 extends zero-velocity coverage for the current-epoch recorded binding, confirming that successful fusion updates the checkpoint and journal together, and that journal overflow marks the checkpoint truncated without applying the observation. This source has not been compiled or run here.

Phase 85 extends barometer, GNSS, and compass binding sources to cover journaled current-epoch fusion. GNSS tests verify paired position/velocity is stored as a compound event. These host tests remain uncompiled and unrun because CMake and a C compiler are unavailable.

Phase 86 extends `test_ekf_history_replay_edges.c` to cover automatic checkpoint capture after accepted IMU prediction, no history advance on rejection followed by recovery, and rejection when live aiding changes were not recorded. The test source is registered but remains uncompiled and unrun because CMake and a C compiler are unavailable.

Phase 87 makes that path transactional using separate EKF scratch and checkpoint staging memory. Edge coverage confirms rejected predictions do not change the saved history. The registered source remains uncompiled and unrun because CMake and a C compiler are unavailable.

Phase 88 adds edge coverage for malformed history ring metadata and event counts. The tests verify public history APIs reject invalid counts and indices before accessing ring storage or event arrays. This source remains uncompiled and unrun because CMake and a C compiler are unavailable.

Phase 89 adds checkpoint validation cases for invalid covariance, retained IMU time, and event payload, including verification that failed restore leaves caller scratch unchanged. This source remains uncompiled and unrun because CMake and a C compiler are unavailable.

Phase 90 registers `test_flight_stability` for sustained tilt detection, exceed/recovery hysteresis, duplicate/stale/unhealthy input handling, and critical-control failsafe mapping. `test_mission_guidance` also now exercises a complete five-waypoint portable guidance sequence. These sources remain uncompiled and unrun because CMake and a C compiler are unavailable.

Phase 91 updates mission tests and the simulation scenario to require horizontal/vertical arrival tolerances and a speed limit before waypoint advancement. Mission guidance now consumes validated local-NED velocity. These test sources remain uncompiled and unrun because CMake and a C compiler are unavailable.

Phase 92 registers `test_manual_control` for bounded mapping, deadband/expo, freshness, failsafe, health-sample identity, and invalid stick/config rejection. The test source remains uncompiled and unrun because CMake and a C compiler are unavailable.

Phase 95 registers `test_mavlink_mission_upload` for paced transfer, out-of-order recovery, commit/readback, frame conversion, application denial preserving the committed plan, and disarmed clear. This source has not been compiled or run because the host toolchain is unavailable.

Phase 96 registers `test_mavlink_standard_telemetry` for heartbeat/attitude/position/raw-GNSS/battery serialization, validity gates, and malformed-value rejection. This source has not been compiled or run because the host toolchain is unavailable.

Phase 97 registers `test_mavlink_command_protocol` for COMMAND_INT coordinate/frame preservation, MAVLink 2 zero-truncated trailing fields, callback dispatch, ACK queue admission, and required-field truncation rejection. This source has not been compiled or run because the host toolchain is unavailable.

Phase 98 registers `test_mavlink_parameter_protocol` for paced list response, typed REAL32 set/readback, authorization admission, and denied-write value preservation. This source has not been compiled or run because the host toolchain is unavailable.

Phase 99 registers `test_log_record_codec` for maximum-size round-trip, exact framing, CRC corruption, invalid-type rejection, and logger-to-encoded-append integration. This source has not been compiled or run because the host toolchain is unavailable.

SBUS receiver coverage registers `test_sbus_receiver` for 11-bit channel extraction/calibration, normalized output, lost/failsafe flags, footer validation, reset, and invalid configuration. It has not been compiled or run because the host toolchain is unavailable.

Phase 101 extends `test_mavlink_mission_upload` to cover `MISSION_CURRENT` sequence/count/state publication, `MISSION_ITEM_REACHED` event conversion, ignored abort events, and out-of-range sequence rejection. This source has not been compiled or run because the host toolchain is unavailable.

Phase 102 registers `test_ubx_nav_pvt` for NAV-PVT field/unit conversion, fix-quality gating, timestamp provenance, checksum rejection and recovery, unsupported-frame ignore, and parser reset. Phase 103 extends the same target with parser-to-health binding checks for healthy sample admission, partial-frame non-refresh, checksum-failure degradation, and recovery. The parser, binding, and regression source have not been compiled or run because the host toolchain is unavailable.

Phase 104 extends `test_failsafe` for explicit emergency landing: ready LAND guidance requests LAND and aborts an active mission, unavailable landing guidance produces a latched no-safe-guidance decision, and a disarmed request inhibits arming. The source is registered but not compiled or run in this environment.

Phase 105 registers `test_mission_control_binding` for the mission → position → velocity control chain, bounded NED acceleration output, completion with no stale target, and transactional rollback when the velocity controller rejects the update. The source is registered but not compiled or run because the host toolchain is unavailable.

Phase 106 registers `test_stabilized_control_binding` for the mode-gated manual → attitude → rate → mixer path, normalized demand bounds, integrated yaw hold, stale/out-of-range input rejection, and disarmed safe output. The source is registered but not compiled or run because the host toolchain is unavailable.

Phase 107 registers `test_position_hold_binding` for first-armed-tick NED reference capture, bounded position→velocity→acceleration correction, disarm recapture, mode-exit cleanup, and invalid-navigation rejection. The source is registered but not compiled or run because the host toolchain is unavailable.

Phase 108 registers `test_gnss_telemetry_binding` for raw GPS snapshot mapping, unknown-field sentinels, no-fix reporting, and transactional rejection of invalid coordinates. The source is registered but not compiled or run because the host toolchain is unavailable.

Phase 109 registers `test_mavlink_telemetry_freshness` for configured age-boundary handling, stale/missing/future timestamps, and preservation of heartbeat and payload fields. The source is registered but not compiled or run because the host toolchain is unavailable.

Phase 110 registers `test_ekf_attitude_telemetry_binding` for health-qualified quaternion-to-Euler mapping, same-epoch gyro-bias-corrected angular rates, explicit boot-time mapping, and mismatched-epoch/readiness rejection. The source is registered but not compiled or run because the host toolchain is unavailable.

Phase 111 registers `test_battery_telemetry_binding` for health-qualified pack telemetry mapping, explicit unknown/optional battery fields, and fail-closed handling of stale or out-of-range values. The source is registered but not compiled or run because the host toolchain is unavailable.

Phase 112 extends `test_navigation` with bounded local-NED-to-geodetic inverse and round-trip coverage. Phase 113 registers `test_ekf_position_telemetry_binding` for MSL global-position, relative altitude, NED velocity, optional heading, and fail-closed readiness behavior. Both sources are registered but not compiled or run because the host toolchain is unavailable.

Phase 114 extends `test_mavlink_mission_upload` for ordered event observation, duplicate suppression, retry after TX queue congestion, malformed event/sequence rejection, and malformed outbox-metadata rejection through `vp_mission_progress_outbox`. The source is registered but not compiled or run because the host toolchain is unavailable.

Phase 115 registers `test_mission_progress_runtime_binding` for atomic mission/controller/event commits and rollback when progress-event retention rejects the update. The source is registered but not compiled or run because the host toolchain is unavailable.

Phase 116 registers `test_mavlink_flight_command_binding` for custom-mode mapping, failsafe rejection, readiness-gated arm, authorized disarm after safe-output confirmation, driver failure, and unsupported commands. The source is registered but not compiled or run because the host toolchain is unavailable.


When CMake and a C compiler are available, run from the repository root:

```powershell
cmake -S tests/unit -B build/unit
cmake --build build/unit
ctest --test-dir build/unit --output-on-failure
```

This environment has no discoverable CMake, C compiler, or ESP-IDF `idf.py`, so the host test executables and ESP-IDF project cannot be built or run here. The suite therefore provides test source coverage, not passing execution evidence.

Phase 117 registers `test_mavlink_application_dispatcher` for mission, command, parameter, unsupported-message routing, and mission timestamp requirements. It has not been compiled or run because the host build tools are unavailable.

Phase 118 registers `test_mavlink_service_runtime` for service ordering, monotonic timestamp propagation, shared TX queue/identity validation, caller-configured MISSION_CURRENT cadence with skipped-release accounting, optional telemetry polling, and bounded runtime-pump invocation. It has not been compiled or run because the host build tools are unavailable.

Phase 119 registers `test_acceleration_to_attitude_binding` for hover/yaw mapping, tilt saturation, thrust tracking, and invalid vertical/thrust-map rejection. It has not been compiled or run because the host build tools are unavailable.

Phase 120 registers `test_autonomous_control_binding` for autonomous setpoint flow to the mixer, disarmed safe output, mode readiness gating, and transactional rejection of invalid timing. It has not been compiled or run because the host build tools are unavailable.

Phase 121 registers `test_scheduler_diagnostics_binding` for repeated/severe flight-critical overrun degradation, failsafe latching/recovery, and noncritical-task isolation. It has not been compiled or run because the host build tools are unavailable.

Phase 122 extends `test_mavlink_service_runtime` to cover caller-configured MISSION_CURRENT cadence and skipped-release accounting. It has not been compiled or run because the host build tools are unavailable.

Phase 123 registers `test_flight_control_dispatch_binding` for STABILIZE/autonomous routing, authoritative mode selection, controller-history reset on mode change, armed missing-input rejection, disarmed safe output without setpoint input on both routes, and invalid mode rejection. It has not been compiled or run because the host build tools are unavailable.

Phase 124 extends `test_flight_control_dispatch_binding` to cover valid command handoff through a mocked actuator owner, stale-input safe fallback without reusing the prior command, disarmed safe output, armed critical-control fault propagation, and actuator write failure propagation. It has not been compiled or run because the host build tools are unavailable.

Phase 125 registers `test_autonomous_setpoint_binding` for ALT_HOLD vertical sign conversion, POS_HOLD and mission acceleration passthrough, RTL velocity-to-acceleration conversion, LAND horizontal/vertical composition, invalid source rejection, readiness-loss/controller reset, and disarmed behavior. It has not been compiled or run because the host build tools are unavailable.

Phase 126 extends `test_flight_control_dispatch_binding` with runtime composition coverage for authoritative mode propagation, valid AUTO_MISSION setpoint-to-actuator flow, and rejected-setpoint safe fallback with critical-control failsafe propagation. It has not been compiled or run because the host build tools are unavailable.

Phase 127 extends the autonomous setpoint and runtime binding regressions to cover upstream controller tracking feedback from actuator-achieved NED acceleration for ALT_HOLD, POS_HOLD, AUTO_MISSION, RTL and LAND, safe fallback when feedback state is missing, and mission feedback controller enablement. These tests are registered but have not been compiled or run because the host build tools are unavailable.

Phase 128 extends `test_flight_control_dispatch_binding` to verify that controller tracking feedback is preflighted on copies before an armed command reaches the actuator, and that missing or disabled mission feedback state produces safe output without a motor write. The target is registered but has not been compiled or run because the host build tools are unavailable.

Phase 129 extends `test_safety_cycle` to cover safety-before-control composition and same-tick control-fault policy reevaluation: receiver loss changes ALT_HOLD to LAND before control, while a critical AUTO_MISSION control fault rechecks policy, latches `NO_SAFE_GUIDANCE` when controllers are unhealthy, and prevents any motor write. It also verifies a failed safe-output callback is returned and marks health failed. The target is registered but uncompiled and unrun because host build tools are unavailable.

Phase 130 extends `test_safety_cycle` to verify failsafe recovery is rejected while armed, accepted only while disarmed with all recovery evidence true, keeps the latch set when safe recovery fails, recovers a FAULT actuator owner, resets control mode history, clears latched critical-control flags only after success, and makes no output call when recovery conditions are incomplete. The target is registered but uncompiled and unrun.

Phase 131 extends `test_safety_cycle` to assert that a control-runtime fault causes the supervisor to attempt safe actuator output before the second failsafe-policy evaluation. The regression is registered but uncompiled and unrun.

Phase 132 adds the missing `writes` field and increments it in the fake actuator callback, making `test_safety_cycle` no-write assertions compile against a real counter. Host compilation and execution are still pending.

Phase 133 updates `tests/simulation` to upload, follow, and require completion of five mission waypoints. It remains uncompiled and unrun; synthetic plant and sensor assumptions are documented in that directory's README.

Phase 135 extends `test_mavlink_command_protocol` to verify an unsupported application command yields an encoded `COMMAND_ACK` with the command ID, result, and GCS target, and that the non-accepted result increments the rejection counter. The target is registered but uncompiled and unrun.

Phase 137 updates `tests/simulation` to run the EKF from mock IMU and same-epoch GNSS/barometer aiding, and to feed its output into mission and control. See the simulation README for scope and limitations; no host build or execution is available here.

Phase 138 registers `test_sensor_calibration` for profile bounds, affine correction, CRC record round-trip, sensor-instance mismatch, uncalibrated/singular profiles, nonfinite input, and corrupt-record rejection. It has not been compiled or run; see [sensor calibration](../../docs/architecture/sensor-calibration.md).

Phase 139 registers `test_receiver_calibration` for protocol-neutral RC channel-map and endpoint validation, receiver-instance matching, uncalibrated rejection, transactional 84-byte CRC record round-trip, and corrupt-record handling. It has not been compiled or run; see [sensor and receiver calibration](../../docs/architecture/sensor-calibration.md).

Phase 140 adds the SBUS calibration adapter and registers `test_sbus_calibration_binding` to cover profile-to-driver mapping, SBUS configuration validation, and unchanged output on rejection. It has not been compiled or run; hardware framing and wiring remain outside this adapter.

Phase 141 adds `calibration_store`, which passes validated versioned sensor/RC records through caller-owned atomic read/write callbacks. `test_calibration_store` covers save/load, corrupted-record rejection without output mutation, and write-fault propagation. It is registered but uncompiled and unrun; no board storage backend or flash policy is selected.

Phase 142 registers `test_imu_calibration_binding` for transactional accelerometer/gyro correction of timestamped samples, including partial-field and missing-profile cases. It has not been compiled or run; the live acquisition/EKF task must still call the binding.

Phase 143 registers `test_compass_calibration_profile` for converting a validated magnetometer profile into the compass-heading configuration and preserving the old output on rejection. It has not been compiled or run; compass fusion remains gated on verified calibration and orientation.

Phase 144 extends `test_mavlink_standard_telemetry` with SYS_STATUS field encoding and bounds for sensor masks, load, link counters and battery remaining. The regression is registered but uncompiled and unrun; caller health aggregation and publication cadence remain open.

Phase 145 registers `test_mavlink_flight_status_binding` for custom-mode mapping, armed/base mode flags, mode-exit/failsafe critical and emergency status, and transactional rejection of duplicate mode IDs. It has not been compiled or run; callers still need to refresh and publish the HEARTBEAT snapshot.

Phase 146 registers `test_mavlink_failsafe_status` for reason/severity mapping, unchanged-decision deduplication, retained event on TX congestion, and recovery notice publication. `test_mavlink_service_runtime` also covers publishing an attached notice through the shared queue. Both are uncompiled and unrun; successful queueing does not prove GCS reception, and the safety-cycle owner must still call `observe()`.

Phase 147 registers `test_mavlink_failsafe_status_binding` for forwarding a completed safety-cycle decision into the failsafe outbox, including argument rejection and duplicate suppression. It is uncompiled and unrun; the application must call the binding after its safety-cycle step.

Phase 148 registers `test_failsafe_logging_binding` for the versioned decision payload, duplicate suppression, retention/retry when the RAM queue is full, and timestamp regression rejection. It is uncompiled and unrun.

Phase 149 registers `test_mission_recommendation_binding` for completion-to-RTL, abort-to-LAND, readiness rejection/retry, critical-failsafe/disarmed guards, and `NONE`/no-safe-guidance behavior. It is uncompiled and unrun.

Phase 150 registers `test_mavlink_signing` for one-block and multi-block SHA-256 signing vectors, signed encode/parse round trip, missing-verifier rejection, replay and freshness rejection, corrupted-signature rejection, and signed-only router enforcement. It is uncompiled and unrun.

Phase 151 extends `test_mavlink` with runtime-wide outbound signing, CRC-checked queued-frame conversion, signature verification after transport output, and retry when the timestamp callback returns `NOT_READY`. It is registered source coverage only and has not been compiled or run.

Phase 152 adds optional `test_mavlink_common_adapter` coverage when `VP_MAVLINK_COMMON_INCLUDE_DIR` points to the official generated Common header root. It imports a signed generated message through VEGAPilot CRC/signature verification and checks checksum/signature rejection plus output stability. The generated headers are absent from this checkout, so this optional target is not configured or executed here.

Phase 153 extends `test_mavlink_signing` to assert that a verified incoming timestamp advances the local high-water mark and its peer replay timestamp, while replay rejection leaves both unchanged. It is registered source coverage only and remains uncompiled and unrun.

Phase 154 extends `test_mavlink_signing` with versioned checkpoint round-trip, replay rejection after restore, preservation of a newer trusted local timestamp, CRC corruption rejection with state preservation, and refusal to restore into an already-used signing context. The 98-byte record excludes the key; secure authenticated anti-rollback storage remains an integrator responsibility. The target remains uncompiled and unrun.

Phase 155 registers `test_mavlink_signing_store` for secure-store load/restore, checkpoint commit, corrupt-record output stability, backend load failure, and commit-error propagation. Phase 157 extends it to ensure secure signing requires a commit backend, commits the merged timestamp before restore returns, and commits incoming replay/outgoing timestamp state before acceptance/output, with no state advance or signature output after commit failure. The test uses a mock callback backend and does not verify real confidentiality, authenticity, atomicity, or anti-rollback behavior; it remains uncompiled and unrun.

Phase 156 registers `test_mission_recommendation_runtime` for retry after `NOT_READY`, one-shot clearing after acceptance, cancellation, superseding terminal results, and rejection of no-safe-guidance requests. It remains uncompiled and unrun.

Phase 158 registers `test_mavlink_signing_setup` for secure-policy rejection, direct-target validation, atomic provision failure behavior, key replacement, and the all-zero disable operation. `test_mavlink` also covers special router interception before generic dispatch and signed-only policy, plus rejection when no special handler is configured. The mock backend does not demonstrate a real secure channel or protected persistent store; the targets remain uncompiled and unrun.
