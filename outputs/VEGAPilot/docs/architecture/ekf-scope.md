# Phase 8 EKF scope

The first estimator slice defines the 15-dimensional error-state ordering as position, velocity, attitude error, gyro bias, and accelerometer bias. It stores the 16-value nominal state and a fixed-size 15×15 covariance. Initialization requires an explicit normalized body-FRD-to-NED attitude, nominal state, covariance diagonal, and caller-supplied noise/covariance limits; this module does not infer that initialization from sensor observations.

IMU prediction validates required fields and acquisition timestamp order, rejects duplicate/out-of-order/over-limit intervals without advancing the accepted timestamp, subtracts configured bias states, integrates the body-to-NED quaternion, rotates accelerometer specific force, adds positive-down NED gravity, and propagates position/velocity. Covariance uses a first-order discrete error-state transition with fixed arrays and diagonal process-noise terms, then checks finite values, symmetry tolerance, positive diagonals, and configured diagonal caps. The current candidate state/covariance is committed only after validation. One rejected input degrades estimator health; a later accepted prediction restores it. Covariance corruption enters a fault state that requires explicit reinitialization.

Output includes the nominal state, timestamp, health, rejected-sample count, and marginal standard deviations. Consumers do not need the covariance matrix for routine control.

This remains a partial EKF implementation. Phase 59 adds a bounded stationary-window initialization seed, Phase 60 adds finite nominal-state and unit-quaternion integrity checks at runtime boundaries, Phase 61 adds caller-configured Euclidean limits for nominal position, velocity, and IMU biases, Phase 62 adds caller-configured IMU input magnitude limits, Phase 63 adds a caller-confirmed zero-velocity update, Phase 64 adds a fresh, matching IMU-health binding for that update, Phase 65 exposes per-source observation rejection counters through estimator output, Phase 66 logs counter changes into the bounded RAM queue, Phase 67 adds gyro/specific-force sanity gates to zero-velocity admission, Phase 68 adds a bounded IMU-only stationarity candidate classifier, Phase 69 adds current-epoch compass yaw fusion, Phase 70 adds a healthy/fresh/current-epoch compass binding, Phase 71 adds caller-configured magnetic calibration and tilt-compensated yaw derivation, Phase 72 composes heading derivation with health-qualified compass fusion in one call, Phase 73 adds bounded exact-epoch EKF checkpoints, Phase 74 adds a bounded accepted-aiding event journal per checkpoint, Phase 75 adds exact checkpoint restoration into caller-owned EKF scratch, Phase 76 adds transactional delayed-event replay, Phase 77 adds a health-qualified delayed barometer adapter, Phase 78 adds a health-qualified delayed GNSS adapter, Phase 79 adds delayed compass replay using the retained historical attitude for tilt compensation, Phases 80–82 register delayed replay and history edge-case regression source, Phase 83 adds health-qualified delayed zero-velocity fusion tied to the exact retained IMU sample, Phase 84 adds transactional current-epoch aiding application with automatic event journaling, Phase 85 adds journaled current-epoch barometer, GNSS, and compass adapter paths, Phase 86 adds history-aware IMU prediction, Phase 87 stages the prediction and checkpoint before committing either, Phase 88 rejects malformed history-ring metadata and event counts before access, and Phase 89 validates checkpoint contents before exposing or replaying them. Registered replay tests remain unexecuted, and broader numerical validation remains open. Validated vehicle-specific state/input envelopes, proven zero-velocity confirmation, controlled recovery, and full flight validation remain open. It is not suitable for arming or flight.

## Phase 38: aligned local-position observation

`vp_ekf_update_position_ned()` adds one bounded 3-axis position observation update. The caller must convert the observation to the estimator's local NED origin and matching altitude datum, and provide per-axis measurement variance. The observation timestamp must exactly match the latest accepted IMU state timestamp; out-of-epoch or delayed observations are rejected because this implementation has no state history or repropagation. Each axis uses an independently configured normalized innovation-squared gate and Joseph-form covariance update. The error correction is injected into position, velocity, attitude, and bias states through the existing covariance cross terms. Rejected observations leave the nominal state and covariance unchanged and mark health degraded. The gate limit and measurement variances require system-level tuning from verified GNSS and estimator performance; no values are selected for flight use here.

This is only the local-position measurement primitive. It does not convert geodetic GNSS coordinates, reconcile altitude datums, fuse GNSS velocity, buffer delayed measurements, or establish estimator validity for arming or flight. The expanded EKF host test source has not been built or run in this environment.

## Phase 39: aligned local-velocity observation

`vp_ekf_update_velocity_ned()` adds the corresponding three-axis local NED velocity measurement update. It shares the fixed-memory scalar sequential update path, but uses its own per-axis measurement variance and normalized innovation-squared limit. Covariance cross terms can correct position, attitude, and bias along with velocity. Both position and velocity observations must match the current IMU epoch exactly; the caller remains responsible for transforming and time-aligning GNSS data. The interface treats the three axis variances as independent and has no cross-axis measurement covariance input. Delayed measurements, joint position/velocity covariance handling, GNSS-to-local conversion, and flight validation remain open. Test source covers a nominal velocity correction; the host suite could not be built in this environment.

## Phase 40: covariance positive-definiteness check

Every predicted or observation-updated covariance now receives a bounded Cholesky factorization check after finite-value, symmetry, and diagonal-limit validation. A failed factorization latches EKF health to FAULT; candidate updates do not commit their nominal state or covariance. The factor workspace is fixed in the estimator context. This checks positive definiteness for the currently required positive-diagonal covariance; it is not a complete state-validity or estimator-integrity monitor. Test source includes a symmetric positive-diagonal but indefinite covariance case. It has not been run because the local C build tools are unavailable.

## Phase 53: estimator output health binding

`system/estimator_health_binding` maps one EKF output into readiness and failsafe fields using caller-configured maximum output age, marginal standard-deviation limits for position/velocity/attitude, and a minimum quaternion norm. The EKF must report `HEALTHY`; output timestamps must not be in the future or older than the configured age; nominal fields and uncertainty values must be finite. Position uncertainty gates navigation/position validity, vertical velocity uncertainty gates vertical-state validity, attitude normalization and uncertainty gate attitude validity, and altitude uncertainty gates altitude validity. The all-health RTL/landing safety-cycle entry point applies estimator-derived navigation, altitude, and vertical-state validity to the guidance inputs before advancing them. The mapper does not establish sensor provenance, choose tuning thresholds, validate geodetic datum, or replace target estimator testing. Host test source covers healthy, stale, uncertain, and invalid inputs; execution remains unavailable.

## Phase 54: timestamped GNSS-to-EKF binding

`system/gnss_ekf_binding` validates a timestamped 3-D GNSS fix, requires position, altitude, and fix fields, converts its geodetic coordinate through the captured navigation home (which enforces explicit altitude-datum compatibility and local-radius bounds), and applies the local-NED position update. A valid optional NED velocity field is fused in the same transaction. The observation timestamp must exactly equal the latest accepted IMU epoch, and the EKF must be initialized and healthy. Position and velocity variances are explicit per-axis caller configuration. A persistent caller-owned EKF scratch workspace ensures a rejected position or velocity update leaves the live EKF unchanged. This does not support delayed GNSS, 2-D fixes without altitude, cross-axis covariance, sensor-health qualification, or flight tuning. Host test source covers aligned position/velocity, optional velocity, datum/fix/epoch rejection, and rollback; build execution remains unavailable.

## Phase 55: GNSS health-qualified EKF fusion

The GNSS-to-EKF binding now requires a sensor-health snapshot in `HEALTHY` state, with a successful last read, required position/altitude/fix fields (and velocity fields when fused), and age within an explicit caller-configured limit. Sensor-health snapshots expose the acquisition timestamp so the binding can confirm the health record belongs to the exact GNSS sample being fused. Degraded, stale, absent, incomplete, mismatched, or over-age health records do not update the EKF. This is a portable policy boundary; the caller must still construct the snapshot from the same validated driver sample and monotonic clock. Host test source covers stale/unhealthy/mismatched snapshot rejection; execution remains unavailable.

## Phase 56: GNSS accuracy qualification

Before converting or updating the EKF, the binding now requires positive finite horizontal and vertical accuracy estimates from the same health-qualified sample and compares them with explicit caller-configured maximum limits. Poor reported accuracy returns `NOT_READY`; missing or malformed accuracy returns `DATA_INVALID`. These values are used only for admission checks and do not silently become EKF measurement variances because their statistical meaning is driver-specific. No hardware accuracy limits or receiver semantics are assumed. Host test source covers missing, malformed, and over-limit accuracy; execution remains unavailable.

## Phase 57: explicit GNSS accuracy fallback

To support receivers that do not report usable accuracy, the binding permits both accuracy fields to be absent only when `allow_configured_accuracy_fallback` is enabled. The caller's validated per-axis position variance is then used unchanged, and the output marks `accuracy_fallback_used`. A one-sided accuracy report remains invalid; if both fields are present, the Phase 56 finite/range gates still apply. The fallback is never selected implicitly. Host test source covers explicit fallback use and reports the selection; execution remains unavailable.

## Phase 58: health-qualified barometer vertical aiding

`vp_ekf_update_down_position_ned()` adds a scalar positive-down position observation with the EKF's independent barometer innovation gate and rejection counter. `system/barometer_ekf_binding` accepts only a fresh healthy altitude field whose health timestamp matches the sample and whose epoch matches the current IMU state. Navigation converts MSL or ellipsoid altitude only when it matches the captured home's datum; explicit home-relative altitude is also supported. Other/unknown datums, stale or impossible altitude values, and out-of-epoch samples are rejected. The configured measurement variance and altitude/age limits remain caller choices. This does not equate GNSS and barometer altitude, initialize the estimator, run the live sensor task, or establish flight readiness. Registered test source covers scalar EKF correction, datum conversion and rejection boundaries; tests remain unrun.

## Phase 59: bounded stationary-window initialization

`ekf_stationary_initializer` accumulates a bounded window of timestamp-ordered gyro and accelerometer samples only while an independent caller policy confirms the vehicle is stationary. It rejects invalid fields, excessive gyro rate, specific-force magnitude outside the configured gravity band, timestamp gaps, overlong windows, and excessive per-axis sample variance. On completion, the module estimates gyro bias and accelerometer bias, derives roll/pitch from specific force, and uses an explicit caller yaw seed. Initial covariance is caller supplied and the yaw-error variance must meet a configured minimum, so the seed does not claim absolute heading. The module emits a nominal-state/covariance seed for the existing `vp_ekf_initialize()` API; it does not itself initialize or reinitialize an active EKF. Static host-test source covers completion, motion/reset, timing gaps and yaw-uncertainty configuration; execution remains unavailable.

## Phase 60: EKF nominal-state integrity

The EKF now checks that all nominal vector fields are finite and that the body-to-NED quaternion remains finite and unit length before prediction and measurement correction. Error-state injection reports quaternion-normalization failure instead of silently continuing, and corrected candidate state is validated before commit. Output retrieval rejects invalid nominal state. Invalid live estimator state latches a runtime fault during prediction/fusion; output retrieval is const and reports the invalid state without changing health. This is a numerical integrity guard, not a physical envelope check: position, velocity, and bias magnitude limits, numerical regression evidence, and controlled recovery remain open. No new tests were added or run in this phase.

## Phase 61: nominal-state magnitude limits

The EKF configuration now requires finite, positive Euclidean limits for local-NED position, NED velocity, gyro bias, and accelerometer bias. Initialization rejects nominal state outside those limits. Prediction and observation correction validate the candidate state before commit; an out-of-bounds candidate is rejected and latches the estimator fault. Runtime state and output access also enforce the limits. These values must come from the integrating system's documented operating envelope; no hardware or flight thresholds are supplied here. Existing host and fault-injection configuration fixtures were updated with broad compatibility limits only. No tests were added or run in this phase.

## Phase 62: bounded IMU input magnitudes

The EKF configuration now requires finite, positive maximum vector magnitudes for raw body gyro rate and accelerometer specific force. Prediction rejects non-finite or over-limit IMU values before propagation, increments the existing rejected-IMU counter, marks the estimator degraded, and leaves its accepted timestamp and nominal/covariance state unchanged. The limits are caller supplied because exact sensor ranges and installed configuration are not verified. Host/fault configuration fixtures use broad compatibility values; these are not driver limits or flight tuning. No tests were added or run in this phase.

## Phase 63: caller-confirmed zero-velocity aiding

`vp_ekf_update_zero_velocity_ned()` applies a zero NED velocity observation only when the caller passes an independent stationary confirmation. It requires an exact current IMU epoch, uses caller-supplied per-axis equal variance and its own configured innovation gate/rejection counter, and applies the existing Joseph-form vector update. Cross-covariance may correct attitude and bias states along with velocity. A false confirmation returns `NOT_READY` without changing estimator health or state. This API does not detect stationarity, qualify the IMU health snapshot, prove zero velocity from low-speed/hover data, or tune variance/gate values. Configuration fixtures were updated; no tests were added or run.

## Phase 64: health-qualified zero-velocity binding

`system/zero_velocity_ekf_binding` admits zero-velocity aiding only when the caller independently confirms stationarity and the matching IMU health snapshot is healthy, successful, fresh, and contains gyro plus accelerometer fields. The raw IMU sample timestamp must match both the snapshot timestamp and the current EKF epoch. Sample vector fields must be finite. Variance and the health-age limit remain explicit caller configuration. This adapter does not implement a stationarity detector, derive health from the driver, or validate the caller's stationarity decision. No tests were added or run.

## Phase 65: estimator update diagnostics

`vp_ekf_output_t` now includes the existing rejected-update counters for GNSS position, GNSS velocity, barometer altitude, and stationary zero-velocity aiding, alongside the IMU rejection count. `vp_ekf_get_output()` copies them into the same timestamped output snapshot so callers can correlate estimator health and uncertainty with source-specific update rejections. These are diagnostics only; they do not add logging, telemetry transport, alert thresholds, or define every internal numerical fault as an observation rejection. No tests were added or run.

## Phase 66: EKF diagnostics logging producer

`system/ekf_diagnostics_logging_binding` observes timestamped estimator outputs and emits one bounded control-diagnostic record for each changed IMU/GNSS/barometer/zero-velocity rejection counter. The record contains the source ID, current cumulative count, and delta in a documented little-endian payload. The first initialized output establishes a baseline. If the bounded logging queue cannot accept a record, the producer retains that source's prior count and retries on a later call. Counter decreases are treated as reinitialization and establish a new baseline. This producer does not write storage, send telemetry, set alert thresholds, or guarantee retention if the queue remains full. No tests were added or run.

## Phase 67: zero-velocity IMU sanity gates

The zero-velocity binding now additionally requires the current raw gyro-rate magnitude to be below a caller-configured limit and the accelerometer specific-force magnitude to remain within a caller-configured band around configured gravity. A sample outside either range returns `NOT_READY` without applying zero-velocity aiding. The limits are caller selected and require validation against the installed IMU and vehicle; these instantaneous checks do not establish stationary velocity or distinguish constant translation from rest. Independent stationarity confirmation remains mandatory. No tests were added or run.

## Phase 68: bounded IMU stationarity candidate

`imu_stationarity_candidate` accumulates a fixed-size timestamp-contiguous sample window using Welford statistics for gyro and per-axis specific-force variance. It requires caller-configured gravity, gyro-rate, specific-force, variance, sample-count, interval, and window limits. Invalid fields, motion outside instantaneous bounds, timestamp discontinuity, or excessive variance clear the candidate. Once raised, the candidate remains valid only while qualifying samples continue and expires when the configured window elapses. The output is explicitly only an inertial stationarity candidate: constant-velocity translation can produce similar IMU data, so it must not alone authorize zero-velocity aiding. No ZUPT integration or tests were added or run.

## Phase 69: current-epoch compass yaw fusion

`vp_ekf_update_compass_yaw_ned()` accepts a calibrated, tilt-compensated heading in local NED, expressed as radians clockwise from north, with caller-supplied variance. It requires an exact current IMU epoch, wraps angular residuals across ±π, applies a caller-configured normalized innovation gate, and uses a scalar Joseph-form covariance update with the yaw derivative for the body-frame attitude error. Near-vertical heading geometry is rejected because yaw is not observable there. The EKF reports a compass-yaw rejection counter and the existing bounded diagnostics producer logs its changes. Delayed compass data, raw magnetometer calibration/tilt compensation, declination, sensor-health qualification, and hardware thresholds remain outside this phase. No tests were added or run.

## Phase 70: health-qualified compass yaw binding

`system/compass_yaw_ekf_binding` requires a healthy, successful, fresh compass health snapshot with the compass field present, matching the exact timestamp of the sample. It also requires a finite nonzero field within a caller-selected magnitude bound, a healthy initialized EKF, and exact current IMU epoch. Its original `apply()` entry point accepts a caller-provided calibrated, tilt-compensated NED heading and configured variance. Hard/soft-iron calibration, heading derivation, tilt compensation, declination, and hardware field limits were outside Phase 70; Phase 71 adds heading derivation and Phase 72 composes it with this admission path. No tests were added or run.

## Phase 71: calibrated, tilt-compensated compass heading

`system/compass_heading` subtracts caller-supplied hard-iron offset, applies a caller-supplied row-major 3x3 soft-iron correction matrix, and tilt-compensates the body-FRD magnetic field using roll and pitch from the healthy, current-epoch EKF attitude. It applies caller-supplied east-positive declination and emits a wrapped NED yaw in radians clockwise from north. Configuration includes explicit corrected-field and horizontal-field bounds. This calculation can be paired with the Phase 70 health-qualified binding; it does not infer calibration, sensor-to-body mounting, declination, or hardware limits. No tests were added or run.

## Phase 72: composed calibrated compass fusion

`vp_compass_yaw_ekf_binding_apply_calibrated()` composes Phase 71 heading derivation and Phase 70 sample/health/epoch admission, then invokes the Phase 69 EKF update. A caller can supply the sample, matching health snapshot, calibration configuration, and configured yaw variance through one adapter call. Failed calibration, freshness, epoch, innovation, or covariance checks do not partially apply an EKF correction. Calls must be serialized with the estimator update task. Calibration coefficients and sensor mounting remain caller-supplied and unvalidated. No tests were added or run.

## Phase 73: bounded exact-epoch EKF history

`ekf_history` stores up to 32 caller-buffered estimator checkpoints. Each entry captures a healthy timestamped nominal/output snapshot, the accepted IMU sample for that epoch when present, and the symmetric covariance in packed lower-triangle form. The caller records after initialization and after all accepted same-epoch aiding updates; duplicate newest timestamps replace the checkpoint, capacity overflow evicts the oldest, and callers clear history when reinitializing the EKF. Lookups are exact-timestamp only and return a reconstructed symmetric covariance. The caller allocates both ring storage and lookup snapshots outside the flight-task stack. This creates a bounded state history but does not replay IMU or aiding events, interpolate between epochs, or enable delayed measurement fusion. No tests were added or run.

## Phase 74: bounded accepted-aiding event journal

Each history checkpoint can now retain up to eight accepted aiding events: NED position, NED velocity, paired GNSS position/optional velocity, down position, zero velocity, or compass yaw. Callers append an event only after the corresponding EKF update succeeds and at the checkpoint's exact timestamp. Re-recording the newest checkpoint preserves its event list so a caller can refresh the checkpoint after fusion. An event overflow marks that checkpoint truncated and returns `NOT_READY`; retrieval exposes the truncation flag. The journal is caller-maintained and does not detect omitted events. No tests were added or run.

## Phase 75: exact checkpoint restoration

`vp_ekf_history_restore()` restores a captured nominal state, covariance, timestamp, IMU sample context, health, and rejection counters into a distinct caller-owned EKF workspace that uses the same configuration. It rejects missing epochs and never mutates the template/live EKF. The caller must allocate the large scratch workspace outside the flight-task stack and clear/reseed history after EKF reinitialization. This is a restore primitive only; replay and transactional replacement of future checkpoints remain open. No tests were added or run.

## Phase 76: transactional delayed aiding replay

`vp_ekf_history_replay_event()` accepts one delayed aiding event at an exact captured IMU epoch, restores the preceding checkpoint into caller-owned scratch, reapplies that epoch's stored IMU sample and accepted aiding events, and replays each later captured IMU sample and event. It requires complete, non-truncated event lists from the measurement epoch through the newest checkpoint, exact agreement between the live EKF and newest checkpoint, and separate scratch EKF and staging-entry storage. It stages revised checkpoints and commits them with the live EKF only if every replayed prediction and update succeeds. If a previously accepted event fails its innovation gate after replay, the whole replay is rejected and live state/history remain unchanged. The caller must ensure all original accepted aiding events were journaled, qualify health before admission, provide adequate memory, and serialize this operation with estimator updates. No tests were added or run.

## Phase 77: delayed barometer fusion adapter

`vp_barometer_ekf_binding_apply_delayed()` applies the existing barometer field, health, age, altitude-range, and datum checks without requiring the sample to match the current IMU epoch. It converts the validated altitude to NED down position and sends an exact historical event to the Phase 76 replay transaction with caller-owned scratch and staging storage. Missing history, stale health, datum mismatch, replay gate failure, or insufficient replay coverage leaves the live EKF unchanged. No tests were added or run.

## Phase 78: delayed GNSS fusion adapter

`vp_gnss_ekf_binding_apply_delayed()` preserves the current GNSS binding's 3-D fix, matching healthy/fresh field snapshot, accuracy-pair/fallback, configured accuracy limit, and navigation-home/datum checks, while allowing the GNSS timestamp to identify an exact retained history epoch. Position and optional NED velocity are journaled and replayed as one compound aiding event. Missing or incomplete history, rejected replay gates, and later replay failures leave the live EKF and history unchanged. The caller still owns the complete aiding-event journal, scratch and staging memory, and serialization with estimator updates. Phase 79 adds delayed compass replay; replay-source coverage, numerical regression, and integration remain open. No tests were added or run.

## Phase 79: delayed compass fusion adapter

`vp_compass_yaw_ekf_binding_apply_delayed()` admits a healthy, fresh compass sample at an exact retained epoch and replays its calibrated NED yaw through the Phase 76 transaction. `vp_compass_yaw_ekf_binding_apply_calibrated_delayed()` looks up the attitude checkpoint at that same timestamp and uses it for roll/pitch tilt compensation before replay; it does not use the live, newer attitude. Both paths preserve compass-field, health/sample identity, configured field-magnitude, yaw-variance, and replay-gate checks. The binding owns persistent lookup and EKF scratch workspaces, which callers should allocate outside the flight-task stack. Caller-maintained complete aiding journals, serialization, replay-source coverage, numerical regression, and live integration remain open. No tests were added or run.

## Phase 80: delayed compass replay regression source

`test_ekf_delayed_compass` is registered in the host unit suite. Its cases cover calibrated yaw derived with the exact retained attitude rather than the live attitude, replay with an earlier journaled barometer event, and unchanged live EKF/history after a delayed compass innovation rejection. CMake and a C compiler are unavailable in this environment, so the source has not been compiled or executed. Broader GNSS/barometer replay coverage and numerical validation remain open.

## Phase 81: delayed GNSS and barometer replay regression source

`test_ekf_delayed_gnss_barometer` is registered in the host suite. It covers a delayed barometer event with an existing aiding event, barometer gate rollback, paired GNSS position/velocity replay, and rollback when the velocity gate rejects after position succeeds on scratch. CMake and a C compiler remain unavailable, so these cases have not been compiled or executed. The registered replay tests still need execution and broader history edge-case coverage.

## Phase 82: history replay edge-case regression source

`test_ekf_history_replay_edges` is registered for endpoint and missing timestamp rejection, truncated-event and missing-IMU rejection, live/history divergence, undersized staging storage, per-epoch event overflow, and replay after ring-buffer wraparound. Failure cases assert that live state and stored history remain unchanged. CMake and a C compiler are still unavailable, so the source has not been compiled or executed. This adds source coverage only, not validation evidence.

## Phase 83: delayed zero-velocity fusion adapter

`vp_zero_velocity_ekf_binding_apply_delayed()` keeps the independent stationary-confirmation, healthy/fresh IMU health, gyro-rate, specific-force, and variance checks from the current-epoch adapter. It requires the supplied timestamped IMU sample to exactly match the retained checkpoint sample before recording and replaying zero-velocity aiding. The binding uses caller-owned persistent history-snapshot and EKF scratch workspaces. Delayed aiding is accepted only for replayable retained epochs with complete journal coverage, and the caller remains responsible for providing a valid stationary decision for that historical sample. Phase 83 registers host-test source for accepted replay, health/confirmation/sample rejection, and transactional rollback; the test remains uncompiled and unrun because CMake and a C compiler are unavailable here.

## Phase 84: transactional current aiding journal

`vp_ekf_history_apply_current_event()` applies one current-epoch aiding event to caller-owned scratch, refreshes a staged copy of the newest checkpoint, appends the event, and commits the EKF plus history only if every step succeeds. A full event journal is marked truncated and the update is not applied. `vp_zero_velocity_ekf_binding_apply_recorded()` connects the existing health, stationary, gyro, and force checks to this transaction. Other measurement bindings can use the generic history API with their corresponding event payloads. Callers must serialize it with estimator and history updates.

## Phase 85: recorded current-epoch sensor bindings

`vp_barometer_ekf_binding_apply_recorded()`, `vp_gnss_ekf_binding_apply_recorded()`, and compass recorded entry points route health-qualified measurements through the Phase 84 transaction. GNSS position and optional velocity are one compound event. The calibrated compass entry point derives heading at the current epoch before staging the event. Registered host-test source covers recorded barometer, GNSS, and compass fusion; it remains uncompiled and unrun because CMake and a C compiler are unavailable here.

## Phase 86: IMU prediction checkpoint capture

`vp_ekf_history_predict_imu()` checks that the live state and covariance still match the newest checkpoint, runs one IMU prediction in caller-owned scratch, and stages an accepted checkpoint before committing both. Rejected samples retain normal EKF rejection diagnostics without advancing history. The host-test source covers accepted capture, rejection recovery, and rejection of prediction after an unrecorded aiding change; it remains uncompiled and unrun because CMake and a C compiler are unavailable here. Calls must be serialized with other estimator and history updates.

## Phase 87: transactional prediction and checkpoint commit

The history-aware prediction path now accepts separate caller-owned EKF scratch and checkpoint staging storage. A prediction or checkpoint validation failure leaves live nominal/covariance/time and history unchanged; rejected IMU samples copy only their normal health and rejection-counter diagnostics back to the live EKF. The registered edge tests verify history stability on rejection. They remain uncompiled and unrun because CMake and a C compiler are unavailable here.

## Phase 88: history ring metadata validation

Public history operations now reject invalid capacity, count, or newest-index metadata before ring arithmetic or storage access. Event counts are checked before copying, appending, or replaying event arrays. Edge tests exercise malformed ring metadata and an out-of-range event count; they remain uncompiled and unrun because CMake and a C compiler are unavailable here.

## Phase 89: checkpoint content validation

Before a checkpoint is returned, restored, replaced, used for current aiding, or replayed, the history layer checks its health, finite nominal values, covariance lower triangle and marginal deviations, retained IMU timestamp/sample fields, and journal events. Malformed checkpoints are rejected before caller output or live EKF state is changed. Regression source covers invalid covariance, mismatched retained-IMU time, invalid journal type, and restore output stability; it remains uncompiled and unrun because CMake and a C compiler are unavailable here.
