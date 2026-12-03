# ESP32 bench validation plan

## Scope and current state

This plan covers Phase 27 from the project brief: validate the ESP32 test drone on the bench before any flight attempt. It is a procedure, not evidence that hardware has been tested. No physical test results are recorded by this document.

The repository currently contains portable ICM-42688-P and MS5611 protocol/math cores and an ESP32 time adapter. It does not yet bind verified sensor buses, GNSS, RC, telemetry, ESC outputs, or the flight-control modules into `app_main`. Therefore, hardware-dependent cases below remain **BLOCKED** until the board/module revisions, electrical interfaces, wiring, configuration, transport implementation, and output path are verified. Do not substitute guessed pins, voltages, bus rates, pulse ranges, or sensor configuration.

Use [bench results](bench-results-template.md) to record every case. Record `NOT RUN`, `BLOCKED`, `PASS`, or `FAIL`; a missing observation is not a pass. Attach raw logs, photographs of wiring, instrument captures, and firmware/build identifiers as evidence where applicable.

## Safety controls

- Remove all propellers before powering any ESC or motor for actuator tests. Visually verify removal before connecting the flight battery.
- Keep the vehicle restrained and clear of people and loose objects. Use a current-limited bench supply for logic-only checks when the verified board instructions permit it.
- Keep an accessible, independent power disconnect. Confirm its operation before any actuator-stage power-up.
- Start every firmware test disarmed. Confirm safe actuator output at reset, boot, error, and loss-of-command conditions before enabling ESC power.
- Do not connect an ESC until its signal interface, supply arrangement, and safe output behavior are verified from the correct hardware documentation.
- Stop immediately for unexpected actuator motion, heating, smoke, resets, implausible sensor data, unexplained output changes, or loss of the ability to disarm and disconnect power.
- Do not install propellers or proceed to flight based on completion of this bench procedure. Flight requires the separate staged gates and review in the master brief.

## Entry criteria

Before applying power, record the exact ESP32 board revision, sensor/module revisions, receiver and telemetry models, ESC model, wiring revision, firmware commit/source snapshot, build configuration, and test equipment. Verify each electrical interface and power rail against authoritative documentation. Mark unknown values as blocked and resolve them before connecting that device.

Required software evidence:

1. Build the ESP-IDF target with a recorded toolchain/IDF version and preserve the complete build output.
2. Record the produced firmware image identity and configuration. Keep automatic arming disabled and outputs safe by default.
3. Confirm the current startup sequence cannot report ready when required drivers, estimator, actuator-safe initialization, or health checks fail.
4. Confirm the current firmware has a real, bounded logging path for the observations being claimed. If it does not, record that case as blocked rather than inferring values from a host simulation.

## Test sequence

Run in order. A failed or blocked prerequisite stops dependent cases until the issue is resolved and the affected cases are repeated.

### A. Unpowered inspection and logic-only boot

1. Inspect wiring against the recorded wiring drawing; check for shorts and reversed connections with power disconnected.
2. Disconnect ESC signal/power and all propellers. Apply only the verified logic supply.
3. Capture boot output, reset cause if available, firmware identity, startup readiness, and disarmed state.
4. Repeat cold boot and reset. Verify no automatic arming, no unexpected output transition, and safe behavior after a startup callback failure.

**Pass evidence:** repeatable boot; readiness only after required checks; disarmed status; output-safe evidence from a verified observation point. A log line alone does not prove electrical output is safe.

### B. IMU and barometer

For each sensor, first verify the exact module and bus wiring. Then capture raw driver results and converted samples while stationary, during gentle hand rotation/tilt, and after returning to rest. Do not move or power the platform in a way that risks shorting or damaging it.

Check:

- device identity/configuration response where supported by the verified device protocol;
- sample validity and units, plausible stationary behavior, and correct response to gentle orientation changes;
- timestamps are valid, monotonic, and within the configured freshness limit;
- missing, stale, malformed, and driver-error samples change health status deterministically;
- estimator initialization and attitude output remain finite and respond consistently to the measured sensor axes;
- altitude changes consistently with pressure changes; record ambient conditions and do not claim absolute altitude accuracy without a reference.

**Pass evidence:** raw capture, decoded samples, timestamp/freshness record, health transitions, estimator output, and sensor orientation/configuration source. Exact limits must come from verified sensor configuration and project requirements, not guessed bench thresholds.

### C. GNSS and compass

Test with the actual Holybro M10 module and confirmed interface. Record the module variant, output protocol/configuration, time to usable fix, fix/status data, position/altitude fields and validity, sample age, and any available compass fields. Repeat outdoors with clear sky view and document conditions. Compare position against a known reference only when one is available and identified.

Check invalid, stale, out-of-order, and implausible jumps through a controlled software injection or recorded input; do not spoof or transmit GNSS signals. Verify home capture remains blocked until eligibility requirements are met.

**Pass evidence:** raw GNSS stream or driver log, fix/validity transitions, timestamps/ages, health state, home eligibility response, and comparison method. A fix indication alone is not a position-accuracy result.

### D. RC receiver and telemetry

Use the verified receiver interface and verified telemetry model/configuration. Do not connect the stated 433 MHz radio until its exact model, UART electrical levels, baud/configuration, and antenna/power requirements are confirmed.

For RC, verify each mapped channel at neutral and across its usable range with the vehicle disarmed, then switch to receiver loss and recovery. Confirm invalid/stale input is rejected and recovery does not arm the vehicle or clear a latched critical failsafe without the defined reset conditions.

For telemetry, verify framing, source authorization, message age, bounded parsing, and communication-loss detection with known test traffic. Confirm telemetry cannot block control execution or override a critical failsafe.

**Pass evidence:** channel mapping table, raw/decoded captures, link-loss/recovery timestamps, health/failsafe decisions, and telemetry parser counters. Mapping and thresholds must be derived from the verified receiver configuration.

### E. Integrated sensor, estimator, health, logging, and failsafe checks

Only run this stage after the individual inputs have passed and their platform bindings exist. Keep the vehicle disarmed and actuator power disconnected. Verify sensor timestamps flow into the estimator, outputs remain finite, health reaches the expected state, and records include useful timestamps/status. Inject each supported fault at a controlled software boundary and check the decision and recovery behavior. Do not claim end-to-end failsafe execution while only a policy decision is being observed.

At minimum capture GNSS loss/invalid data, IMU timeout/invalid timestamp, estimator input corruption, RC loss, telemetry loss, battery warning/critical indication, and scheduler overrun. For each, record the triggering input, time to detection, health transition, selected failsafe response, and reset/recovery behavior.

### F. Actuator/ESC bench check — propellers removed

This is a separate powered stage. Proceed only after the output protocol, signal electrical characteristics, motor mapping, ESC power path, minimum safe command, maximum permitted bench command, arm/disarm behavior, and independent emergency disconnect are verified and reviewed. Keep propellers removed throughout.

Verify, at the verified safe command first:

- ESC initialization and no output while disarmed or during boot/failure;
- one verified output path and correct motor mapping;
- direction and signal range using a safe, documented method;
- minimum/maximum bounds only within verified configuration and equipment limits;
- explicit arm and disarm, receiver/telemetry failsafe, and emergency disconnect;
- actuator outputs go safe after command loss, control failure, or emergency stop.

Do not command maximum output unless a reviewed procedure and suitable restraint/test area make that test necessary. If mapping, direction, signal range, or safe limits are unknown, leave this stage blocked. Do not use a powered motor to infer wiring or configuration.

## Exit and flight-gate relationship

Close every case with an evidence link, reviewer, and disposition. Any failure requires correction and rerun of affected dependent cases. A blocked sensor/actuator binding remains a project blocker; it is not a passed test.

Passing bench checks only establishes the specific recorded bench observations. Continue through the master brief's separate staged gates—sensor validation, estimator validation, actuator validation, controlled stabilization, STABILIZE, ALT_HOLD, POS_HOLD, RTL, waypoint mission, and full mission—with logs and review at each gate. This plan does not authorize flight and does not establish flight readiness.
