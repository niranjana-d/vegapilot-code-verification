# Navigation primitives

Phase 17 establishes the portable coordinate and home-position layer used by later mission and return-to-home work. `vp_navigation_init` requires a caller-selected positive local radius. Callers must initialize the state before using other navigation functions.

## Home lifecycle

Home capture accepts caller-validated GNSS and EKF position validity, estimator initialization, and a stationary/safe-to-set-home condition. These booleans are policy inputs; this component does not derive them from raw sensors. It captures a valid MSL or WGS-84 ellipsoid position once. A second capture is rejected until `vp_navigation_clear_home` is called while disarmed. Clearing home while armed is rejected. Invalid home prevents geodetic conversion.

## Coordinates and altitude

Latitude and longitude use WGS-84 degrees. Conversion uses WGS-84 ECEF geometry and rotates the displacement into a local North-East-Down tangent frame at home. The horizontal result is rejected outside the configured local radius. Vertical displacement is calculated separately and explicitly: target MSL is accepted only against MSL home; ellipsoid altitude only against ellipsoid home; a `HOME_RELATIVE` target altitude means metres above home. Unknown, local-NED, or mismatched absolute datums are rejected. No geoid conversion is provided.

Mission storage remains responsible for preserving the original geographic waypoint and altitude-reference fields. This module provides coordinate conversion, range, and clockwise-from-north bearing only. The Phase 41 mission-guidance binding uses this conversion with the position controller to produce a bounded waypoint velocity setpoint. That binding does not add RTL altitude/climb/return/descent, landing confirmation, or disarming. The Phase 16 failsafe guidance-ready flags must not be asserted on the basis of these primitives alone.

## Phase 42: RTL climb, return, and landing handoff

`rtl_guidance` is a one-shot, caller-configured state machine with INACTIVE, CLIMB, RETURN, COMPLETE, and FAULT phases. Start requires a captured home and caller-validated current local-NED position. If the vehicle is below the configured return altitude, CLIMB holds its current north/east position while requesting the configured altitude above home; otherwise it starts RETURN directly. RETURN requests home NED `(0, 0)` at that altitude. Horizontal and vertical tolerances determine arrival. Each active phase has a caller-supplied timeout, and invalid navigation or timeout latches FAULT with `NO_SAFE_GUIDANCE`. At home, it emits `LAND_HANDOFF` only when the caller reports landing guidance ready; otherwise it enters FAULT. The position controller bounds generated velocity setpoints.

This module does not calculate or command descent, detect landing, disarm, write actuators, bind failsafe mode transitions, or validate sensor freshness. It does not justify setting the failsafe `rtl_guidance_ready` flag by itself; configuration, live state inputs, controller tuning, and system integration still require validation. The test source covers climb, return, and handoff but has not been built or run because host build tools are unavailable.

## Phase 43: descent and touchdown confirmation policy

`landing_guidance` accepts caller-supplied ground altitude, home-relative position, current altitude/vertical speed, navigation/estimator validity, and a touchdown detector signal. Start is refused outside the configured home-footprint radius. DESCEND and FLARE reduce a positive-up altitude setpoint at separate configured rates, with a per-step time bound and an overall landing timeout. If the vehicle drifts outside the home radius, the guidance holds its current altitude while targeting the home footprint. Touchdown only completes after the caller's detector remains asserted for the configured confirmation duration and vertical speed is within its configured limit. The resulting `TOUCHDOWN_CONFIRMED` event is evidence for the caller to pass through landing-confirmation/failsafe policy; this module does not disarm.

The horizontal target is home NED `(0, 0)` and the altitude target uses the caller's supplied datum. The caller must provide trustworthy terrain altitude, sensor health, position/altitude controller configuration, and touchdown detection. This module does not infer ground level or touchdown from raw sensors, control actuators, or establish safe-landing readiness on its own. Host test source covers descent, flare, and debounced touchdown, but has not been built or run because host build tools are unavailable.

## Phase 44: touchdown confirmation binding

`system/landing_confirmation_binding` copies the Phase 43 output into the failsafe landing-confirmation fields. Both `TOUCHDOWN_CONFIRMED` and `COMPLETE` must be present; all other output combinations clear both fields, so a stale caller-provided confirmation cannot persist. Call this binding on the current landing output before invoking a safety-cycle entry point. The existing failsafe disarms only in LAND mode, and the actuator-aware safety cycle fulfills safe output before committing the runtime disarm. The binding does not create touchdown evidence, set landing-guidance readiness, or validate hardware inputs. Host test source covers failed/confirmed mapping and the safe-output-to-disarm path; build execution remains unavailable.

## Phase 45: landing target controller binding

`landing_controller_binding` passes active DESCEND, FLARE, and TOUCHDOWN_CONFIRM targets through the bounded position and altitude controllers. It checks caller-supplied navigation, altitude, and vertical-state validity, requires a valid guidance target, routes only horizontal position error to the position setpoint, and forces its down-axis velocity output to zero so the positive-up altitude cascade exclusively controls vertical motion. Position and altitude controller states are committed together only after both updates succeed. A completed touchdown has no target and returns `NOT_READY`; invalid/fault guidance cannot produce controller setpoints.

The caller remains responsible for controller initialization/enabling, consistent altitude datum, trustworthy state estimates, mode selection, and passing the resulting velocity/acceleration requests to downstream verified control. This binding does not map vertical acceleration to thrust or write actuators. Host test source covers the bounded setpoints, zero down-axis output, invalid-target atomicity, and completed-phase rejection; it has not been run because host build tools are unavailable.

## Phase 46: composed landing runtime and confirmation retry

`system/landing_runtime_binding` advances the landing state machine, applies active targets to the position/altitude controllers, and updates failsafe landing-confirmation fields in one runtime call. Controller-not-ready freezes the candidate guidance update and clears confirmation; a guidance or controller fault clears confirmation and does not commit controller state. Touchdown confirmation is now a persistent COMPLETE-state event with no target, allowing the caller's safety cycle to retry safe actuator output and logical disarm if the first attempt fails. The runtime binding does not execute the safety cycle itself or connect it to live application inputs. Host test source covers descent, flare, touchdown, controller setpoints, and persistent confirmation; build execution remains unavailable.

## Phase 47: landing and safety-cycle composition

`vp_safety_cycle_run_with_landing_and_actions` invokes the Phase 46 landing runtime binding, then always runs the existing receiver/failsafe/mission/actuator action path. Its output carries separate landing and safety-cycle statuses; a safety-cycle error takes precedence in the returned status, while a safety-cycle `NOT_READY` also remains visible even if landing guidance succeeded. Landing controller/guidance not-ready and data-invalid results do not skip failsafe evaluation. A persistent COMPLETE touchdown event lets a later call retry safe output after a failed actuator callback. The actuator owner may remain fault-latched after a successful safe retry and still requires its disarmed recovery policy. Battery and MAVLink health bindings remain caller-selected; this entry point does not wire any live sensors or the application main loop. Host test source covers the composed disarm/retry path but has not been run.

## Phase 48: health-bound landing safety cycle

`vp_safety_cycle_run_with_landing_battery_mavlink_and_actions` binds one battery-health snapshot and one received-heartbeat age snapshot, then invokes the landing-aware safety cycle. The same call now applies receiver health, battery readiness/failsafe status, MAVLink communication age, landing guidance/controller outputs, failsafe policy, mission abort, and actuator-safe actions. The snapshots must already come from validated trackers and a monotonic clock; the API does not acquire or validate raw sensor/transport data. The test source checks healthy battery/link mapping and the touchdown safe-output retry path, but has not been built or run.

## Phase 49: RTL-to-LAND runtime handoff

`system/rtl_landing_runtime_binding` advances bounded RTL guidance and, on `LAND_HANDOFF`, starts the configured landing guidance and immediately applies its first target through the horizontal position and altitude controllers. Later calls continue the landing runtime and carry its touchdown confirmation for the caller's failsafe/safety-cycle path. The RTL horizontal acceptance radius must be no greater than the landing footprint radius so the emitted handoff position is accepted by landing start. A failed landing start latches the landing guidance into FAULT and clears its readiness flag; an RTL fault clears RTL readiness. Navigation, current state, ground altitude, readiness, controller setup, and all sensor freshness remain caller supplied. The runtime binding does not call the safety cycle or actuators. Host test source covers RTL handoff, descent targets, and touchdown confirmation; execution remains unavailable.

## Phase 50: health-bound RTL-to-LAND safety cycle

`vp_safety_cycle_run_with_rtl_landing_battery_mavlink_and_actions` composes RTL guidance and its landing handoff with battery and received-heartbeat snapshots, receiver/failsafe policy, mission-abort handling, and actuator-safe actions in one call. It retains separate navigation and safety-cycle status/output so callers can observe a navigation fault alongside safety-action results. The integrated host test source starts RTL at a home-arrival state, verifies automatic descent handoff and health mapping, then checks touchdown safe-output retry and disarm. It has not been built or run; all state and health snapshots remain caller supplied, and this API is not wired to `app_main` or live hardware.

## Integration constraints

The eligibility snapshot and geodetic inputs must come from a validated estimator/GNSS integration. The maximum local radius is a project/vehicle configuration decision and is deliberately not defaulted here. This component does not make the project flight-capable.

Phase 54 adds `system/gnss_ekf_binding` as a consumer of this conversion: it accepts only timestamped 3-D fixes with altitude, uses this module's captured home and explicit datum checks, and submits NED position plus optional NED velocity to the EKF at the exact current IMU epoch. Phase 78 adds delayed fusion for exact retained epochs through transactional replay. Two-dimensional fixes without altitude remain unsupported.

Phase 58 adds `vp_navigation_altitude_to_down()` for a barometer observation without a geodetic horizontal position. It converts same-datum MSL/ellipsoid altitude or explicit home-relative positive-up altitude into positive-down NED relative to home; it refuses unknown, local-NED, or mismatched absolute datums.
