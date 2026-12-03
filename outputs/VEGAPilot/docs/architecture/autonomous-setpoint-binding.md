# Autonomous setpoint binding

Phase 125 composes existing mode-specific controller outputs into the NED acceleration input consumed by `autonomous_control_binding`:

- ALT_HOLD combines the caller-provided North/East acceleration components with the altitude controller's positive-up vertical acceleration, negated into NED Down; the supplied horizontal vector's Down component is ignored.
- POS_HOLD and AUTO_MISSION pass through their valid NED acceleration setpoints.
- RTL converts its valid NED velocity target to acceleration through a caller-configured bounded velocity controller.
- LAND, including the LAND phase of the RTL-to-landing runtime, converts the controller binding's horizontal NED velocity setpoint through that velocity controller and uses the altitude cascade's positive-up acceleration with its sign reversed into NED Down.

Phase 127 initializes the bounded RTL/LAND velocity controller enabled and exposes `vp_autonomous_setpoint_binding_apply_tracking_feedback()`. After the actuator owner accepts a command, the runtime feeds achieved NED acceleration back into the active source controller: altitude cascade for ALT_HOLD/LAND, position/mission velocity controller for POS_HOLD/AUTO_MISSION, and the local return velocity controller for RTL/LAND. The input carries mutable pointers to the source controller states advanced for the current setpoint; feedback changes are staged and committed only on success. Landing's horizontal loop excludes its independent vertical axis.

Yaw, attitude/rate samples, mode readiness, measured velocity, and `dt` remain caller supplied. The binding does not infer yaw policy, estimator validity, sensor freshness, or vehicle limits. Flight-mode or safety-state transitions reset its RTL/LAND velocity-controller history, including disarm; unavailable or rejected source inputs also reset this history to avoid carrying stale integration into a later valid target. Disarmed calls return a mode-tagged input with no acceleration setpoint so the downstream autonomous binding can emit its disabled safe command. STABILIZE is handled by the separate stabilized-control path.

The component and `test_autonomous_setpoint_binding` are registered. Regression source covers sign conventions and setpoint routing for ALT_HOLD, POS_HOLD, AUTO_MISSION, RTL and LAND, feedback routing to the ALT_HOLD, POS_HOLD, RTL and LAND controller state, invalid source rejection, controller reset on disarm, and disarmed behavior. The test is not compiled or run because the current environment lacks a C compiler and ESP-IDF tools. Application scheduling and hardware integration remain open.
