# Altitude-hold coordinator scope

`firmware/control/altitude_hold` consumes an application-provided ALT_HOLD entry event by capturing the current validated positive-up altitude, resets and enables the vertical cascade, and retains the reference while the mode is active. A caller may update the absolute target through `vp_altitude_hold_set_target`; that target must use the same altitude reference as the estimator. On mode exit, the caller clears the target and disables/resets the cascade.

Every capture and control step requires altitude and vertical-state validity from the caller. A rejected capture does not replace the prior target or change controller state. A step without a captured target or with unhealthy state returns `VP_RESULT_NOT_READY` with zero setpoints. The module emits bounded vertical-acceleration setpoints only.

This module does not read sensors, consume receiver channels, map stick input to altitude targets, estimate altitude, convert acceleration to thrust, select modes, or write actuators. The application must call capture/exit in response to validated mode transitions and must connect downstream achieved velocity/acceleration for tracking feedback. It remains an unintegrated portable coordinator; it does not establish ALT_HOLD readiness or flight capability.
