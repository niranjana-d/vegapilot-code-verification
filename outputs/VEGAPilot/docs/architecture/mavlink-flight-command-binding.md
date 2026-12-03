# MAVLink flight command binding

`vp_mavlink_flight_command_execute()` is an execute callback for the existing COMMAND_LONG/COMMAND_INT service. It handles only `MAV_CMD_DO_SET_MODE` using a caller-configured custom-mode-ID map and `MAV_CMD_COMPONENT_ARM_DISARM`. Other commands return unsupported. Mode requests pass through the current failsafe action event and altitude-mode runtime readiness guards; custom mode IDs are limited to exact float integers representable by MAVLink command parameters.

Arming uses the existing failsafe-guarded arm path. Disarming requires a caller authorization callback and a successful actuator-owner `force_safe()` before the altitude-mode runtime changes to DISARMED. Force-disarm parameter values are rejected. The caller must keep the supplied readiness/failsafe snapshots current, serialize access with the flight runtime, configure the GCS command router's source authorization, and select an appropriate disarm policy. This callback does not authenticate a link or add unsupported GCS command semantics.

Regression source covers configured mode mapping, failsafe rejection, arm readiness, safe-output-before-disarm, driver failure, disarm authorization, and unknown command/mode handling. It is registered but has not been built or run in this environment.
