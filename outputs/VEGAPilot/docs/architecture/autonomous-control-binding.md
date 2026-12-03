# Autonomous control binding

`vp_autonomous_control_binding` composes an already validated NED acceleration/yaw setpoint with the acceleration-to-attitude/thrust mapper, attitude controller, body-rate controller and configured motor mixer. Armed ALT_HOLD, POS_HOLD, AUTO_MISSION, RTL and LAND requests can produce normalized motor demands through the same downstream control chain. STABILIZE remains on the manual-control binding.

The update is transactional across attitude and rate controller state. Disarmed input resets controller history and returns a disabled safe mixer command. Missing readiness or invalid timing does not produce a valid motor command. After mixing, the binding feeds achieved mixer control effort to the rate loops and maps achieved collective back to thrust acceleration for outer-loop tracking.

The caller supplies and validates estimator samples, combined lateral/vertical acceleration, yaw, mode readiness, controller gains, motor geometry and measured thrust calibration. The binding does not write hardware outputs or replace failsafe and actuator ownership.
