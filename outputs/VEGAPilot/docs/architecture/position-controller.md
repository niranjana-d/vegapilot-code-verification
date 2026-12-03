# Position controller scope

The portable position controller closes three independent NED-axis position loops. It runs one configured scalar PID per north/east/down axis and returns a desired velocity setpoint in m/s. The vector magnitude is limited to the configured maximum velocity.

To avoid abrupt velocity-command changes, the controller limits the change from its previous velocity setpoint to the configured maximum acceleration multiplied by the supplied timestep. This is a command slew bound; it is not a vehicle acceleration estimate. The caller supplies PID gains and time constants plus positive velocity and acceleration limits. PID output tracking is aligned to the final bounded velocity setpoint.

The controller supports enable, hold, and reset. It requires positions in the same local NED frame and the caller must ensure the position reference (including altitude datum) is valid and consistent. It does not transform GNSS coordinates or choose an altitude reference.

This module outputs velocity only. The downstream velocity controller bounds acceleration, but conversion of acceleration into attitude/thrust and application of a verified tilt limit remain unimplemented. Vehicle dynamics, thrust calibration, sensor validity, estimator freshness, runtime scheduling, and hardware behavior are outside this module. This is not evidence of flight readiness.
