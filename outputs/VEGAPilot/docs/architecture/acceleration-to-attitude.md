# Acceleration to attitude and thrust binding

`vp_acceleration_to_attitude_binding` converts a NED acceleration request and yaw target into a body-FRD-to-NED attitude, then asks the caller's thrust calibration to map the required thrust acceleration to normalized collective demand. Horizontal acceleration is limited to the configured maximum tilt. A vertical request that leaves less than the configured minimum upward thrust acceleration is rejected.

The binding uses two bounded, deterministic calibration callbacks: one maps required thrust acceleration to normalized collective demand, and one maps an actual collective value back to thrust acceleration. After the motor mixer runs, call `vp_acceleration_to_attitude_binding_apply_mixer_feedback` with its achieved collective value to recompute achieved NED acceleration for controller tracking. It does not assume vehicle mass, propeller performance, motor order, ESC command mapping, or a throttle curve.

This is a portable conversion stage for the control hierarchy. It does not itself run the attitude/rate controllers, combine vertical altitude control, mix motors, write actuators, or choose vehicle limits. The application must configure validated gravity/tilt limits and a measured thrust model before use.
