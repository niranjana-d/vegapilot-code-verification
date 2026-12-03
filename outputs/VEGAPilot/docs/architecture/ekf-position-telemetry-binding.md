# EKF global-position telemetry binding

`vp_ekf_position_telemetry_binding_map()` maps healthy EKF local-NED position and velocity into MAVLink GLOBAL_POSITION_INT. It requires caller-provided estimator, navigation, altitude, and vertical-state readiness plus a captured MSL home datum. The navigation module converts the bounded NED position to WGS-84 latitude/longitude; altitude is emitted as MSL and home-relative millimetres. NED velocity is converted to cm/s with range checks.

Heading uses EKF yaw only when attitude readiness is true; otherwise the MAVLink unknown-heading sentinel is emitted while valid position/velocity remain available. The caller supplies `time_boot_ms` and must apply snapshot freshness before publication. Rejected data clears estimated-position validity and does not publish stale state.

Regression source covers coordinate and altitude mapping, NED velocity, heading, and readiness rejection. It is registered but has not been built or run in this environment.
