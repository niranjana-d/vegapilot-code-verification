# EKF attitude telemetry binding

`vp_ekf_attitude_telemetry_binding_map()` maps the EKF body-FRD-to-local-NED quaternion into roll, pitch, and yaw, and derives body angular rates by subtracting the estimator's gyro-bias estimate from the matching IMU sample. It requires the estimator-health binding's `estimator_valid` and `attitude_valid` readiness results, a healthy EKF output, and a valid gyro sample with the same acquisition timestamp as that estimator epoch. The caller supplies MAVLink `time_boot_ms` explicitly because the generic sample clock promises monotonic time, not a particular boot-time origin.

The mapper validates quaternion normalization and finite rates, then updates only the attitude fields transactionally. The caller still owns freshness policy and must apply the telemetry age gate before publication. This binding does not produce global position, estimate rates from the quaternion, or replace estimator-health policy.

Regression source is registered for yaw conversion, gyro-bias-corrected angular rates, timestamp mapping, and mismatched-epoch rejection. It has not been built or run in this environment.
