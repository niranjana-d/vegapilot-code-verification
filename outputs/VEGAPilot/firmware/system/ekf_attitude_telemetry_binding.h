#ifndef VEGAPILOT_SYSTEM_EKF_ATTITUDE_TELEMETRY_BINDING_H
#define VEGAPILOT_SYSTEM_EKF_ATTITUDE_TELEMETRY_BINDING_H

#include "../communication/mavlink/mavlink_standard_telemetry.h"
#include "../estimation/state_estimator/ekf.h"
#include "../flight_modes/flight_modes.h"

/* Maps one EKF epoch and its matching gyro sample to MAVLink ATTITUDE fields. */
vp_result_t vp_ekf_attitude_telemetry_binding_map(
    const vp_ekf_output_t *estimator,
    const vp_imu_sample_t *imu_sample,
    const vp_flight_readiness_t *readiness,
    uint32_t time_boot_ms,
    vp_mavlink_telemetry_snapshot_t *in_out_snapshot);

#endif
