#ifndef VEGAPILOT_SYSTEM_EKF_DIAGNOSTICS_LOGGING_BINDING_H
#define VEGAPILOT_SYSTEM_EKF_DIAGNOSTICS_LOGGING_BINDING_H

#include "../estimation/state_estimator/ekf.h"
#include "../logging/logging.h"

#define VP_EKF_LOG_EVENT_REJECTION_COUNT 0x6501U

typedef enum {
    VP_EKF_LOG_REJECTION_IMU = 0,
    VP_EKF_LOG_REJECTION_GNSS_POSITION,
    VP_EKF_LOG_REJECTION_GNSS_VELOCITY,
    VP_EKF_LOG_REJECTION_BAROMETER,
    VP_EKF_LOG_REJECTION_STATIONARY_VELOCITY,
    VP_EKF_LOG_REJECTION_COMPASS_YAW,
    VP_EKF_LOG_REJECTION_SOURCE_COUNT
} vp_ekf_log_rejection_source_t;

typedef struct {
    uint32_t reported_count[VP_EKF_LOG_REJECTION_SOURCE_COUNT];
    bool initialized;
    bool has_baseline;
} vp_ekf_diagnostics_logging_binding_t;

vp_result_t vp_ekf_diagnostics_logging_binding_init(
    vp_ekf_diagnostics_logging_binding_t *binding);

/* Emit one compact event for each changed source counter. First call baselines. */
vp_result_t vp_ekf_diagnostics_logging_binding_observe(
    vp_ekf_diagnostics_logging_binding_t *binding,
    const vp_ekf_output_t *estimator,
    vp_logging_t *logging);

#endif /* VEGAPILOT_SYSTEM_EKF_DIAGNOSTICS_LOGGING_BINDING_H */
