#ifndef VEGAPILOT_MANUAL_CONTROL_H
#define VEGAPILOT_MANUAL_CONTROL_H

#include "../../health/receiver_health.h"

typedef struct {
    uint64_t maximum_sample_age_us;
    float maximum_roll_rad;
    float maximum_pitch_rad;
    float maximum_yaw_rate_rad_s;
    float minimum_throttle;
    float maximum_throttle;
    float stick_deadband;
    float stick_expo;
    float roll_sign;
    float pitch_sign;
    float yaw_sign;
} vp_manual_control_config_t;

typedef struct {
    float roll_rad;
    float pitch_rad;
    float yaw_rate_rad_s;
    float throttle_normalized;
    uint64_t sample_time_us;
    bool valid;
} vp_manual_control_setpoint_t;

vp_result_t vp_manual_control_validate_config(
    const vp_manual_control_config_t *config);

/* Maps a matching fresh/healthy receiver sample to bounded portable commands. */
vp_result_t vp_manual_control_map(
    const vp_manual_control_config_t *config,
    const vp_receiver_sample_t *sample,
    const vp_receiver_health_snapshot_t *health,
    uint64_t now_us,
    vp_manual_control_setpoint_t *out_setpoint);

#endif /* VEGAPILOT_MANUAL_CONTROL_H */
