#ifndef VEGAPILOT_SYSTEM_ALTITUDE_MODE_RUNTIME_H
#define VEGAPILOT_SYSTEM_ALTITUDE_MODE_RUNTIME_H

#include "../control/altitude_hold/altitude_hold.h"
#include "../control/altitude_setpoint/altitude_setpoint.h"
#include "../flight_modes/flight_modes.h"
#include "../health/receiver_health.h"

typedef struct {
    float minimum;
    float neutral;
    float maximum;
    bool inverted;
} vp_altitude_throttle_calibration_t;

/* Portable binding of ALT_HOLD mode policy to its reference/controller. */
typedef struct {
    vp_altitude_controller_config_t controller;
    vp_altitude_setpoint_config_t setpoint;
    vp_altitude_throttle_calibration_t throttle;
} vp_altitude_mode_runtime_config_t;

typedef struct {
    vp_flight_modes_t modes;
    vp_altitude_hold_t altitude_hold;
    vp_altitude_setpoint_t altitude_setpoint;
    vp_altitude_throttle_calibration_t throttle_calibration;
} vp_altitude_mode_runtime_t;

vp_result_t vp_altitude_mode_runtime_initialize(
    const vp_altitude_mode_runtime_config_t *config,
    vp_altitude_mode_runtime_t *out_runtime);

/* Selects a mode and consumes ALT_HOLD entry/exit events transactionally. */
vp_result_t vp_altitude_mode_runtime_select(
    vp_altitude_mode_runtime_t *runtime,
    vp_flight_mode_t requested_mode,
    const vp_flight_readiness_t *readiness,
    float current_altitude_m,
    vp_flight_mode_transition_t *out_transition);

/* ALT_HOLD is recaptured at arming to avoid a stale pre-arm reference. */
vp_result_t vp_altitude_mode_runtime_arm(
    vp_altitude_mode_runtime_t *runtime,
    const vp_flight_readiness_t *readiness,
    float current_altitude_m,
    uint32_t *out_failure_reasons);

vp_result_t vp_altitude_mode_runtime_disarm(
    vp_altitude_mode_runtime_t *runtime);

vp_result_t vp_altitude_mode_runtime_set_target(
    vp_altitude_mode_runtime_t *runtime,
    float target_altitude_m);

/* Accepts a calibrated normalized command; positive means climb. */
vp_result_t vp_altitude_mode_runtime_update_vertical_command(
    vp_altitude_mode_runtime_t *runtime,
    float normalized_vertical_command,
    float dt_s);

/* Uses only a fresh, healthy driver-mapped throttle field. */
vp_result_t vp_altitude_mode_runtime_update_receiver(
    vp_altitude_mode_runtime_t *runtime,
    const vp_receiver_sample_t *sample,
    const vp_receiver_health_snapshot_t *receiver_health,
    float dt_s);

vp_result_t vp_altitude_mode_runtime_step(
    vp_altitude_mode_runtime_t *runtime,
    float measured_altitude_m,
    float measured_vertical_velocity_m_s,
    bool altitude_valid,
    bool vertical_state_valid,
    float dt_s,
    vp_altitude_controller_output_t *out_output);

vp_result_t vp_altitude_mode_runtime_apply_tracking_feedback(
    vp_altitude_mode_runtime_t *runtime,
    float achieved_vertical_velocity_m_s,
    float achieved_vertical_acceleration_m_s2,
    float dt_s);

#endif /* VEGAPILOT_SYSTEM_ALTITUDE_MODE_RUNTIME_H */
