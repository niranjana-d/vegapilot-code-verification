#ifndef VEGAPILOT_CONTROL_ALTITUDE_HOLD_H
#define VEGAPILOT_CONTROL_ALTITUDE_HOLD_H

#include "../altitude_controller/altitude_controller.h"

/*
 * Owns the captured altitude reference for ALT_HOLD and runs the portable
 * vertical cascade. The application calls capture when its mode transition
 * reports capture_altitude_on_entry and supplies validated state each step.
 */
typedef struct {
    vp_altitude_controller_t controller;
    float hold_altitude_m;
    bool reference_valid;
} vp_altitude_hold_t;

vp_result_t vp_altitude_hold_initialize(
    const vp_altitude_controller_config_t *config,
    vp_altitude_hold_t *out_hold);

/* A valid capture resets/enables the cascade and captures current altitude. */
vp_result_t vp_altitude_hold_capture(
    vp_altitude_hold_t *hold,
    float current_altitude_m,
    bool altitude_valid,
    bool vertical_state_valid);

/* Set an absolute, same-reference altitude target supplied by the caller. */
vp_result_t vp_altitude_hold_set_target(
    vp_altitude_hold_t *hold,
    float target_altitude_m);

/* Clear the reference and disable/reset the cascade when ALT_HOLD exits. */
vp_result_t vp_altitude_hold_exit(vp_altitude_hold_t *hold);

vp_result_t vp_altitude_hold_step(
    vp_altitude_hold_t *hold,
    float measured_altitude_m,
    float measured_vertical_velocity_m_s,
    bool altitude_valid,
    bool vertical_state_valid,
    float dt_s,
    vp_altitude_controller_output_t *out_output);

vp_result_t vp_altitude_hold_apply_tracking_feedback(
    vp_altitude_hold_t *hold,
    float achieved_vertical_velocity_m_s,
    float achieved_vertical_acceleration_m_s2,
    float dt_s);

#endif /* VEGAPILOT_CONTROL_ALTITUDE_HOLD_H */
