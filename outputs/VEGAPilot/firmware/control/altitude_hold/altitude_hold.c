#include "altitude_hold.h"

#include "../../math/math_utils.h"

vp_result_t vp_altitude_hold_initialize(
    const vp_altitude_controller_config_t *config,
    vp_altitude_hold_t *out_hold)
{
    vp_altitude_hold_t candidate = {0};
    vp_result_t result;

    if (config == 0 || out_hold == 0) return VP_RESULT_INVALID_ARGUMENT;
    result = vp_altitude_controller_initialize(config, &candidate.controller);
    if (result != VP_RESULT_OK) return result;
    *out_hold = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_hold_capture(
    vp_altitude_hold_t *hold,
    const float current_altitude_m,
    const bool altitude_valid,
    const bool vertical_state_valid)
{
    vp_altitude_hold_t candidate;
    vp_result_t result;

    if (hold == 0 || !vp_math_f32_is_finite(current_altitude_m))
        return VP_RESULT_INVALID_ARGUMENT;
    if (!altitude_valid || !vertical_state_valid) return VP_RESULT_NOT_READY;

    candidate = *hold;
    result = vp_altitude_controller_reset(&candidate.controller);
    if (result != VP_RESULT_OK) return result;
    result = vp_altitude_controller_set_enabled(&candidate.controller, true);
    if (result != VP_RESULT_OK) return result;
    candidate.hold_altitude_m = current_altitude_m;
    candidate.reference_valid = true;
    *hold = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_hold_set_target(
    vp_altitude_hold_t *hold,
    const float target_altitude_m)
{
    if (hold == 0 || !vp_math_f32_is_finite(target_altitude_m))
        return VP_RESULT_INVALID_ARGUMENT;
    if (!hold->reference_valid) return VP_RESULT_NOT_READY;
    hold->hold_altitude_m = target_altitude_m;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_hold_exit(vp_altitude_hold_t *hold)
{
    vp_altitude_hold_t candidate;
    vp_result_t result;

    if (hold == 0) return VP_RESULT_INVALID_ARGUMENT;
    candidate = *hold;
    result = vp_altitude_controller_set_enabled(&candidate.controller, false);
    if (result != VP_RESULT_OK) return result;
    result = vp_altitude_controller_reset(&candidate.controller);
    if (result != VP_RESULT_OK) return result;
    candidate.hold_altitude_m = 0.0f;
    candidate.reference_valid = false;
    *hold = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_hold_step(
    vp_altitude_hold_t *hold,
    const float measured_altitude_m,
    const float measured_vertical_velocity_m_s,
    const bool altitude_valid,
    const bool vertical_state_valid,
    const float dt_s,
    vp_altitude_controller_output_t *out_output)
{
    vp_altitude_controller_output_t output = {0};
    vp_result_t result;

    if (hold == 0 || out_output == 0 ||
        !vp_math_f32_is_finite(measured_altitude_m) ||
        !vp_math_f32_is_finite(measured_vertical_velocity_m_s) ||
        !vp_math_f32_is_finite(dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!hold->reference_valid) {
        *out_output = output;
        return VP_RESULT_NOT_READY;
    }
    result = vp_altitude_controller_step(
        &hold->controller, hold->hold_altitude_m, measured_altitude_m,
        measured_vertical_velocity_m_s, altitude_valid, vertical_state_valid,
        dt_s, &output);
    if (result == VP_RESULT_OK || result == VP_RESULT_NOT_READY)
        *out_output = output;
    return result;
}

vp_result_t vp_altitude_hold_apply_tracking_feedback(
    vp_altitude_hold_t *hold,
    const float achieved_vertical_velocity_m_s,
    const float achieved_vertical_acceleration_m_s2,
    const float dt_s)
{
    if (hold == 0) return VP_RESULT_INVALID_ARGUMENT;
    if (!hold->reference_valid) return VP_RESULT_NOT_READY;
    return vp_altitude_controller_apply_tracking_feedback(
        &hold->controller, achieved_vertical_velocity_m_s,
        achieved_vertical_acceleration_m_s2, dt_s);
}
