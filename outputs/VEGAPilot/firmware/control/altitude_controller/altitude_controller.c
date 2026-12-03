#include "altitude_controller.h"

#include "../../math/math_utils.h"

vp_result_t vp_altitude_controller_initialize(
    const vp_altitude_controller_config_t *config,
    vp_altitude_controller_t *out_controller)
{
    vp_altitude_controller_t candidate = {0};
    vp_pid_config_t altitude_config;
    vp_pid_config_t velocity_config;
    vp_result_t result;

    if (config == 0 || out_controller == 0 ||
        !vp_math_f32_is_finite(config->maximum_vertical_velocity_m_s) ||
        config->maximum_vertical_velocity_m_s <= 0.0f ||
        !vp_math_f32_is_finite(config->maximum_vertical_acceleration_m_s2) ||
        config->maximum_vertical_acceleration_m_s2 <= 0.0f) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    altitude_config = config->altitude;
    altitude_config.output_minimum = -config->maximum_vertical_velocity_m_s;
    altitude_config.output_maximum = config->maximum_vertical_velocity_m_s;
    velocity_config = config->vertical_velocity;
    velocity_config.output_minimum =
        -config->maximum_vertical_acceleration_m_s2;
    velocity_config.output_maximum =
        config->maximum_vertical_acceleration_m_s2;

    result = vp_pid_initialize(&altitude_config, &candidate.altitude);
    if (result != VP_RESULT_OK) return result;
    result = vp_pid_initialize(&velocity_config, &candidate.vertical_velocity);
    if (result != VP_RESULT_OK) return result;

    candidate.maximum_vertical_velocity_m_s =
        config->maximum_vertical_velocity_m_s;
    candidate.maximum_vertical_acceleration_m_s2 =
        config->maximum_vertical_acceleration_m_s2;
    *out_controller = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_controller_reset(vp_altitude_controller_t *controller)
{
    vp_altitude_controller_t candidate;
    vp_result_t result;

    if (controller == 0) return VP_RESULT_INVALID_ARGUMENT;
    candidate = *controller;
    result = vp_pid_reset(&candidate.altitude);
    if (result != VP_RESULT_OK) return result;
    result = vp_pid_reset(&candidate.vertical_velocity);
    if (result != VP_RESULT_OK) return result;
    *controller = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_controller_set_enabled(
    vp_altitude_controller_t *controller,
    const bool enabled)
{
    vp_altitude_controller_t candidate;
    vp_result_t result;

    if (controller == 0) return VP_RESULT_INVALID_ARGUMENT;
    candidate = *controller;
    result = vp_pid_set_enabled(&candidate.altitude, enabled);
    if (result != VP_RESULT_OK) return result;
    result = vp_pid_set_enabled(&candidate.vertical_velocity, enabled);
    if (result != VP_RESULT_OK) return result;
    *controller = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_controller_set_hold(
    vp_altitude_controller_t *controller,
    const bool hold)
{
    vp_altitude_controller_t candidate;
    vp_result_t result;

    if (controller == 0) return VP_RESULT_INVALID_ARGUMENT;
    candidate = *controller;
    result = vp_pid_set_hold(&candidate.altitude, hold);
    if (result != VP_RESULT_OK) return result;
    result = vp_pid_set_hold(&candidate.vertical_velocity, hold);
    if (result != VP_RESULT_OK) return result;
    *controller = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_controller_step(
    vp_altitude_controller_t *controller,
    const float desired_altitude_m,
    const float measured_altitude_m,
    const float measured_vertical_velocity_m_s,
    const bool altitude_valid,
    const bool vertical_state_valid,
    const float dt_s,
    vp_altitude_controller_output_t *out_output)
{
    vp_altitude_controller_t candidate;
    vp_altitude_controller_output_t output = {0};
    vp_result_t result;

    if (controller == 0 || out_output == 0 ||
        !vp_math_f32_is_finite(desired_altitude_m) ||
        !vp_math_f32_is_finite(measured_altitude_m) ||
        !vp_math_f32_is_finite(measured_vertical_velocity_m_s) ||
        !vp_math_f32_is_finite(dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!altitude_valid || !vertical_state_valid) {
        *out_output = output;
        return VP_RESULT_NOT_READY;
    }

    candidate = *controller;
    result = vp_pid_step(&candidate.altitude, desired_altitude_m,
                         measured_altitude_m, dt_s, &output.altitude_axis);
    if (result != VP_RESULT_OK) {
        if (result == VP_RESULT_NOT_READY) *out_output = output;
        return result;
    }
    output.vertical_velocity_setpoint_m_s = output.altitude_axis.output;
    output.vertical_velocity_limited = output.altitude_axis.output_limited;

    result = vp_pid_step(&candidate.vertical_velocity,
                         output.vertical_velocity_setpoint_m_s,
                         measured_vertical_velocity_m_s, dt_s,
                         &output.vertical_velocity_axis);
    if (result != VP_RESULT_OK) {
        if (result == VP_RESULT_NOT_READY) {
            *out_output = (vp_altitude_controller_output_t){0};
        }
        return result;
    }
    output.vertical_acceleration_setpoint_m_s2 =
        output.vertical_velocity_axis.output;
    output.vertical_acceleration_limited =
        output.vertical_velocity_axis.output_limited;

    *controller = candidate;
    *out_output = output;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_controller_apply_tracking_feedback(
    vp_altitude_controller_t *controller,
    const float achieved_vertical_velocity_m_s,
    const float achieved_vertical_acceleration_m_s2,
    const float dt_s)
{
    vp_altitude_controller_t candidate;
    vp_result_t result;

    if (controller == 0 ||
        !vp_math_f32_is_finite(achieved_vertical_velocity_m_s) ||
        !vp_math_f32_is_finite(achieved_vertical_acceleration_m_s2) ||
        !vp_math_f32_is_finite(dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    candidate = *controller;
    result = vp_pid_apply_tracking_feedback(
        &candidate.altitude, achieved_vertical_velocity_m_s, dt_s);
    if (result != VP_RESULT_OK) return result;
    result = vp_pid_apply_tracking_feedback(
        &candidate.vertical_velocity, achieved_vertical_acceleration_m_s2,
        dt_s);
    if (result != VP_RESULT_OK) return result;
    *controller = candidate;
    return VP_RESULT_OK;
}
