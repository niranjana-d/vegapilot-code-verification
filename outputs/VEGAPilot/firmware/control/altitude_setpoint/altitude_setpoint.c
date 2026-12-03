#include "altitude_setpoint.h"

#include "../../math/math_utils.h"

static bool config_valid(const vp_altitude_setpoint_config_t *config)
{
    return config != 0 &&
           vp_math_f32_is_finite(config->maximum_climb_rate_m_s) &&
           config->maximum_climb_rate_m_s > 0.0f &&
           vp_math_f32_is_finite(config->command_deadband) &&
           config->command_deadband >= 0.0f &&
           config->command_deadband < 1.0f &&
           vp_math_f32_is_finite(config->minimum_altitude_m) &&
           vp_math_f32_is_finite(config->maximum_altitude_m) &&
           config->minimum_altitude_m < config->maximum_altitude_m &&
           vp_math_f32_is_finite(config->maximum_update_dt_s) &&
           config->maximum_update_dt_s > 0.0f;
}

static bool altitude_in_range(const vp_altitude_setpoint_t *setpoint,
                              const float altitude_m)
{
    return altitude_m >= setpoint->config.minimum_altitude_m &&
           altitude_m <= setpoint->config.maximum_altitude_m;
}

vp_result_t vp_altitude_setpoint_initialize(
    const vp_altitude_setpoint_config_t *config,
    vp_altitude_setpoint_t *out_setpoint)
{
    vp_altitude_setpoint_t candidate = {0};

    if (out_setpoint == 0 || !config_valid(config))
        return VP_RESULT_INVALID_ARGUMENT;
    candidate.config = *config;
    *out_setpoint = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_setpoint_capture(
    vp_altitude_setpoint_t *setpoint,
    const float current_altitude_m,
    const bool altitude_valid,
    const bool vertical_state_valid)
{
    if (setpoint == 0 || !vp_math_f32_is_finite(current_altitude_m))
        return VP_RESULT_INVALID_ARGUMENT;
    if (!altitude_valid || !vertical_state_valid) return VP_RESULT_NOT_READY;
    if (!altitude_in_range(setpoint, current_altitude_m))
        return VP_RESULT_DATA_INVALID;
    setpoint->desired_altitude_m = current_altitude_m;
    setpoint->initialized = true;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_setpoint_update(
    vp_altitude_setpoint_t *setpoint,
    const float normalized_vertical_command,
    const float dt_s,
    float *out_desired_altitude_m)
{
    float command_magnitude;
    float normalized_magnitude;
    float climb_rate_m_s;
    float next_altitude_m;

    if (setpoint == 0 || out_desired_altitude_m == 0 ||
        !vp_math_f32_is_finite(normalized_vertical_command) ||
        !vp_math_f32_is_finite(dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!setpoint->initialized) {
        *out_desired_altitude_m = 0.0f;
        return VP_RESULT_NOT_READY;
    }
    if (normalized_vertical_command < -1.0f ||
        normalized_vertical_command > 1.0f || dt_s <= 0.0f ||
        dt_s > setpoint->config.maximum_update_dt_s) {
        return VP_RESULT_DATA_INVALID;
    }

    command_magnitude = normalized_vertical_command < 0.0f
                            ? -normalized_vertical_command
                            : normalized_vertical_command;
    if (command_magnitude <= setpoint->config.command_deadband) {
        *out_desired_altitude_m = setpoint->desired_altitude_m;
        return VP_RESULT_OK;
    }

    normalized_magnitude =
        (command_magnitude - setpoint->config.command_deadband) /
        (1.0f - setpoint->config.command_deadband);
    climb_rate_m_s = normalized_magnitude *
                     setpoint->config.maximum_climb_rate_m_s;
    if (normalized_vertical_command < 0.0f) climb_rate_m_s = -climb_rate_m_s;
    next_altitude_m = setpoint->desired_altitude_m + climb_rate_m_s * dt_s;
    if (!vp_math_f32_is_finite(next_altitude_m)) return VP_RESULT_DATA_INVALID;
    if (next_altitude_m < setpoint->config.minimum_altitude_m)
        next_altitude_m = setpoint->config.minimum_altitude_m;
    if (next_altitude_m > setpoint->config.maximum_altitude_m)
        next_altitude_m = setpoint->config.maximum_altitude_m;

    setpoint->desired_altitude_m = next_altitude_m;
    *out_desired_altitude_m = next_altitude_m;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_setpoint_set_absolute(
    vp_altitude_setpoint_t *setpoint,
    const float desired_altitude_m)
{
    if (setpoint == 0 || !vp_math_f32_is_finite(desired_altitude_m))
        return VP_RESULT_INVALID_ARGUMENT;
    if (!setpoint->initialized) return VP_RESULT_NOT_READY;
    if (!altitude_in_range(setpoint, desired_altitude_m))
        return VP_RESULT_DATA_INVALID;
    setpoint->desired_altitude_m = desired_altitude_m;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_setpoint_clear(vp_altitude_setpoint_t *setpoint)
{
    if (setpoint == 0) return VP_RESULT_INVALID_ARGUMENT;
    setpoint->desired_altitude_m = 0.0f;
    setpoint->initialized = false;
    return VP_RESULT_OK;
}
