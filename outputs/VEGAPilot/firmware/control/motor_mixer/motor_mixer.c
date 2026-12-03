#include "motor_mixer.h"

#include "../../math/math_utils.h"

static bool finite_vec3(const vp_vec3f_t value)
{
    return vp_math_f32_is_finite(value.x) &&
           vp_math_f32_is_finite(value.y) &&
           vp_math_f32_is_finite(value.z);
}

static float contribution(const vp_vec3f_t value, const uint32_t axis)
{
    if (axis == 0U) return value.x;
    if (axis == 1U) return value.y;
    return value.z;
}

vp_result_t vp_motor_mixer_initialize(
    const vp_motor_mixer_config_t *config,
    vp_motor_mixer_t *out_mixer)
{
    bool index_seen[VP_MOTOR_COUNT] = {false};
    bool axis_has_contribution[3] = {false};
    uint32_t motor;
    uint32_t axis;

    if (config == 0 || out_mixer == 0 ||
        !vp_math_f32_is_finite(config->minimum_demand) ||
        !vp_math_f32_is_finite(config->maximum_demand) ||
        config->minimum_demand < 0.0f || config->maximum_demand > 1.0f ||
        config->minimum_demand >= config->maximum_demand) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    for (motor = 0U; motor < VP_MOTOR_COUNT; motor++) {
        const vp_motor_mixer_motor_config_t *entry = &config->motor[motor];
        if (entry->actuator_index >= VP_MOTOR_COUNT ||
            index_seen[entry->actuator_index] ||
            !finite_vec3(entry->position_body_m) ||
            !finite_vec3(entry->control_contribution) ||
            (entry->rotation != VP_MOTOR_ROTATION_CW &&
             entry->rotation != VP_MOTOR_ROTATION_CCW)) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
        index_seen[entry->actuator_index] = true;
        for (axis = 0U; axis < 3U; axis++) {
            if (contribution(entry->control_contribution, axis) != 0.0f) {
                axis_has_contribution[axis] = true;
            }
        }
    }
    for (axis = 0U; axis < 3U; axis++) {
        if (!axis_has_contribution[axis]) return VP_RESULT_INVALID_ARGUMENT;
    }
    out_mixer->config = *config;
    return VP_RESULT_OK;
}

vp_result_t vp_motor_mixer_step(
    const vp_motor_mixer_t *mixer,
    const float collective_thrust,
    const vp_vec3f_t control_effort,
    const bool armed,
    vp_motor_mixer_output_t *out_output)
{
    vp_motor_mixer_output_t output = {0};
    float differential[VP_MOTOR_COUNT] = {0};
    float minimum_differential = 0.0f;
    float maximum_differential = 0.0f;
    float centered_minimum;
    float centered_maximum;
    float common_mode;
    float allowed_collective_minimum;
    float allowed_collective_maximum;
    float collective;
    float collective_scale;
    uint32_t motor;

    if (mixer == 0 || out_output == 0 ||
        !vp_math_f32_is_finite(collective_thrust) ||
        !finite_vec3(control_effort)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!armed) {
        *out_output = output;
        return VP_RESULT_OK;
    }

    for (motor = 0U; motor < VP_MOTOR_COUNT; motor++) {
        const vp_vec3f_t factors = mixer->config.motor[motor].control_contribution;
        differential[motor] = factors.x * control_effort.x +
                              factors.y * control_effort.y +
                              factors.z * control_effort.z;
        if (!vp_math_f32_is_finite(differential[motor])) {
            return VP_RESULT_DATA_INVALID;
        }
        if (motor == 0U || differential[motor] < minimum_differential) {
            minimum_differential = differential[motor];
        }
        if (motor == 0U || differential[motor] > maximum_differential) {
            maximum_differential = differential[motor];
        }
    }
    {
        const float differential_span = maximum_differential -
                                        minimum_differential;
        const float available_span = mixer->config.maximum_demand -
                                     mixer->config.minimum_demand;
        if (!vp_math_f32_is_finite(differential_span)) {
            return VP_RESULT_DATA_INVALID;
        }
        collective_scale = differential_span > available_span
                               ? available_span / differential_span
                               : 1.0f;
    }
    output.control_authority_scale = collective_scale;
    output.control_authority_limited = collective_scale < 1.0f;
    centered_minimum = (minimum_differential - maximum_differential) *
                       0.5f * collective_scale;
    centered_maximum = (maximum_differential - minimum_differential) *
                       0.5f * collective_scale;
    common_mode = minimum_differential +
                  0.5f * (maximum_differential - minimum_differential);
    allowed_collective_minimum = mixer->config.minimum_demand -
                                 centered_minimum;
    allowed_collective_maximum = mixer->config.maximum_demand -
                                 centered_maximum;
    collective = collective_thrust;
    if (collective < allowed_collective_minimum) {
        collective = allowed_collective_minimum;
    } else if (collective > allowed_collective_maximum) {
        collective = allowed_collective_maximum;
    }
    output.collective_limited = collective != collective_thrust;
    output.achieved_collective_thrust = collective;
    output.achieved_control_effort = vp_vec3f_scale(control_effort,
                                                    collective_scale);
    output.actuator_command.enabled = true;

    for (motor = 0U; motor < VP_MOTOR_COUNT; motor++) {
        const vp_motor_mixer_motor_config_t *entry = &mixer->config.motor[motor];
        const float centered_differential =
            (differential[motor] - common_mode) * collective_scale;
        float demand = collective + centered_differential;
        if (!vp_math_f32_is_finite(demand)) return VP_RESULT_DATA_INVALID;
        if (demand < mixer->config.minimum_demand) {
            demand = mixer->config.minimum_demand;
        } else if (demand > mixer->config.maximum_demand) {
            demand = mixer->config.maximum_demand;
        }
        output.actuator_command.motor_demand[entry->actuator_index] = demand;
        if (demand == mixer->config.minimum_demand ||
            demand == mixer->config.maximum_demand) {
            output.saturated_motor_mask |= 1U << entry->actuator_index;
        }
    }
    *out_output = output;
    return VP_RESULT_OK;
}
