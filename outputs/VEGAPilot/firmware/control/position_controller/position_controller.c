#include "position_controller.h"

#include "../../math/math_utils.h"

static bool finite_vec3(const vp_vec3f_t value)
{
    return vp_math_f32_is_finite(value.x) &&
           vp_math_f32_is_finite(value.y) &&
           vp_math_f32_is_finite(value.z);
}

static float component(const vp_vec3f_t value, const uint32_t axis)
{
    if (axis == VP_POSITION_AXIS_NORTH) return value.x;
    if (axis == VP_POSITION_AXIS_EAST) return value.y;
    return value.z;
}

static void set_component(vp_vec3f_t *value, const uint32_t axis, float x)
{
    if (axis == VP_POSITION_AXIS_NORTH) value->x = x;
    else if (axis == VP_POSITION_AXIS_EAST) value->y = x;
    else value->z = x;
}

static vp_result_t limit_magnitude(const vp_vec3f_t value,
                                   const float maximum,
                                   vp_vec3f_t *out_value,
                                   bool *out_limited)
{
    float magnitude = 0.0f;
    if (out_value == 0 || out_limited == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (vp_vec3f_norm(value, &magnitude) != VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    *out_limited = magnitude > maximum;
    *out_value = *out_limited
                     ? vp_vec3f_scale(value, maximum / magnitude)
                     : value;
    return VP_RESULT_OK;
}

vp_result_t vp_position_controller_initialize(
    const vp_position_controller_config_t *config,
    vp_position_controller_t *out_controller)
{
    vp_position_controller_t candidate = {0};
    uint32_t axis;
    if (config == 0 || out_controller == 0 ||
        !vp_math_f32_is_finite(config->maximum_velocity_m_s) ||
        config->maximum_velocity_m_s <= 0.0f ||
        !vp_math_f32_is_finite(config->maximum_acceleration_m_s2) ||
        config->maximum_acceleration_m_s2 <= 0.0f) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    candidate.maximum_velocity_m_s = config->maximum_velocity_m_s;
    candidate.maximum_acceleration_m_s2 = config->maximum_acceleration_m_s2;
    for (axis = 0U; axis < VP_POSITION_AXIS_COUNT; axis++) {
        vp_pid_config_t axis_config = config->axis[axis];
        axis_config.output_minimum = -config->maximum_velocity_m_s;
        axis_config.output_maximum = config->maximum_velocity_m_s;
        {
            const vp_result_t result = vp_pid_initialize(
                &axis_config, &candidate.axis[axis]);
            if (result != VP_RESULT_OK) return result;
        }
    }
    *out_controller = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_position_controller_reset(vp_position_controller_t *controller)
{
    uint32_t axis;
    if (controller == 0) return VP_RESULT_INVALID_ARGUMENT;
    for (axis = 0U; axis < VP_POSITION_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_reset(&controller->axis[axis]);
        if (result != VP_RESULT_OK) return result;
    }
    controller->previous_velocity_setpoint_ned_m_s = (vp_vec3f_t){0};
    return VP_RESULT_OK;
}

vp_result_t vp_position_controller_set_enabled(
    vp_position_controller_t *controller,
    const bool enabled)
{
    uint32_t axis;
    if (controller == 0) return VP_RESULT_INVALID_ARGUMENT;
    for (axis = 0U; axis < VP_POSITION_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_set_enabled(&controller->axis[axis],
                                                      enabled);
        if (result != VP_RESULT_OK) return result;
    }
    if (!enabled) {
        controller->previous_velocity_setpoint_ned_m_s = (vp_vec3f_t){0};
    }
    return VP_RESULT_OK;
}

vp_result_t vp_position_controller_set_hold(
    vp_position_controller_t *controller,
    const bool hold)
{
    uint32_t axis;
    if (controller == 0) return VP_RESULT_INVALID_ARGUMENT;
    for (axis = 0U; axis < VP_POSITION_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_set_hold(&controller->axis[axis],
                                                   hold);
        if (result != VP_RESULT_OK) return result;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_position_controller_step(
    vp_position_controller_t *controller,
    const vp_vec3f_t desired_position_ned_m,
    const vp_vec3f_t measured_position_ned_m,
    const float dt_s,
    vp_position_controller_output_t *out_output)
{
    vp_position_controller_t candidate;
    vp_position_controller_output_t output = {0};
    vp_vec3f_t requested_velocity = {0};
    vp_vec3f_t bounded_velocity;
    vp_vec3f_t velocity_delta;
    vp_vec3f_t bounded_delta;
    float maximum_velocity_delta = 0.0f;
    uint32_t axis;

    if (controller == 0 || out_output == 0 ||
        !finite_vec3(desired_position_ned_m) ||
        !finite_vec3(measured_position_ned_m) ||
        !vp_math_f32_is_finite(dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    maximum_velocity_delta = controller->maximum_acceleration_m_s2 * dt_s;
    if (!vp_math_f32_is_finite(maximum_velocity_delta)) {
        return VP_RESULT_DATA_INVALID;
    }
    candidate = *controller;
    for (axis = 0U; axis < VP_POSITION_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_step(
            &candidate.axis[axis], component(desired_position_ned_m, axis),
            component(measured_position_ned_m, axis), dt_s,
            &output.axis_output[axis]);
        if (result != VP_RESULT_OK) {
            if (result == VP_RESULT_NOT_READY) {
                *out_output = (vp_position_controller_output_t){0};
            }
            return result;
        }
        set_component(&requested_velocity, axis,
                      output.axis_output[axis].output);
    }
    if (limit_magnitude(requested_velocity, controller->maximum_velocity_m_s,
                        &bounded_velocity,
                        &output.velocity_magnitude_limited) != VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    velocity_delta = vp_vec3f_subtract(
        bounded_velocity, candidate.previous_velocity_setpoint_ned_m_s);
    if (limit_magnitude(velocity_delta,
                        maximum_velocity_delta,
                        &bounded_delta,
                        &output.acceleration_slew_limited) != VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    output.velocity_setpoint_ned_m_s = vp_vec3f_add(
        candidate.previous_velocity_setpoint_ned_m_s, bounded_delta);
    for (axis = 0U; axis < VP_POSITION_AXIS_COUNT; axis++) {
        const float limited = component(output.velocity_setpoint_ned_m_s, axis);
        if (limited != output.axis_output[axis].output) {
            output.velocity_limited_axes |= 1U << axis;
        }
        if (!output.axis_output[axis].held) {
            const vp_result_t result = vp_pid_apply_tracking_feedback(
                &candidate.axis[axis], limited, dt_s);
            if (result != VP_RESULT_OK) return result;
            output.axis_output[axis].downstream_limited =
                candidate.axis[axis].downstream_limited;
        }
    }
    candidate.previous_velocity_setpoint_ned_m_s =
        output.velocity_setpoint_ned_m_s;
    *controller = candidate;
    *out_output = output;
    return VP_RESULT_OK;
}
