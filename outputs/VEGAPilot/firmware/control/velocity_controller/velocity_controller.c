#include "velocity_controller.h"

#include "../../math/math_utils.h"

static bool finite_vec3(const vp_vec3f_t vector)
{
    return vp_math_f32_is_finite(vector.x) &&
           vp_math_f32_is_finite(vector.y) &&
           vp_math_f32_is_finite(vector.z);
}

static float component(const vp_vec3f_t value, const uint32_t axis)
{
    if (axis == VP_VELOCITY_AXIS_NORTH) return value.x;
    if (axis == VP_VELOCITY_AXIS_EAST) return value.y;
    return value.z;
}

static void set_component(vp_vec3f_t *value, const uint32_t axis, float x)
{
    if (axis == VP_VELOCITY_AXIS_NORTH) value->x = x;
    else if (axis == VP_VELOCITY_AXIS_EAST) value->y = x;
    else value->z = x;
}

static vp_result_t limit_magnitude(vp_vec3f_t value,
                                   const float maximum,
                                   vp_vec3f_t *out_value,
                                   bool *out_limited)
{
    float magnitude = 0.0f;
    if (out_value == 0 || out_limited == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_limited = false;
    if (vp_vec3f_norm(value, &magnitude) != VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    if (magnitude > maximum && magnitude != 0.0f) {
        value = vp_vec3f_scale(value, maximum / magnitude);
        *out_limited = true;
    }
    *out_value = value;
    return VP_RESULT_OK;
}

vp_result_t vp_velocity_controller_initialize(
    const vp_velocity_controller_config_t *config,
    vp_velocity_controller_t *out_controller)
{
    vp_velocity_controller_t candidate;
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
    for (axis = 0U; axis < VP_VELOCITY_AXIS_COUNT; axis++) {
        vp_pid_config_t axis_config = config->axis[axis];
        axis_config.output_minimum = -config->maximum_acceleration_m_s2;
        axis_config.output_maximum = config->maximum_acceleration_m_s2;
        if (vp_pid_initialize(&axis_config, &candidate.axis[axis]) !=
            VP_RESULT_OK) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
    }
    *out_controller = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_velocity_controller_reset(vp_velocity_controller_t *controller)
{
    uint32_t axis;
    if (controller == 0) return VP_RESULT_INVALID_ARGUMENT;
    for (axis = 0U; axis < VP_VELOCITY_AXIS_COUNT; axis++) {
        if (vp_pid_reset(&controller->axis[axis]) != VP_RESULT_OK) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
    }
    return VP_RESULT_OK;
}

vp_result_t vp_velocity_controller_set_enabled(
    vp_velocity_controller_t *controller,
    const bool enabled)
{
    uint32_t axis;
    if (controller == 0) return VP_RESULT_INVALID_ARGUMENT;
    for (axis = 0U; axis < VP_VELOCITY_AXIS_COUNT; axis++) {
        (void)vp_pid_set_enabled(&controller->axis[axis], enabled);
    }
    return VP_RESULT_OK;
}

vp_result_t vp_velocity_controller_set_hold(
    vp_velocity_controller_t *controller,
    const bool hold)
{
    uint32_t axis;
    if (controller == 0) return VP_RESULT_INVALID_ARGUMENT;
    for (axis = 0U; axis < VP_VELOCITY_AXIS_COUNT; axis++) {
        (void)vp_pid_set_hold(&controller->axis[axis], hold);
    }
    return VP_RESULT_OK;
}

vp_result_t vp_velocity_controller_step(
    vp_velocity_controller_t *controller,
    const vp_vec3f_t desired_velocity_ned_m_s,
    const vp_vec3f_t measured_velocity_ned_m_s,
    const float dt_s,
    vp_velocity_controller_output_t *out_output)
{
    vp_velocity_controller_t candidate;
    vp_velocity_controller_output_t output = {0};
    vp_vec3f_t bounded_velocity;
    vp_vec3f_t acceleration;
    float requested_magnitude = 0.0f;
    uint32_t axis;

    if (controller == 0 || out_output == 0 ||
        !finite_vec3(desired_velocity_ned_m_s) ||
        !finite_vec3(measured_velocity_ned_m_s) ||
        !vp_math_f32_is_finite(dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (vp_vec3f_norm(desired_velocity_ned_m_s, &requested_magnitude) !=
        VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    if (limit_magnitude(desired_velocity_ned_m_s,
                        controller->maximum_velocity_m_s,
                        &bounded_velocity, &output.velocity_limited) !=
        VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    candidate = *controller;
    output.velocity_setpoint_ned_m_s = bounded_velocity;
    for (axis = 0U; axis < VP_VELOCITY_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_step(
            &candidate.axis[axis], component(bounded_velocity, axis),
            component(measured_velocity_ned_m_s, axis), dt_s,
            &output.axis_output[axis]);
        if (result != VP_RESULT_OK) {
            if (result == VP_RESULT_NOT_READY) {
                *out_output = (vp_velocity_controller_output_t){0};
            }
            return result;
        }
        set_component(&acceleration, axis, output.axis_output[axis].output);
    }
    if (limit_magnitude(acceleration, controller->maximum_acceleration_m_s2,
                        &acceleration,
                        &output.acceleration_magnitude_limited) != VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    output.acceleration_setpoint_ned_m_s2 = acceleration;
    for (axis = 0U; axis < VP_VELOCITY_AXIS_COUNT; axis++) {
        const float raw_axis = output.axis_output[axis].output;
        if (component(acceleration, axis) != raw_axis) {
            output.acceleration_limited_axes |= 1U << axis;
        }
    }
    *controller = candidate;
    *out_output = output;
    return VP_RESULT_OK;
}

vp_result_t vp_velocity_controller_apply_tracking_feedback(
    vp_velocity_controller_t *controller,
    const vp_vec3f_t achieved_acceleration_ned_m_s2,
    const float dt_s)
{
    vp_velocity_controller_t candidate;
    uint32_t axis;
    if (controller == 0 || !finite_vec3(achieved_acceleration_ned_m_s2) ||
        !vp_math_f32_is_finite(dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    candidate = *controller;
    for (axis = 0U; axis < VP_VELOCITY_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_apply_tracking_feedback(
            &candidate.axis[axis],
            component(achieved_acceleration_ned_m_s2, axis), dt_s);
        if (result != VP_RESULT_OK) {
            return result;
        }
    }
    *controller = candidate;
    return VP_RESULT_OK;
}
