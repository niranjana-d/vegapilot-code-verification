#include "rate_controller.h"

#include "../../math/math_utils.h"

static float axis_value(const vp_vec3f_t vector, const uint32_t axis)
{
    if (axis == VP_RATE_AXIS_ROLL) return vector.x;
    if (axis == VP_RATE_AXIS_PITCH) return vector.y;
    return vector.z;
}

static bool finite_vec3(const vp_vec3f_t vector)
{
    return vp_math_f32_is_finite(vector.x) &&
           vp_math_f32_is_finite(vector.y) &&
           vp_math_f32_is_finite(vector.z);
}

vp_result_t vp_rate_controller_initialize(
    const vp_rate_controller_config_t *config,
    vp_rate_controller_t *out_controller)
{
    vp_rate_controller_t candidate;
    uint32_t axis;
    if (config == 0 || out_controller == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_initialize(&config->axis[axis],
                                                     &candidate.axis[axis]);
        if (result != VP_RESULT_OK) {
            return result;
        }
    }
    *out_controller = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_rate_controller_reset(vp_rate_controller_t *controller)
{
    uint32_t axis;
    if (controller == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_reset(&controller->axis[axis]);
        if (result != VP_RESULT_OK) {
            return result;
        }
    }
    return VP_RESULT_OK;
}

vp_result_t vp_rate_controller_set_enabled(vp_rate_controller_t *controller,
                                           const bool enabled)
{
    uint32_t axis;
    if (controller == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_set_enabled(&controller->axis[axis],
                                                      enabled);
        if (result != VP_RESULT_OK) {
            return result;
        }
    }
    return VP_RESULT_OK;
}

vp_result_t vp_rate_controller_set_hold(vp_rate_controller_t *controller,
                                        const bool hold)
{
    uint32_t axis;
    if (controller == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_set_hold(&controller->axis[axis],
                                                   hold);
        if (result != VP_RESULT_OK) {
            return result;
        }
    }
    return VP_RESULT_OK;
}

vp_result_t vp_rate_controller_step(
    vp_rate_controller_t *controller,
    const vp_vec3f_t desired_rate_body_frd_rad_s,
    const vp_vec3f_t measured_rate_body_frd_rad_s,
    const float dt_s,
    vp_rate_controller_output_t *out_output)
{
    vp_rate_controller_t candidate;
    vp_rate_controller_output_t output = {0};
    uint32_t axis;
    if (controller == 0 || out_output == 0 ||
        !finite_vec3(desired_rate_body_frd_rad_s) ||
        !finite_vec3(measured_rate_body_frd_rad_s) ||
        !vp_math_f32_is_finite(dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    candidate = *controller;
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_step(
            &candidate.axis[axis], axis_value(desired_rate_body_frd_rad_s, axis),
            axis_value(measured_rate_body_frd_rad_s, axis), dt_s,
            &output.axis_output[axis]);
        if (result != VP_RESULT_OK) {
            if (result == VP_RESULT_NOT_READY) {
                *out_output = (vp_rate_controller_output_t){0};
            }
            return result;
        }
        if (output.axis_output[axis].saturated) {
            output.saturated_axes |= 1U << axis;
        }
        if (output.axis_output[axis].output_limited) {
            output.output_limited_axes |= 1U << axis;
        }
        if (output.axis_output[axis].downstream_limited) {
            output.downstream_limited_axes |= 1U << axis;
        }
    }
    output.control_effort.x = output.axis_output[VP_RATE_AXIS_ROLL].output;
    output.control_effort.y = output.axis_output[VP_RATE_AXIS_PITCH].output;
    output.control_effort.z = output.axis_output[VP_RATE_AXIS_YAW].output;
    *controller = candidate;
    *out_output = output;
    return VP_RESULT_OK;
}

vp_result_t vp_rate_controller_apply_tracking_feedback(
    vp_rate_controller_t *controller,
    const vp_vec3f_t achieved_control_effort,
    const float dt_s)
{
    vp_rate_controller_t candidate;
    uint32_t axis;
    if (controller == 0 || !finite_vec3(achieved_control_effort) ||
        !vp_math_f32_is_finite(dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    candidate = *controller;
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_apply_tracking_feedback(
            &candidate.axis[axis], axis_value(achieved_control_effort, axis),
            dt_s);
        if (result != VP_RESULT_OK) {
            return result;
        }
    }
    *controller = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_rate_controller_track_output(
    vp_rate_controller_t *controller,
    const vp_vec3f_t desired_control_effort)
{
    vp_rate_controller_t candidate;
    uint32_t axis;
    if (controller == 0 || !finite_vec3(desired_control_effort)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    candidate = *controller;
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; axis++) {
        const vp_result_t result = vp_pid_track_output(
            &candidate.axis[axis], axis_value(desired_control_effort, axis));
        if (result != VP_RESULT_OK) {
            return result;
        }
    }
    *controller = candidate;
    return VP_RESULT_OK;
}
