#include "attitude_controller.h"

#include "../../math/math_utils.h"

static bool finite_vec3(const vp_vec3f_t vector)
{
    return vp_math_f32_is_finite(vector.x) &&
           vp_math_f32_is_finite(vector.y) &&
           vp_math_f32_is_finite(vector.z);
}

static bool finite_quaternion(const vp_quatf_t value)
{
    return vp_math_f32_is_finite(value.w) &&
           vp_math_f32_is_finite(value.x) &&
           vp_math_f32_is_finite(value.y) &&
           vp_math_f32_is_finite(value.z);
}

static float component(const vp_vec3f_t value, const uint32_t axis)
{
    if (axis == 0U) return value.x;
    if (axis == 1U) return value.y;
    return value.z;
}

static void set_component(vp_vec3f_t *value, const uint32_t axis, float x)
{
    if (axis == 0U) value->x = x;
    else if (axis == 1U) value->y = x;
    else value->z = x;
}

vp_result_t vp_attitude_controller_initialize(
    const vp_attitude_controller_config_t *config,
    vp_attitude_controller_t *out_controller)
{
    uint32_t axis;
    if (config == 0 || out_controller == 0 ||
        !finite_vec3(config->rate_gain_per_rad) ||
        !finite_vec3(config->maximum_rate_body_frd_rad_s) ||
        !vp_math_f32_is_finite(config->minimum_quaternion_norm) ||
        config->minimum_quaternion_norm <= 0.0f) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    for (axis = 0U; axis < 3U; axis++) {
        if (component(config->rate_gain_per_rad, axis) < 0.0f ||
            component(config->maximum_rate_body_frd_rad_s, axis) <= 0.0f) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
    }
    *out_controller = (vp_attitude_controller_t){0};
    out_controller->config = *config;
    return VP_RESULT_OK;
}

vp_result_t vp_attitude_controller_reset(vp_attitude_controller_t *controller)
{
    if (controller == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    controller->last_desired_rate_body_frd_rad_s = (vp_vec3f_t){0.0f, 0.0f,
                                                                 0.0f};
    return VP_RESULT_OK;
}

vp_result_t vp_attitude_controller_set_enabled(
    vp_attitude_controller_t *controller,
    const bool enabled)
{
    if (controller == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    controller->enabled = enabled;
    return VP_RESULT_OK;
}

vp_result_t vp_attitude_controller_set_hold(
    vp_attitude_controller_t *controller,
    const bool hold)
{
    if (controller == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    controller->held = hold;
    return VP_RESULT_OK;
}

vp_result_t vp_attitude_controller_step(
    vp_attitude_controller_t *controller,
    const vp_quatf_t desired_attitude_body_to_ned,
    const vp_quatf_t estimated_attitude_body_to_ned,
    vp_attitude_controller_output_t *out_output)
{
    vp_quatf_t desired;
    vp_quatf_t estimated;
    vp_quatf_t aligned_desired;
    vp_quatf_t error;
    vp_attitude_controller_output_t output = {0};
    uint32_t axis;

    if (controller == 0 || out_output == 0 ||
        !finite_quaternion(desired_attitude_body_to_ned) ||
        !finite_quaternion(estimated_attitude_body_to_ned)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!controller->enabled) {
        *out_output = (vp_attitude_controller_output_t){0};
        return VP_RESULT_NOT_READY;
    }
    if (controller->held) {
        output.desired_rate_body_frd_rad_s =
            controller->last_desired_rate_body_frd_rad_s;
        output.enabled = true;
        output.held = true;
        *out_output = output;
        return VP_RESULT_OK;
    }
    if (vp_quatf_normalize(desired_attitude_body_to_ned,
                           controller->config.minimum_quaternion_norm,
                           &desired) != VP_RESULT_OK ||
        vp_quatf_normalize(estimated_attitude_body_to_ned,
                           controller->config.minimum_quaternion_norm,
                           &estimated) != VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    if (vp_quatf_align_sign(estimated, desired, &aligned_desired) !=
        VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    error = vp_quatf_multiply(vp_quatf_conjugate(estimated), aligned_desired);
    if (vp_quatf_normalize(error, controller->config.minimum_quaternion_norm,
                           &error) != VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    /* Choose the shortest equivalent rotation; positive scalar is canonical. */
    if (error.w < 0.0f) {
        error = (vp_quatf_t){-error.w, -error.x, -error.y, -error.z};
    }
    output.attitude_error = error;
    output.enabled = true;
    for (axis = 0U; axis < 3U; axis++) {
        const float unsaturated = 2.0f * component(
            controller->config.rate_gain_per_rad, axis) *
            (axis == 0U ? error.x : (axis == 1U ? error.y : error.z));
        const float maximum = component(
            controller->config.maximum_rate_body_frd_rad_s, axis);
        const float limited = unsaturated < -maximum ? -maximum
                              : (unsaturated > maximum ? maximum : unsaturated);
        if (!vp_math_f32_is_finite(unsaturated)) {
            return VP_RESULT_DATA_INVALID;
        }
        set_component(&output.desired_rate_body_frd_rad_s, axis, limited);
        if (limited != unsaturated) {
            output.limited_axes |= 1U << axis;
        }
    }
    controller->last_desired_rate_body_frd_rad_s =
        output.desired_rate_body_frd_rad_s;
    *out_output = output;
    return VP_RESULT_OK;
}
