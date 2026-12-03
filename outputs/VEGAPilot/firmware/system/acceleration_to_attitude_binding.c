#include "acceleration_to_attitude_binding.h"

#include <math.h>

#include "../math/math_utils.h"

static bool finite_vec3(vp_vec3f_t value)
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static vp_quatf_t quaternion_from_rotation_columns(vp_vec3f_t x_axis,
                                                    vp_vec3f_t y_axis,
                                                    vp_vec3f_t z_axis)
{
    const float r00 = x_axis.x;
    const float r01 = y_axis.x;
    const float r02 = z_axis.x;
    const float r10 = x_axis.y;
    const float r11 = y_axis.y;
    const float r12 = z_axis.y;
    const float r20 = x_axis.z;
    const float r21 = y_axis.z;
    const float r22 = z_axis.z;
    const float trace = r00 + r11 + r22;
    vp_quatf_t q;

    if (trace > 0.0f) {
        const float scale = 2.0f * sqrtf(trace + 1.0f);
        q.w = 0.25f * scale;
        q.x = (r21 - r12) / scale;
        q.y = (r02 - r20) / scale;
        q.z = (r10 - r01) / scale;
    } else if (r00 > r11 && r00 > r22) {
        const float scale = 2.0f * sqrtf(1.0f + r00 - r11 - r22);
        q.w = (r21 - r12) / scale;
        q.x = 0.25f * scale;
        q.y = (r01 + r10) / scale;
        q.z = (r02 + r20) / scale;
    } else if (r11 > r22) {
        const float scale = 2.0f * sqrtf(1.0f + r11 - r00 - r22);
        q.w = (r02 - r20) / scale;
        q.x = (r01 + r10) / scale;
        q.y = 0.25f * scale;
        q.z = (r12 + r21) / scale;
    } else {
        const float scale = 2.0f * sqrtf(1.0f + r22 - r00 - r11);
        q.w = (r10 - r01) / scale;
        q.x = (r02 + r20) / scale;
        q.y = (r12 + r21) / scale;
        q.z = 0.25f * scale;
    }
    return q;
}

vp_result_t vp_acceleration_to_attitude_binding_initialize(
    const vp_acceleration_to_attitude_config_t *config,
    vp_acceleration_to_attitude_binding_t *out_binding)
{
    if (config == NULL || out_binding == NULL ||
        !isfinite(config->gravity_m_s2) || config->gravity_m_s2 <= 0.0f ||
        !isfinite(config->maximum_tilt_rad) ||
        config->maximum_tilt_rad <= 0.0f ||
        config->maximum_tilt_rad >= 1.57079632679f ||
        !isfinite(config->minimum_vertical_thrust_acceleration_m_s2) ||
        config->minimum_vertical_thrust_acceleration_m_s2 <= 0.0f ||
        config->minimum_vertical_thrust_acceleration_m_s2 >
            config->gravity_m_s2 ||
        !isfinite(config->minimum_quaternion_norm) ||
        config->minimum_quaternion_norm <= 0.0f ||
        config->map_thrust_acceleration == NULL ||
        config->get_thrust_acceleration_for_collective == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    out_binding->config = *config;
    return VP_RESULT_OK;
}

vp_result_t vp_acceleration_to_attitude_binding_step(
    const vp_acceleration_to_attitude_binding_t *binding,
    const vp_acceleration_to_attitude_input_t *input,
    vp_acceleration_to_attitude_output_t *out_output)
{
    vp_acceleration_to_attitude_output_t output = {0};
    const vp_acceleration_to_attitude_config_t *config;
    vp_vec3f_t z_body_ned;
    vp_vec3f_t y_body_ned;
    vp_vec3f_t x_body_ned;
    vp_vec3f_t heading_axis;
    float vertical_thrust_acceleration;
    float horizontal_acceleration;
    float maximum_horizontal_acceleration;
    float requested_thrust_acceleration;
    float wrapped_yaw_rad;
    vp_result_t result;

    if (binding == NULL || input == NULL || out_output == NULL ||
        binding->config.map_thrust_acceleration == NULL ||
        binding->config.get_thrust_acceleration_for_collective == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    config = &binding->config;
    if (!finite_vec3(input->desired_acceleration_ned_m_s2) ||
        !isfinite(input->desired_yaw_rad)) {
        return VP_RESULT_DATA_INVALID;
    }
    result = vp_math_wrap_pi(input->desired_yaw_rad, &wrapped_yaw_rad);
    if (result != VP_RESULT_OK) return result;

    vertical_thrust_acceleration = config->gravity_m_s2 -
                                  input->desired_acceleration_ned_m_s2.z;
    if (!isfinite(vertical_thrust_acceleration) ||
        vertical_thrust_acceleration <
            config->minimum_vertical_thrust_acceleration_m_s2) {
        return VP_RESULT_DATA_INVALID;
    }

    horizontal_acceleration = hypotf(input->desired_acceleration_ned_m_s2.x,
                                     input->desired_acceleration_ned_m_s2.y);
    maximum_horizontal_acceleration = vertical_thrust_acceleration *
                                      tanf(config->maximum_tilt_rad);
    if (!isfinite(horizontal_acceleration) ||
        !isfinite(maximum_horizontal_acceleration)) {
        return VP_RESULT_DATA_INVALID;
    }
    output.desired_acceleration_ned_m_s2 =
        input->desired_acceleration_ned_m_s2;
    if (horizontal_acceleration > maximum_horizontal_acceleration) {
        const float scale = maximum_horizontal_acceleration /
                            horizontal_acceleration;
        output.desired_acceleration_ned_m_s2.x *= scale;
        output.desired_acceleration_ned_m_s2.y *= scale;
        output.tilt_limited = true;
    } else {
        output.desired_acceleration_ned_m_s2 =
            input->desired_acceleration_ned_m_s2;
    }
    output.desired_acceleration_ned_m_s2.z =
        input->desired_acceleration_ned_m_s2.z;

    z_body_ned.x = -output.desired_acceleration_ned_m_s2.x;
    z_body_ned.y = -output.desired_acceleration_ned_m_s2.y;
    z_body_ned.z = vertical_thrust_acceleration;
    result = vp_vec3f_normalize(z_body_ned, 0.0f, &z_body_ned);
    if (result != VP_RESULT_OK) return VP_RESULT_DATA_INVALID;

    heading_axis.x = cosf(wrapped_yaw_rad);
    heading_axis.y = sinf(wrapped_yaw_rad);
    heading_axis.z = 0.0f;
    y_body_ned = vp_vec3f_cross(z_body_ned, heading_axis);
    result = vp_vec3f_normalize(y_body_ned, 0.000001f, &y_body_ned);
    if (result != VP_RESULT_OK) return VP_RESULT_DATA_INVALID;
    x_body_ned = vp_vec3f_cross(y_body_ned, z_body_ned);

    output.desired_attitude_body_to_ned =
        quaternion_from_rotation_columns(x_body_ned, y_body_ned, z_body_ned);
    result = vp_quatf_normalize(output.desired_attitude_body_to_ned,
                                config->minimum_quaternion_norm,
                                &output.desired_attitude_body_to_ned);
    if (result != VP_RESULT_OK) return VP_RESULT_DATA_INVALID;

    requested_thrust_acceleration = sqrtf(
        vertical_thrust_acceleration * vertical_thrust_acceleration +
        horizontal_acceleration * horizontal_acceleration);
    if (output.tilt_limited) {
        requested_thrust_acceleration = hypotf(maximum_horizontal_acceleration,
                                                vertical_thrust_acceleration);
    }
    if (!isfinite(requested_thrust_acceleration) ||
        requested_thrust_acceleration <= 0.0f) {
        return VP_RESULT_DATA_INVALID;
    }

    result = config->map_thrust_acceleration(
        config->thrust_map_context, requested_thrust_acceleration,
        &output.collective_thrust_normalized);
    if (result != VP_RESULT_OK) return result;
    if (!isfinite(output.collective_thrust_normalized) ||
        output.collective_thrust_normalized < 0.0f ||
        output.collective_thrust_normalized > 1.0f) {
        return VP_RESULT_DATA_INVALID;
    }

    output.requested_thrust_acceleration_m_s2 =
        requested_thrust_acceleration;
    output.thrust_direction_ned = z_body_ned;
    result = vp_acceleration_to_attitude_binding_apply_mixer_feedback(
        binding, output.collective_thrust_normalized, &output);
    if (result != VP_RESULT_OK) return result;

    *out_output = output;
    return VP_RESULT_OK;
}

vp_result_t vp_acceleration_to_attitude_binding_apply_mixer_feedback(
    const vp_acceleration_to_attitude_binding_t *binding,
    const float achieved_collective_thrust_normalized,
    vp_acceleration_to_attitude_output_t *in_out_output)
{
    vp_acceleration_to_attitude_output_t output;
    float thrust_direction_norm;
    vp_result_t result;

    if (binding == NULL || in_out_output == NULL ||
        binding->config.get_thrust_acceleration_for_collective == NULL ||
        !isfinite(achieved_collective_thrust_normalized) ||
        achieved_collective_thrust_normalized < 0.0f ||
        achieved_collective_thrust_normalized > 1.0f ||
        !finite_vec3(in_out_output->thrust_direction_ned)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_vec3f_norm(in_out_output->thrust_direction_ned,
                           &thrust_direction_norm);
    if (result != VP_RESULT_OK ||
        fabsf(thrust_direction_norm - 1.0f) > 0.001f) {
        return VP_RESULT_DATA_INVALID;
    }

    output = *in_out_output;
    result = binding->config.get_thrust_acceleration_for_collective(
        binding->config.thrust_map_context,
        achieved_collective_thrust_normalized,
        &output.achieved_thrust_acceleration_m_s2);
    if (result != VP_RESULT_OK) return result;
    if (!isfinite(output.achieved_thrust_acceleration_m_s2) ||
        output.achieved_thrust_acceleration_m_s2 < 0.0f) {
        return VP_RESULT_DATA_INVALID;
    }

    output.collective_thrust_normalized =
        achieved_collective_thrust_normalized;
    output.achieved_acceleration_ned_m_s2.x =
        -output.achieved_thrust_acceleration_m_s2 *
         output.thrust_direction_ned.x;
    output.achieved_acceleration_ned_m_s2.y =
        -output.achieved_thrust_acceleration_m_s2 *
         output.thrust_direction_ned.y;
    output.achieved_acceleration_ned_m_s2.z =
        binding->config.gravity_m_s2 -
        output.achieved_thrust_acceleration_m_s2 *
         output.thrust_direction_ned.z;
    if (!finite_vec3(output.achieved_acceleration_ned_m_s2)) {
        return VP_RESULT_DATA_INVALID;
    }

    *in_out_output = output;
    return VP_RESULT_OK;
}
