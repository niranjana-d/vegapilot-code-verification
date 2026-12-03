#include "stabilized_control_binding.h"

#include <math.h>
#include <string.h>

#include "../math/math_utils.h"

#define VP_TWO_PI_F 6.28318530717958647692f

static bool finite_vec3(vp_vec3f_t value)
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static vp_result_t yaw_from_attitude(vp_quatf_t attitude,
                                     float minimum_norm,
                                     float *out_yaw)
{
    vp_quatf_t q;
    vp_result_t result;
    if (out_yaw == 0) return VP_RESULT_INVALID_ARGUMENT;
    result = vp_quatf_normalize(attitude, minimum_norm, &q);
    if (result != VP_RESULT_OK) return result;
    *out_yaw = atan2f(2.0f * (q.w * q.z + q.x * q.y),
                      1.0f - 2.0f * (q.y * q.y + q.z * q.z));
    return isfinite(*out_yaw) ? VP_RESULT_OK : VP_RESULT_DATA_INVALID;
}

static vp_quatf_t quaternion_from_euler(float roll, float pitch, float yaw)
{
    const float cr = cosf(roll * 0.5f);
    const float sr = sinf(roll * 0.5f);
    const float cp = cosf(pitch * 0.5f);
    const float sp = sinf(pitch * 0.5f);
    const float cy = cosf(yaw * 0.5f);
    const float sy = sinf(yaw * 0.5f);
    const vp_quatf_t q = {
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    };
    return q;
}

vp_result_t vp_stabilized_control_binding_initialize(
    const vp_stabilized_control_binding_config_t *config,
    vp_stabilized_control_binding_t *out_binding)
{
    vp_stabilized_control_binding_t binding;
    vp_result_t result;
    if (config == 0 || out_binding == 0 ||
        !isfinite(config->minimum_dt_s) || config->minimum_dt_s <= 0.0f ||
        !isfinite(config->maximum_dt_s) ||
        config->maximum_dt_s < config->minimum_dt_s) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_manual_control_validate_config(&config->manual_control_limits);
    if (result != VP_RESULT_OK) return result;
    memset(&binding, 0, sizeof(binding));
    binding.config = *config;
    result = vp_attitude_controller_initialize(
        &config->attitude_controller, &binding.attitude_candidate);
    if (result != VP_RESULT_OK) return result;
    result = vp_rate_controller_initialize(&config->rate_controller,
                                           &binding.rate_candidate);
    if (result != VP_RESULT_OK) return result;
    (void)vp_attitude_controller_set_enabled(&binding.attitude_candidate, true);
    (void)vp_rate_controller_set_enabled(&binding.rate_candidate, true);
    *out_binding = binding;
    return VP_RESULT_OK;
}

vp_result_t vp_stabilized_control_binding_reset(
    vp_stabilized_control_binding_t *binding)
{
    vp_attitude_controller_t attitude_candidate;
    vp_rate_controller_t rate_candidate;
    vp_result_t result;
    if (binding == 0) return VP_RESULT_INVALID_ARGUMENT;
    attitude_candidate = binding->attitude_candidate;
    rate_candidate = binding->rate_candidate;
    result = vp_attitude_controller_reset(&attitude_candidate);
    if (result != VP_RESULT_OK) return result;
    result = vp_rate_controller_reset(&rate_candidate);
    if (result != VP_RESULT_OK) return result;
    binding->attitude_candidate = attitude_candidate;
    binding->rate_candidate = rate_candidate;
    binding->yaw_target_rad = 0.0f;
    binding->yaw_target_initialized = false;
    return VP_RESULT_OK;
}

vp_result_t vp_stabilized_control_binding_step(
    vp_stabilized_control_binding_t *binding,
    const vp_motor_mixer_t *mixer,
    const vp_stabilized_control_binding_input_t *input,
    vp_stabilized_control_binding_output_t *out_output)
{
    vp_stabilized_control_binding_output_t output;
    vp_attitude_controller_t attitude_candidate;
    vp_rate_controller_t rate_candidate;
    float yaw_target;
    vp_result_t result;

    if (binding == 0 || mixer == 0 || input == 0 || out_output == 0 ||
        input->mode == 0 ||
        (int32_t)input->mode->safety_state < 0 ||
        input->mode->safety_state > VP_VEHICLE_ARMED ||
        (int32_t)input->mode->flight_mode < 0 ||
        input->mode->flight_mode >= VP_FLIGHT_MODE_COUNT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(&output, 0, sizeof(output));
    if (input->mode->safety_state == VP_VEHICLE_DISARMED) {
        result = vp_motor_mixer_step(mixer, 0.0f, (vp_vec3f_t){0.0f, 0.0f,
                                                               0.0f},
                                     false, &output.mixer);
        if (result == VP_RESULT_OK) {
            output.motor_command_valid = true;
            *out_output = output;
        }
        return result;
    }
    if (input->mode->flight_mode != VP_FLIGHT_MODE_STABILIZE ||
        !input->mode->mode_ready || !input->mode->manual_inputs_allowed ||
        !input->attitude_valid || !input->rate_valid ||
        input->manual_setpoint == 0 || !input->manual_setpoint->valid) {
        *out_output = output;
        return VP_RESULT_NOT_READY;
    }
    if (!isfinite(input->dt_s) ||
        input->dt_s < binding->config.minimum_dt_s ||
        input->dt_s > binding->config.maximum_dt_s ||
        !finite_vec3(input->measured_rate_body_frd_rad_s) ||
        !isfinite(input->manual_setpoint->roll_rad) ||
        fabsf(input->manual_setpoint->roll_rad) >
            binding->config.manual_control_limits.maximum_roll_rad ||
        !isfinite(input->manual_setpoint->pitch_rad) ||
        fabsf(input->manual_setpoint->pitch_rad) >
            binding->config.manual_control_limits.maximum_pitch_rad ||
        !isfinite(input->manual_setpoint->yaw_rate_rad_s) ||
        fabsf(input->manual_setpoint->yaw_rate_rad_s) >
            binding->config.manual_control_limits.maximum_yaw_rate_rad_s ||
        !isfinite(input->manual_setpoint->throttle_normalized) ||
        input->manual_setpoint->throttle_normalized <
            binding->config.manual_control_limits.minimum_throttle ||
        input->manual_setpoint->throttle_normalized >
            binding->config.manual_control_limits.maximum_throttle ||
        input->now_us < input->manual_setpoint->sample_time_us) {
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }
    if (input->now_us - input->manual_setpoint->sample_time_us >
        binding->config.manual_control_limits.maximum_sample_age_us) {
        *out_output = output;
        return VP_RESULT_NOT_READY;
    }

    attitude_candidate = binding->attitude_candidate;
    rate_candidate = binding->rate_candidate;
    if (binding->yaw_target_initialized) {
        yaw_target = binding->yaw_target_rad;
    } else {
        result = yaw_from_attitude(input->estimated_attitude_body_to_ned,
                                   attitude_candidate.config.minimum_quaternion_norm,
                                   &yaw_target);
        if (result != VP_RESULT_OK) {
            *out_output = output;
            return result;
        }
    }
    yaw_target = remainderf(yaw_target +
                                input->manual_setpoint->yaw_rate_rad_s *
                                    input->dt_s,
                            VP_TWO_PI_F);
    if (!isfinite(yaw_target)) {
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }
    output.desired_attitude_body_to_ned = quaternion_from_euler(
        input->manual_setpoint->roll_rad, input->manual_setpoint->pitch_rad,
        yaw_target);

    result = vp_attitude_controller_step(
        &attitude_candidate, output.desired_attitude_body_to_ned,
        input->estimated_attitude_body_to_ned, &output.attitude);
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }
    result = vp_rate_controller_step(
        &rate_candidate, output.attitude.desired_rate_body_frd_rad_s,
        input->measured_rate_body_frd_rad_s, input->dt_s, &output.rate);
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }
    result = vp_motor_mixer_step(mixer,
                                 input->manual_setpoint->throttle_normalized,
                                 output.rate.control_effort, true,
                                 &output.mixer);
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }
    result = vp_rate_controller_apply_tracking_feedback(
        &rate_candidate, output.mixer.achieved_control_effort, input->dt_s);
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }

    binding->attitude_candidate = attitude_candidate;
    binding->rate_candidate = rate_candidate;
    binding->yaw_target_rad = yaw_target;
    binding->yaw_target_initialized = true;
    output.motor_command_valid = true;
    *out_output = output;
    return VP_RESULT_OK;
}
