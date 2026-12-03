#include "manual_control.h"

#include <math.h>
#include <string.h>

#include "../../math/math_utils.h"

static bool valid_sign(const float sign)
{
    return sign == -1.0f || sign == 1.0f;
}

vp_result_t vp_manual_control_validate_config(
    const vp_manual_control_config_t *config)
{
    if (config == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (config->maximum_sample_age_us == 0U ||
        !vp_math_f32_is_finite(config->maximum_roll_rad) ||
        config->maximum_roll_rad <= 0.0f ||
        config->maximum_roll_rad >= VP_MATH_PI_F * 0.5f ||
        !vp_math_f32_is_finite(config->maximum_pitch_rad) ||
        config->maximum_pitch_rad <= 0.0f ||
        config->maximum_pitch_rad >= VP_MATH_PI_F * 0.5f ||
        !vp_math_f32_is_finite(config->maximum_yaw_rate_rad_s) ||
        config->maximum_yaw_rate_rad_s <= 0.0f ||
        !vp_math_f32_is_finite(config->minimum_throttle) ||
        !vp_math_f32_is_finite(config->maximum_throttle) ||
        config->minimum_throttle < 0.0f ||
        config->maximum_throttle > 1.0f ||
        config->minimum_throttle >= config->maximum_throttle ||
        !vp_math_f32_is_finite(config->stick_deadband) ||
        config->stick_deadband < 0.0f || config->stick_deadband >= 1.0f ||
        !vp_math_f32_is_finite(config->stick_expo) ||
        config->stick_expo < 0.0f || config->stick_expo > 1.0f ||
        !valid_sign(config->roll_sign) || !valid_sign(config->pitch_sign) ||
        !valid_sign(config->yaw_sign)) {
        return VP_RESULT_DATA_INVALID;
    }
    return VP_RESULT_OK;
}

static vp_result_t shape_axis(const float input,
                              const float deadband,
                              const float expo,
                              float *out_value)
{
    float magnitude;
    float rescaled;
    if (out_value == NULL || !vp_math_f32_is_finite(input) ||
        input < -1.0f || input > 1.0f) {
        return VP_RESULT_DATA_INVALID;
    }
    magnitude = fabsf(input);
    if (magnitude <= deadband) {
        *out_value = 0.0f;
        return VP_RESULT_OK;
    }
    rescaled = (magnitude - deadband) / (1.0f - deadband);
    *out_value = copysignf((1.0f - expo) * rescaled +
                               expo * rescaled * rescaled * rescaled,
                           input);
    return VP_RESULT_OK;
}

vp_result_t vp_manual_control_map(
    const vp_manual_control_config_t *config,
    const vp_receiver_sample_t *sample,
    const vp_receiver_health_snapshot_t *health,
    const uint64_t now_us,
    vp_manual_control_setpoint_t *out_setpoint)
{
    vp_manual_control_setpoint_t setpoint = {0};
    float roll;
    float pitch;
    float yaw;
    vp_result_t result;
    const uint32_t required_fields = VP_RC_HAS_ROLL | VP_RC_HAS_PITCH |
                                    VP_RC_HAS_YAW | VP_RC_HAS_THROTTLE;

    if (out_setpoint == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_setpoint = setpoint;
    if (config == NULL || sample == NULL || health == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_manual_control_validate_config(config);
    if (result != VP_RESULT_OK) {
        return result;
    }
    if (!sample->timestamp_valid || !sample->source_valid ||
        sample->receiver_failsafe ||
        !sample->receiver_failsafe_valid ||
        (sample->valid_fields & required_fields) != required_fields ||
        !health->has_sample || health->last_result != VP_RESULT_OK ||
        health->failure_reasons != 0U || !health->receiver_valid ||
        !health->receiver_healthy ||
        !health->receiver_fresh || !health->control_input_valid ||
        health->status != VP_RECEIVER_HEALTH_HEALTHY ||
        health->sample_time_us != sample->sample_time_us ||
        health->valid_fields != sample->valid_fields ||
        now_us < sample->sample_time_us ||
        now_us - sample->sample_time_us > config->maximum_sample_age_us ||
        health->sample_age_us > config->maximum_sample_age_us) {
        *out_setpoint = setpoint;
        return VP_RESULT_NOT_READY;
    }
    if (!vp_math_f32_is_finite(sample->throttle) ||
        sample->throttle < 0.0f || sample->throttle > 1.0f) {
        *out_setpoint = setpoint;
        return VP_RESULT_DATA_INVALID;
    }
    result = shape_axis(sample->roll, config->stick_deadband,
                        config->stick_expo, &roll);
    if (result != VP_RESULT_OK) {
        *out_setpoint = setpoint;
        return result;
    }
    result = shape_axis(sample->pitch, config->stick_deadband,
                        config->stick_expo, &pitch);
    if (result != VP_RESULT_OK) {
        *out_setpoint = setpoint;
        return result;
    }
    result = shape_axis(sample->yaw, config->stick_deadband,
                        config->stick_expo, &yaw);
    if (result != VP_RESULT_OK) {
        *out_setpoint = setpoint;
        return result;
    }

    setpoint.roll_rad = roll * config->roll_sign * config->maximum_roll_rad;
    setpoint.pitch_rad = pitch * config->pitch_sign * config->maximum_pitch_rad;
    setpoint.yaw_rate_rad_s =
        yaw * config->yaw_sign * config->maximum_yaw_rate_rad_s;
    setpoint.throttle_normalized = config->minimum_throttle +
        sample->throttle * (config->maximum_throttle - config->minimum_throttle);
    setpoint.sample_time_us = sample->sample_time_us;
    setpoint.valid = true;
    *out_setpoint = setpoint;
    return VP_RESULT_OK;
}
