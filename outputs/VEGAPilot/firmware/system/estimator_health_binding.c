#include "estimator_health_binding.h"

#include "../math/math_utils.h"

static bool finite_vec3(const vp_vec3f_t value)
{
    return vp_math_f32_is_finite(value.x) &&
        vp_math_f32_is_finite(value.y) &&
        vp_math_f32_is_finite(value.z);
}

static bool finite_nominal(const vp_ekf_nominal_state_t *nominal)
{
    return finite_vec3(nominal->position_ned_m) &&
        finite_vec3(nominal->velocity_ned_m_s) &&
        vp_math_f32_is_finite(nominal->attitude_body_to_ned.w) &&
        vp_math_f32_is_finite(nominal->attitude_body_to_ned.x) &&
        vp_math_f32_is_finite(nominal->attitude_body_to_ned.y) &&
        vp_math_f32_is_finite(nominal->attitude_body_to_ned.z) &&
        finite_vec3(nominal->gyro_bias_body_rad_s) &&
        finite_vec3(nominal->accel_bias_body_m_s2);
}

static bool finite_nonnegative_stddev(const vp_ekf_output_t *output)
{
    uint32_t i;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; ++i) {
        if (!vp_math_f32_is_finite(output->marginal_stddev[i]) ||
            output->marginal_stddev[i] < 0.0f) return false;
    }
    return true;
}

static bool within_stddev(const vp_ekf_output_t *output,
                          const uint32_t first,
                          const uint32_t count,
                          const float maximum)
{
    uint32_t i;
    for (i = first; i < first + count; ++i) {
        if (output->marginal_stddev[i] > maximum) return false;
    }
    return true;
}

vp_result_t vp_estimator_health_bind_output(
    const vp_estimator_health_binding_config_t *config,
    const vp_ekf_output_t *estimator_output,
    const uint64_t now_us,
    vp_flight_readiness_t *out_readiness,
    vp_failsafe_input_t *out_failsafe_input)
{
    vp_flight_readiness_t readiness;
    vp_failsafe_input_t failsafe_input;
    vp_quatf_t normalized_attitude;
    bool estimator_valid;
    bool position_valid;
    bool attitude_valid;
    bool vertical_state_valid;
    bool fresh;
    vp_result_t normalize_result;

    if (config == 0 || estimator_output == 0 || out_readiness == 0 ||
        out_failsafe_input == 0 || config->maximum_state_age_us == 0U ||
        !vp_math_f32_is_finite(config->maximum_position_stddev_m) ||
        config->maximum_position_stddev_m <= 0.0f ||
        !vp_math_f32_is_finite(config->maximum_velocity_stddev_m_s) ||
        config->maximum_velocity_stddev_m_s <= 0.0f ||
        !vp_math_f32_is_finite(config->maximum_attitude_stddev_rad) ||
        config->maximum_attitude_stddev_rad <= 0.0f ||
        !vp_math_f32_is_finite(config->minimum_quaternion_norm) ||
        config->minimum_quaternion_norm <= 0.0f ||
        (int32_t)estimator_output->health < (int32_t)VP_EKF_HEALTH_UNINITIALIZED ||
        estimator_output->health > VP_EKF_HEALTH_FAULT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    readiness = *out_readiness;
    failsafe_input = *out_failsafe_input;
    fresh = now_us >= estimator_output->sample_time_us &&
        now_us - estimator_output->sample_time_us <=
            config->maximum_state_age_us;
    estimator_valid = estimator_output->health == VP_EKF_HEALTH_HEALTHY &&
        fresh && finite_nominal(&estimator_output->nominal) &&
        finite_nonnegative_stddev(estimator_output);
    position_valid = estimator_valid &&
        within_stddev(estimator_output, 0U, 3U,
                      config->maximum_position_stddev_m);
    vertical_state_valid = estimator_valid &&
        within_stddev(estimator_output, 5U, 1U,
                      config->maximum_velocity_stddev_m_s);
    normalize_result = vp_quatf_normalize(
        estimator_output->nominal.attitude_body_to_ned,
        config->minimum_quaternion_norm, &normalized_attitude);
    attitude_valid = estimator_valid && normalize_result == VP_RESULT_OK &&
        within_stddev(estimator_output, 6U, 3U,
                      config->maximum_attitude_stddev_rad);

    readiness.estimator_initialized =
        estimator_output->health != VP_EKF_HEALTH_UNINITIALIZED;
    readiness.estimator_valid = estimator_valid;
    readiness.attitude_valid = attitude_valid;
    readiness.navigation_valid = position_valid;
    readiness.ekf_position_valid = position_valid;
    readiness.altitude_valid = estimator_valid &&
        within_stddev(estimator_output, 2U, 1U,
                      config->maximum_position_stddev_m);
    readiness.vertical_state_valid = vertical_state_valid;

    failsafe_input.estimator_valid = estimator_valid;
    failsafe_input.attitude_valid = attitude_valid;
    failsafe_input.navigation_valid = position_valid;
    failsafe_input.position_valid = position_valid;
    failsafe_input.altitude_valid = readiness.altitude_valid;
    failsafe_input.vertical_state_valid = vertical_state_valid;

    *out_readiness = readiness;
    *out_failsafe_input = failsafe_input;
    return VP_RESULT_OK;
}
