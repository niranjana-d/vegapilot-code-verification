#include <assert.h>

#include "estimator_health_binding.h"

static vp_estimator_health_binding_config_t binding_config(void)
{
    const vp_estimator_health_binding_config_t config = {
        100U, 2.0f, 1.0f, 0.5f, 0.5f};
    return config;
}

static vp_ekf_output_t healthy_output(void)
{
    vp_ekf_output_t output = {0};
    output.nominal.attitude_body_to_ned.w = 1.0f;
    output.sample_time_us = 10U;
    output.health = VP_EKF_HEALTH_HEALTHY;
    return output;
}

static void test_fresh_healthy_output_populates_policy(void)
{
    const vp_estimator_health_binding_config_t config = binding_config();
    const vp_ekf_output_t output = healthy_output();
    vp_flight_readiness_t readiness = {0};
    vp_failsafe_input_t failsafe_input = {0};

    assert(vp_estimator_health_bind_output(&config, &output, 20U, &readiness,
                                          &failsafe_input) == VP_RESULT_OK);
    assert(readiness.estimator_initialized);
    assert(readiness.estimator_valid);
    assert(readiness.attitude_valid);
    assert(readiness.navigation_valid);
    assert(readiness.ekf_position_valid);
    assert(readiness.altitude_valid);
    assert(readiness.vertical_state_valid);
    assert(failsafe_input.estimator_valid);
    assert(failsafe_input.attitude_valid);
    assert(failsafe_input.position_valid);
    assert(failsafe_input.altitude_valid);
    assert(failsafe_input.vertical_state_valid);
}

static void test_stale_or_uncertain_state_gates_the_matching_validity(void)
{
    const vp_estimator_health_binding_config_t config = binding_config();
    vp_ekf_output_t output = healthy_output();
    vp_flight_readiness_t readiness = {0};
    vp_failsafe_input_t failsafe_input = {0};

    assert(vp_estimator_health_bind_output(&config, &output, 111U, &readiness,
                                          &failsafe_input) == VP_RESULT_OK);
    assert(!readiness.estimator_valid);
    assert(!readiness.attitude_valid);

    output = healthy_output();
    output.marginal_stddev[0] = 3.0f;
    assert(vp_estimator_health_bind_output(&config, &output, 20U, &readiness,
                                          &failsafe_input) == VP_RESULT_OK);
    assert(readiness.estimator_valid);
    assert(!readiness.navigation_valid);
    assert(!readiness.ekf_position_valid);

    output = healthy_output();
    output.marginal_stddev[5] = 2.0f;
    assert(vp_estimator_health_bind_output(&config, &output, 20U, &readiness,
                                          &failsafe_input) == VP_RESULT_OK);
    assert(!readiness.vertical_state_valid);
    assert(!failsafe_input.vertical_state_valid);

    output = healthy_output();
    output.marginal_stddev[6] = 0.6f;
    assert(vp_estimator_health_bind_output(&config, &output, 20U, &readiness,
                                          &failsafe_input) == VP_RESULT_OK);
    assert(readiness.estimator_valid);
    assert(!readiness.attitude_valid);

    output = healthy_output();
    output.health = VP_EKF_HEALTH_DEGRADED;
    assert(vp_estimator_health_bind_output(&config, &output, 20U, &readiness,
                                          &failsafe_input) == VP_RESULT_OK);
    assert(readiness.estimator_initialized);
    assert(!readiness.estimator_valid);
}

static void test_invalid_config_or_output_is_transactional(void)
{
    vp_estimator_health_binding_config_t config = binding_config();
    vp_ekf_output_t output = healthy_output();
    vp_flight_readiness_t readiness = {0};
    vp_failsafe_input_t failsafe_input = {0};

    readiness.estimator_valid = true;
    failsafe_input.estimator_valid = true;
    output.health = (vp_ekf_health_t)99;
    assert(vp_estimator_health_bind_output(&config, &output, 20U, &readiness,
                                          &failsafe_input) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert(readiness.estimator_valid);
    assert(failsafe_input.estimator_valid);

    output = healthy_output();
    config.maximum_state_age_us = 0U;
    assert(vp_estimator_health_bind_output(&config, &output, 20U, &readiness,
                                          &failsafe_input) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert(readiness.estimator_valid);
    assert(failsafe_input.estimator_valid);
}

int main(void)
{
    test_fresh_healthy_output_populates_policy();
    test_stale_or_uncertain_state_gates_the_matching_validity();
    test_invalid_config_or_output_is_transactional();
    return 0;
}
