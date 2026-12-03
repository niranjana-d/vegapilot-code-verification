#include <assert.h>

#include "parameter_readiness_binding.h"

typedef struct {
    bool fail_read;
} storage_fixture_t;

static vp_result_t read_storage(void *context, uint8_t *buffer,
                                uint16_t capacity, uint16_t *out_length)
{
    storage_fixture_t *fixture = context;
    (void)buffer;
    (void)capacity;
    (void)out_length;
    return fixture->fail_read ? VP_RESULT_IO_ERROR : VP_RESULT_NOT_READY;
}

static vp_result_t write_storage(void *context, const uint8_t *buffer,
                                 uint16_t length)
{
    (void)context;
    (void)buffer;
    (void)length;
    return VP_RESULT_OK;
}

static const vp_parameter_definition_t definition = {
    1U, "critical_limit", VP_PARAMETER_TYPE_FLOAT32,
    {.float32 = 0.5f}, {.float32 = 0.1f}, {.float32 = 1.0f},
    true, true, true, VP_PARAMETER_RUNTIME_DISARMED_ONLY, NULL, NULL
};
static const vp_parameters_config_t config = {1U, 1000000U};

static vp_flight_readiness_t ready_snapshot(void)
{
    vp_flight_readiness_t readiness = {0};
    readiness.imu_healthy = true;
    readiness.estimator_initialized = true;
    readiness.estimator_valid = true;
    readiness.attitude_valid = true;
    readiness.receiver_valid = true;
    readiness.receiver_fresh = true;
    readiness.control_input_valid = true;
    readiness.battery_valid = true;
    readiness.altitude_valid = true;
    readiness.vertical_state_valid = true;
    readiness.navigation_valid = true;
    readiness.ekf_position_valid = true;
    readiness.home_valid = true;
    readiness.mission_committed = true;
    readiness.mission_executor_ready = true;
    readiness.rtl_guidance_ready = true;
    readiness.land_guidance_ready = true;
    readiness.controllers_healthy = true;
    readiness.actuator_healthy = true;
    readiness.esc_ready = true;
    readiness.parameters_valid = true;
    readiness.timing_healthy = true;
    return readiness;
}

static void test_registry_status_merges_into_readiness(void)
{
    storage_fixture_t fixture = {false};
    const vp_parameter_storage_t storage = {
        &fixture, read_storage, write_storage};
    vp_parameters_t parameters;
    vp_parameters_status_t status;
    vp_flight_readiness_t readiness = ready_snapshot();
    vp_flight_modes_t modes;
    uint32_t failures = 0U;

    assert(vp_parameters_initialize(&parameters, &definition, 1U, &config,
                                    &storage) == VP_RESULT_OK);
    assert(vp_parameters_get_status(&parameters, &status) == VP_RESULT_OK);
    assert(!status.load_attempted && !status.parameters_valid);
    assert(vp_flight_modes_initialize(&modes) == VP_RESULT_OK);
    assert(vp_parameter_readiness_bind(&parameters, &readiness) ==
           VP_RESULT_OK);
    assert(!readiness.parameters_valid);
    assert(vp_flight_modes_arm(&modes, &readiness, &failures) ==
           VP_RESULT_NOT_READY);
    assert((failures & VP_PREARM_FAIL_PARAMETERS) != 0U);

    assert(vp_parameters_load(&parameters) == VP_RESULT_OK);
    assert(vp_parameters_get_status(&parameters, &status) == VP_RESULT_OK);
    assert(status.load_attempted && status.parameters_valid);
    assert(vp_parameter_readiness_bind(&parameters, &readiness) ==
           VP_RESULT_OK);
    assert(readiness.parameters_valid);
    assert(readiness.battery_valid && readiness.actuator_healthy);
    assert(vp_flight_modes_arm(&modes, &readiness, &failures) == VP_RESULT_OK);
    assert(vp_flight_modes_disarm(&modes) == VP_RESULT_OK);

    fixture.fail_read = true;
    assert(vp_parameters_initialize(&parameters, &definition, 1U, &config,
                                    &storage) == VP_RESULT_OK);
    assert(vp_parameters_load(&parameters) == VP_RESULT_IO_ERROR);
    assert(vp_parameter_readiness_bind(&parameters, &readiness) ==
           VP_RESULT_OK);
    assert(!readiness.parameters_valid);
    assert(readiness.battery_valid && readiness.actuator_healthy);
    assert(vp_flight_modes_arm(&modes, &readiness, &failures) ==
           VP_RESULT_NOT_READY);
    assert((failures & VP_PREARM_FAIL_PARAMETERS) != 0U);
}

static void test_binding_failure_preserves_readiness(void)
{
    vp_parameters_t uninitialized = {0};
    vp_flight_readiness_t readiness = ready_snapshot();
    assert(vp_parameter_readiness_bind(&uninitialized, &readiness) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert(readiness.parameters_valid && readiness.esc_ready);
}

int main(void)
{
    test_registry_status_merges_into_readiness();
    test_binding_failure_preserves_readiness();
    return 0;
}
