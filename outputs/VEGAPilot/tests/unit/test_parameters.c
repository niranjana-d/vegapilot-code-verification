#include <assert.h>
#include <stddef.h>

#include "parameters.h"

static void test_validation_and_armed_change_policy(void)
{
    const vp_parameter_definition_t definitions[] = {
        {1U, "max_tilt", VP_PARAMETER_TYPE_FLOAT32,
         {.float32 = 0.5f}, {.float32 = 0.1f}, {.float32 = 1.0f},
         true, false, true, VP_PARAMETER_RUNTIME_DISARMED_ONLY, NULL, NULL},
        {2U, "telemetry_rate", VP_PARAMETER_TYPE_UINT32,
         {.uint32 = 10U}, {.uint32 = 1U}, {.uint32 = 50U},
         true, false, false, VP_PARAMETER_RUNTIME_SAFE_WHILE_ARMED, NULL, NULL},
    };
    const vp_parameters_config_t config = {1U, 1000U};
    vp_parameters_t parameters;
    vp_parameter_typed_value_t value;
    vp_parameter_typed_value_t readback;

    assert(vp_parameters_initialize(&parameters, definitions, 2U, &config, NULL) ==
           VP_RESULT_OK);
    assert(vp_parameters_load(&parameters) == VP_RESULT_OK);
    value.type = VP_PARAMETER_TYPE_FLOAT32;
    value.value.float32 = 0.75f;
    assert(vp_parameters_set(&parameters, 1U, &value, true) == VP_RESULT_NOT_READY);
    assert(vp_parameters_get(&parameters, 1U, &readback) == VP_RESULT_OK);
    assert(readback.value.float32 == 0.5f);
    assert(vp_parameters_set(&parameters, 1U, &value, false) == VP_RESULT_OK);
    value.type = VP_PARAMETER_TYPE_UINT32;
    value.value.uint32 = 60U;
    assert(vp_parameters_set(&parameters, 2U, &value, true) ==
           VP_RESULT_DATA_INVALID);
    value.value.uint32 = 20U;
    assert(vp_parameters_set(&parameters, 2U, &value, true) == VP_RESULT_OK);
    assert(vp_parameters_get(&parameters, 2U, &readback) == VP_RESULT_OK);
    assert(readback.value.uint32 == 20U);
}

int main(void)
{
    test_validation_and_armed_change_policy();
    return 0;
}
