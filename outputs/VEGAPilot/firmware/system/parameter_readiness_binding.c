#include "parameter_readiness_binding.h"

vp_result_t vp_parameter_readiness_bind(
    const vp_parameters_t *parameters,
    vp_flight_readiness_t *in_out_readiness)
{
    vp_parameters_status_t status;
    vp_result_t result;

    if (parameters == NULL || in_out_readiness == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    result = vp_parameters_get_status(parameters, &status);
    if (result != VP_RESULT_OK) return result;
    in_out_readiness->parameters_valid = status.parameters_valid &&
        !status.safety_critical_invalid;
    return VP_RESULT_OK;
}
