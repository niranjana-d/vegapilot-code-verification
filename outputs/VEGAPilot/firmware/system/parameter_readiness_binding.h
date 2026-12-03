#ifndef VEGAPILOT_PARAMETER_READINESS_BINDING_H
#define VEGAPILOT_PARAMETER_READINESS_BINDING_H

#include "../parameters/parameters.h"
#include "../flight_modes/flight_modes.h"

/* Merges registry validity into pre-arm readiness without changing any other
 * caller-owned readiness fields. */
vp_result_t vp_parameter_readiness_bind(
    const vp_parameters_t *parameters,
    vp_flight_readiness_t *in_out_readiness);

#endif /* VEGAPILOT_PARAMETER_READINESS_BINDING_H */
