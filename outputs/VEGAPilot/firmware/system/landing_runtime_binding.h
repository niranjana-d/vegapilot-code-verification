#ifndef VEGAPILOT_SYSTEM_LANDING_RUNTIME_BINDING_H
#define VEGAPILOT_SYSTEM_LANDING_RUNTIME_BINDING_H

#include "../navigation/landing_controller_binding.h"
#include "landing_confirmation_binding.h"

typedef struct {
    vp_landing_guidance_output_t guidance;
    vp_landing_controller_binding_output_t controllers;
} vp_landing_runtime_output_t;

/*
 * Advance one landing update as a transaction across guidance, controllers,
 * and failsafe confirmation. The caller then runs the regular safety cycle.
 */
vp_result_t vp_landing_runtime_step(
    vp_landing_guidance_t *guidance,
    vp_position_controller_t *position_controller,
    vp_altitude_controller_t *altitude_controller,
    const vp_landing_guidance_input_t *input,
    vp_failsafe_input_t *failsafe_input,
    vp_landing_runtime_output_t *out_output);

#endif /* VEGAPILOT_SYSTEM_LANDING_RUNTIME_BINDING_H */
