#ifndef VEGAPILOT_SYSTEM_RTL_LANDING_RUNTIME_BINDING_H
#define VEGAPILOT_SYSTEM_RTL_LANDING_RUNTIME_BINDING_H

#include "landing_runtime_binding.h"
#include "../navigation/rtl_guidance.h"

typedef struct {
    vp_rtl_guidance_output_t rtl;
    vp_landing_runtime_output_t landing;
    bool landing_active;
    vp_result_t rtl_status;
    vp_result_t landing_status;
} vp_rtl_landing_runtime_output_t;

/* Run bounded RTL guidance and automatically start landing at its handoff. */
vp_result_t vp_rtl_landing_runtime_step(
    const vp_navigation_t *navigation,
    vp_rtl_guidance_t *rtl_guidance,
    vp_landing_guidance_t *landing_guidance,
    vp_position_controller_t *position_controller,
    vp_altitude_controller_t *altitude_controller,
    const vp_rtl_guidance_input_t *rtl_input,
    const vp_landing_guidance_input_t *landing_input,
    float ground_altitude_m,
    vp_failsafe_input_t *failsafe_input,
    vp_rtl_landing_runtime_output_t *out_output);

#endif /* VEGAPILOT_SYSTEM_RTL_LANDING_RUNTIME_BINDING_H */
