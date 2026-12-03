#ifndef VEGAPILOT_SYSTEM_LANDING_CONFIRMATION_BINDING_H
#define VEGAPILOT_SYSTEM_LANDING_CONFIRMATION_BINDING_H

#include "../failsafe/failsafe.h"
#include "../navigation/landing_guidance.h"

/*
 * Replace landing confirmation fields from one landing-guidance output.
 * Only the completed touchdown event is considered valid confirmation.
 */
vp_result_t vp_landing_confirmation_bind_failsafe(
    const vp_landing_guidance_output_t *landing_output,
    vp_failsafe_input_t *failsafe_input);

#endif /* VEGAPILOT_SYSTEM_LANDING_CONFIRMATION_BINDING_H */
