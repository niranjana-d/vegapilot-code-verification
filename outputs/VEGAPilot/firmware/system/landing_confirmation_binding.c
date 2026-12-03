#include "landing_confirmation_binding.h"

vp_result_t vp_landing_confirmation_bind_failsafe(
    const vp_landing_guidance_output_t *landing_output,
    vp_failsafe_input_t *failsafe_input)
{
    bool confirmed;

    if (landing_output == 0 || failsafe_input == 0)
        return VP_RESULT_INVALID_ARGUMENT;

    confirmed = landing_output->event == VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED &&
                landing_output->phase == VP_LANDING_PHASE_COMPLETE;
    failsafe_input->landing_confirmation_valid = confirmed;
    failsafe_input->landing_confirmed = confirmed;
    return VP_RESULT_OK;
}
