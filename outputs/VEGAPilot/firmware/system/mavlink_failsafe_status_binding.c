#include "mavlink_failsafe_status_binding.h"

#include <stddef.h>

vp_result_t vp_mavlink_failsafe_status_observe_cycle(
    const vp_safety_cycle_output_t *cycle,
    vp_mavlink_failsafe_status_t *status)
{
    if (cycle == NULL || status == NULL) return VP_RESULT_INVALID_ARGUMENT;
    return vp_mavlink_failsafe_status_observe(status, &cycle->decision);
}
