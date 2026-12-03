#include "mavlink_health_binding.h"

#include <stddef.h>

vp_result_t vp_mavlink_link_status_bind_failsafe(
    const vp_mavlink_link_status_t *link_status,
    vp_failsafe_input_t *failsafe_input)
{
    if (link_status == NULL || failsafe_input == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    failsafe_input->communication_heartbeat_valid =
        link_status->heartbeat_age_valid;
    failsafe_input->communication_age_valid = link_status->heartbeat_age_valid;
    failsafe_input->communication_age_us = link_status->heartbeat_age_valid
        ? link_status->heartbeat_age_us : 0U;
    return VP_RESULT_OK;
}
