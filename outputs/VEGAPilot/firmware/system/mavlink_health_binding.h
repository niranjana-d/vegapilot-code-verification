#ifndef VEGAPILOT_MAVLINK_HEALTH_BINDING_H
#define VEGAPILOT_MAVLINK_HEALTH_BINDING_H

#include "../communication/mavlink/mavlink.h"
#include "../failsafe/failsafe.h"

/* Copy only received-heartbeat health into policy input. Local transport
 * errors and TX congestion are deliberately not represented as remote loss. */
vp_result_t vp_mavlink_link_status_bind_failsafe(
    const vp_mavlink_link_status_t *link_status,
    vp_failsafe_input_t *failsafe_input);

#endif /* VEGAPILOT_MAVLINK_HEALTH_BINDING_H */
