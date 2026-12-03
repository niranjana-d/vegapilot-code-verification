#ifndef VEGAPILOT_MAVLINK_FAILSAFE_STATUS_BINDING_H
#define VEGAPILOT_MAVLINK_FAILSAFE_STATUS_BINDING_H

#include "safety_cycle.h"
#include "../communication/mavlink/mavlink_failsafe_status.h"

/* Forward one completed safety-cycle decision into the bounded GCS outbox. */
vp_result_t vp_mavlink_failsafe_status_observe_cycle(
    const vp_safety_cycle_output_t *cycle,
    vp_mavlink_failsafe_status_t *status);

#endif
