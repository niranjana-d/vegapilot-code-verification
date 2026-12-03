#include <assert.h>
#include <string.h>

#include "../../firmware/system/mavlink_failsafe_status_binding.h"

static vp_result_t status_crc(void *context, uint32_t message_id,
                              uint8_t *out_crc_extra)
{
    (void)context;
    if (out_crc_extra == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (message_id != VP_MAVLINK_MSG_ID_STATUSTEXT) return VP_RESULT_UNSUPPORTED;
    *out_crc_extra = 83U;
    return VP_RESULT_OK;
}

int main(void)
{
    const vp_mavlink_identity_t identity = {1U, 1U, 255U, 190U, 2U};
    vp_mavlink_tx_queue_t queue;
    vp_mavlink_failsafe_status_t status;
    vp_safety_cycle_output_t cycle;

    vp_mavlink_tx_queue_initialize(&queue);
    memset(&cycle, 0, sizeof(cycle));
    assert(vp_mavlink_failsafe_status_initialize(&status, &queue, &identity,
        status_crc, NULL) == VP_RESULT_OK);
    assert(vp_mavlink_failsafe_status_observe_cycle(NULL, &status) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert(vp_mavlink_failsafe_status_observe_cycle(&cycle, NULL) ==
           VP_RESULT_INVALID_ARGUMENT);
    cycle.decision.action = VP_FAILSAFE_ACTION_REQUEST_MODE;
    cycle.decision.selected_reason = VP_FAILSAFE_REASON_GNSS;
    cycle.decision.active_reasons = VP_FAILSAFE_REASON_GNSS;
    cycle.decision.has_target_mode = true;
    cycle.decision.target_mode = VP_FLIGHT_MODE_RTL;
    assert(vp_mavlink_failsafe_status_observe_cycle(&cycle, &status) ==
           VP_RESULT_OK);
    assert(status.count == 1U);
    assert(vp_mavlink_failsafe_status_observe_cycle(&cycle, &status) ==
           VP_RESULT_NOT_READY);
    return 0;
}
