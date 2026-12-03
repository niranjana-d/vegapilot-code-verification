#ifndef VEGAPILOT_FAILSAFE_LOGGING_BINDING_H
#define VEGAPILOT_FAILSAFE_LOGGING_BINDING_H

#include "safety_cycle.h"
#include "../logging/logging.h"

#define VP_FAILSAFE_LOG_EVENT_ID 0xF501U
#define VP_FAILSAFE_LOG_SCHEMA_VERSION 1U
#define VP_FAILSAFE_LOG_PAYLOAD_LENGTH 13U

typedef struct {
    vp_logging_t *logging;
    vp_failsafe_decision_t last_decision;
    uint64_t last_timestamp_us;
    bool has_last_decision;
    bool timestamp_valid;
} vp_failsafe_logging_binding_t;

vp_result_t vp_failsafe_logging_binding_initialize(
    vp_failsafe_logging_binding_t *binding,
    vp_logging_t *logging);

/* Queue one safety-priority record when the policy decision changes. */
vp_result_t vp_failsafe_logging_binding_observe_cycle(
    vp_failsafe_logging_binding_t *binding,
    const vp_safety_cycle_output_t *cycle,
    uint64_t now_us);

#endif
