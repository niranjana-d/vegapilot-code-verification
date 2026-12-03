#include "failsafe.h"

static bool valid_mode(const vp_flight_mode_t mode)
{
    return (int32_t)mode >= 0 && mode < VP_FLIGHT_MODE_COUNT;
}

static bool valid_safety_state(const vp_vehicle_safety_state_t state)
{
    return (int32_t)state >= 0 && state <= VP_VEHICLE_ARMED;
}

static bool land_available(const vp_failsafe_input_t *input)
{
    return input->land_guidance_ready && input->altitude_valid &&
           input->attitude_valid && input->controllers_healthy &&
           input->actuator_healthy;
}

static bool rtl_available(const vp_failsafe_input_t *input)
{
    return input->rtl_guidance_ready && input->position_valid &&
           input->home_valid && input->attitude_valid &&
           input->controllers_healthy && input->actuator_healthy;
}

static bool stabilize_available(const vp_failsafe_input_t *input)
{
    return input->attitude_valid && input->receiver_healthy &&
           input->control_input_valid && input->controllers_healthy &&
           input->actuator_healthy;
}

static uint32_t active_reasons(const vp_failsafe_input_t *input,
                               const vp_failsafe_config_t *config)
{
    uint32_t reasons = 0U;
    const bool communication_lost = !input->communication_heartbeat_valid ||
        !input->communication_age_valid ||
        input->communication_loss_detected ||
        input->communication_age_us >= config->communication_timeout_us;

    if (input->critical_control_failure) reasons |= VP_FAILSAFE_REASON_CRITICAL_CONTROL;
    if (input->emergency_landing_requested)
        reasons |= VP_FAILSAFE_REASON_EMERGENCY_LANDING;
    if (!input->estimator_valid) reasons |= VP_FAILSAFE_REASON_ESTIMATOR;
    if (!input->gnss_valid) reasons |= VP_FAILSAFE_REASON_GNSS;
    if (input->battery_state == VP_FAILSAFE_BATTERY_WARNING)
        reasons |= VP_FAILSAFE_REASON_BATTERY_WARNING;
    if (input->battery_state == VP_FAILSAFE_BATTERY_CRITICAL)
        reasons |= VP_FAILSAFE_REASON_BATTERY_CRITICAL;
    if (input->battery_state == VP_FAILSAFE_BATTERY_UNKNOWN)
        reasons |= VP_FAILSAFE_REASON_BATTERY_INVALID;
    if (input->flight.flight_mode == VP_FLIGHT_MODE_AUTO_MISSION &&
        communication_lost) reasons |= VP_FAILSAFE_REASON_COMMUNICATION;
    if (!input->receiver_healthy) reasons |= VP_FAILSAFE_REASON_RECEIVER;
    if (input->mission_abort_requested) reasons |= VP_FAILSAFE_REASON_MISSION_ABORT;
    if (input->noncritical_fault) reasons |= VP_FAILSAFE_REASON_NONCRITICAL;
    if (input->flight.mode_exit_required) reasons |= VP_FAILSAFE_REASON_MODE_NOT_READY;
    return reasons;
}

static vp_failsafe_decision_t base_decision(const uint32_t reasons)
{
    vp_failsafe_decision_t decision = {0};
    decision.action = VP_FAILSAFE_ACTION_CONTINUE;
    decision.target_mode = VP_FLIGHT_MODE_STABILIZE;
    decision.active_reasons = reasons;
    return decision;
}

static void set_mode_decision(vp_failsafe_decision_t *decision,
                              const vp_failsafe_input_t *input,
                              const vp_flight_mode_t target,
                              const vp_failsafe_priority_t priority,
                              const uint32_t reason,
                              const bool abort_mission)
{
    decision->action = abort_mission
        ? VP_FAILSAFE_ACTION_ABORT_MISSION_AND_REQUEST_MODE
        : VP_FAILSAFE_ACTION_REQUEST_MODE;
    decision->priority = priority;
    decision->selected_reason = reason;
    decision->target_mode = target;
    decision->has_target_mode = target != input->flight.flight_mode;
    if (!decision->has_target_mode && !abort_mission) {
        decision->action = VP_FAILSAFE_ACTION_CONTINUE;
    }
    decision->mission_abort_required = abort_mission;
}

static void set_land_or_unresolved(vp_failsafe_decision_t *decision,
                                   const vp_failsafe_input_t *input,
                                   const vp_failsafe_priority_t priority,
                                   const uint32_t reason,
                                   const bool abort_mission)
{
    if (land_available(input)) {
        set_mode_decision(decision, input, VP_FLIGHT_MODE_LAND, priority,
                          reason, abort_mission);
    } else {
        decision->action = VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE;
        decision->priority = priority;
        decision->selected_reason = reason;
        decision->mission_abort_required = abort_mission;
    }
}

static void route_rtl_or_land(vp_failsafe_decision_t *decision,
                              const vp_failsafe_input_t *input,
                              const vp_failsafe_priority_t priority,
                              const uint32_t reason,
                              const bool abort_mission)
{
    if (rtl_available(input)) {
        set_mode_decision(decision, input, VP_FLIGHT_MODE_RTL, priority,
                          reason, abort_mission);
    } else {
        set_land_or_unresolved(decision, input, priority, reason,
                               abort_mission);
    }
}

vp_result_t vp_failsafe_initialize(const vp_failsafe_config_t *config,
                                   vp_failsafe_t *out_failsafe)
{
    if (config == 0 || out_failsafe == 0 ||
        config->communication_timeout_min_us == 0U ||
        config->communication_timeout_min_us > config->communication_timeout_us ||
        config->communication_timeout_us > config->communication_timeout_max_us) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    out_failsafe->config = *config;
    out_failsafe->critical_latched = false;
    out_failsafe->latched_decision = (vp_failsafe_decision_t){0};
    return VP_RESULT_OK;
}

vp_result_t vp_failsafe_evaluate(vp_failsafe_t *failsafe,
                                 const vp_failsafe_input_t *input,
                                 vp_failsafe_decision_t *out_decision)
{
    vp_failsafe_decision_t decision;
    const bool armed = input != 0 &&
                       input->flight.safety_state == VP_VEHICLE_ARMED;
    const bool receiver_lost = input != 0 && !input->receiver_healthy;
    const uint32_t reasons = (input != 0 && failsafe != 0)
        ? active_reasons(input, &failsafe->config) : 0U;

    if (failsafe == 0 || input == 0 || out_decision == 0 ||
        !valid_safety_state(input->flight.safety_state) ||
        !valid_mode(input->flight.flight_mode) ||
        (int32_t)input->battery_state < 0 ||
        input->battery_state > VP_FAILSAFE_BATTERY_CRITICAL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (input->flight.flight_mode == VP_FLIGHT_MODE_LAND && armed &&
        input->landing_confirmation_valid && input->landing_confirmed) {
        decision = base_decision(reasons);
        decision.action = VP_FAILSAFE_ACTION_DISARM_LANDED;
        decision.priority = VP_FAILSAFE_PRIORITY_NONE;
        decision.selected_reason = 0U;
        decision.disarm_required = true;
        decision.block_mode_commands = true;
        *out_decision = decision;
        return VP_RESULT_OK;
    }
    if (failsafe->critical_latched) {
        decision = failsafe->latched_decision;
        if (!armed) {
            decision.action = VP_FAILSAFE_ACTION_INHIBIT_ARM;
            decision.has_target_mode = false;
            decision.disarm_required = false;
            decision.block_mode_commands = true;
        }
        *out_decision = decision;
        return VP_RESULT_OK;
    }

    decision = base_decision(reasons);
    if (!armed) {
        if (!input->flight.armable || input->critical_control_failure ||
            input->emergency_landing_requested ||
            input->battery_state == VP_FAILSAFE_BATTERY_CRITICAL ||
            input->battery_state == VP_FAILSAFE_BATTERY_UNKNOWN) {
            decision.action = VP_FAILSAFE_ACTION_INHIBIT_ARM;
            decision.priority = (input->critical_control_failure ||
                                 input->emergency_landing_requested)
                ? VP_FAILSAFE_PRIORITY_CRITICAL_CONTROL
                : VP_FAILSAFE_PRIORITY_NONCRITICAL;
            if (input->critical_control_failure) {
                decision.selected_reason =
                    VP_FAILSAFE_REASON_CRITICAL_CONTROL;
            } else if (input->emergency_landing_requested) {
                decision.selected_reason =
                    VP_FAILSAFE_REASON_EMERGENCY_LANDING;
            } else if (input->battery_state == VP_FAILSAFE_BATTERY_UNKNOWN) {
                decision.selected_reason = VP_FAILSAFE_REASON_BATTERY_INVALID;
            } else if (input->battery_state ==
                       VP_FAILSAFE_BATTERY_CRITICAL) {
                decision.selected_reason = VP_FAILSAFE_REASON_BATTERY_CRITICAL;
            } else {
                decision.selected_reason = VP_FAILSAFE_REASON_MODE_NOT_READY;
            }
            decision.critical_latched = input->critical_control_failure ||
                input->emergency_landing_requested ||
                input->battery_state == VP_FAILSAFE_BATTERY_CRITICAL ||
                input->battery_state == VP_FAILSAFE_BATTERY_UNKNOWN;
        } else if (input->battery_state == VP_FAILSAFE_BATTERY_WARNING ||
                   input->noncritical_fault) {
            decision.action = VP_FAILSAFE_ACTION_REPORT_WARNING;
            decision.priority = input->battery_state == VP_FAILSAFE_BATTERY_WARNING
                ? VP_FAILSAFE_PRIORITY_BATTERY
                : VP_FAILSAFE_PRIORITY_NONCRITICAL;
            decision.selected_reason = input->battery_state == VP_FAILSAFE_BATTERY_WARNING
                ? VP_FAILSAFE_REASON_BATTERY_WARNING
                : VP_FAILSAFE_REASON_NONCRITICAL;
        }
        *out_decision = decision;
        if (decision.critical_latched) {
            failsafe->critical_latched = true;
            decision.block_mode_commands = true;
            failsafe->latched_decision = decision;
            *out_decision = decision;
        }
        return VP_RESULT_OK;
    }

    if (input->critical_control_failure) {
        set_land_or_unresolved(&decision, input,
                               VP_FAILSAFE_PRIORITY_CRITICAL_CONTROL,
                               VP_FAILSAFE_REASON_CRITICAL_CONTROL, false);
        decision.critical_latched = true;
    } else if (input->emergency_landing_requested) {
        set_land_or_unresolved(
            &decision, input, VP_FAILSAFE_PRIORITY_CRITICAL_CONTROL,
            VP_FAILSAFE_REASON_EMERGENCY_LANDING,
            input->flight.flight_mode == VP_FLIGHT_MODE_AUTO_MISSION);
        decision.critical_latched = true;
    } else if (!input->estimator_valid) {
        if (!input->gnss_valid && receiver_lost) {
            set_land_or_unresolved(&decision, input,
                                   VP_FAILSAFE_PRIORITY_ESTIMATOR,
                                   VP_FAILSAFE_REASON_ESTIMATOR |
                                       VP_FAILSAFE_REASON_GNSS |
                                       VP_FAILSAFE_REASON_RECEIVER,
                                   input->flight.flight_mode ==
                                       VP_FLIGHT_MODE_AUTO_MISSION);
        } else if (input->flight.flight_mode == VP_FLIGHT_MODE_POS_HOLD &&
            stabilize_available(input)) {
            set_mode_decision(&decision, input, VP_FLIGHT_MODE_STABILIZE,
                              VP_FAILSAFE_PRIORITY_ESTIMATOR,
                              VP_FAILSAFE_REASON_ESTIMATOR, false);
        } else if (input->flight.flight_mode == VP_FLIGHT_MODE_AUTO_MISSION) {
            route_rtl_or_land(&decision, input,
                              VP_FAILSAFE_PRIORITY_ESTIMATOR,
                              VP_FAILSAFE_REASON_ESTIMATOR, true);
        } else {
            set_land_or_unresolved(&decision, input,
                                   VP_FAILSAFE_PRIORITY_ESTIMATOR,
                                   VP_FAILSAFE_REASON_ESTIMATOR,
                                   input->flight.flight_mode ==
                                       VP_FLIGHT_MODE_AUTO_MISSION);
        }
        decision.critical_latched = true;
    } else if (!input->gnss_valid) {
        if (input->flight.mode_exit_required) {
            if (input->flight.flight_mode == VP_FLIGHT_MODE_POS_HOLD &&
                stabilize_available(input)) {
                set_mode_decision(&decision, input, VP_FLIGHT_MODE_STABILIZE,
                                  VP_FAILSAFE_PRIORITY_GNSS,
                                  VP_FAILSAFE_REASON_GNSS |
                                      VP_FAILSAFE_REASON_MODE_NOT_READY,
                                  false);
            } else if (input->flight.flight_mode == VP_FLIGHT_MODE_AUTO_MISSION) {
                route_rtl_or_land(&decision, input,
                                  VP_FAILSAFE_PRIORITY_GNSS,
                                  VP_FAILSAFE_REASON_GNSS |
                                      VP_FAILSAFE_REASON_MODE_NOT_READY,
                                  true);
            } else {
                set_land_or_unresolved(&decision, input,
                                       VP_FAILSAFE_PRIORITY_GNSS,
                                       VP_FAILSAFE_REASON_GNSS |
                                           VP_FAILSAFE_REASON_MODE_NOT_READY,
                                       false);
            }
        } else if (input->flight.flight_mode == VP_FLIGHT_MODE_STABILIZE &&
                   stabilize_available(input)) {
            decision.selected_reason = VP_FAILSAFE_REASON_GNSS;
            decision.priority = VP_FAILSAFE_PRIORITY_GNSS;
        } else if (input->flight.flight_mode == VP_FLIGHT_MODE_ALT_HOLD &&
                   input->altitude_valid && input->vertical_state_valid) {
            decision.selected_reason = VP_FAILSAFE_REASON_GNSS;
            decision.priority = VP_FAILSAFE_PRIORITY_GNSS;
        } else if (input->flight.flight_mode == VP_FLIGHT_MODE_POS_HOLD &&
                   stabilize_available(input)) {
            set_mode_decision(&decision, input, VP_FLIGHT_MODE_STABILIZE,
                              VP_FAILSAFE_PRIORITY_GNSS,
                              VP_FAILSAFE_REASON_GNSS, false);
        } else if (input->flight.flight_mode == VP_FLIGHT_MODE_AUTO_MISSION) {
            route_rtl_or_land(&decision, input, VP_FAILSAFE_PRIORITY_GNSS,
                              VP_FAILSAFE_REASON_GNSS, true);
        } else if (input->flight.flight_mode == VP_FLIGHT_MODE_RTL) {
            set_land_or_unresolved(&decision, input,
                                   VP_FAILSAFE_PRIORITY_GNSS,
                                   VP_FAILSAFE_REASON_GNSS, false);
        } else if (input->flight.flight_mode != VP_FLIGHT_MODE_LAND) {
            set_land_or_unresolved(&decision, input,
                                   VP_FAILSAFE_PRIORITY_GNSS,
                                   VP_FAILSAFE_REASON_GNSS, false);
        } else {
            decision.selected_reason = VP_FAILSAFE_REASON_GNSS;
            decision.priority = VP_FAILSAFE_PRIORITY_GNSS;
        }
    } else if (input->battery_state == VP_FAILSAFE_BATTERY_CRITICAL) {
        if (input->flight.flight_mode == VP_FLIGHT_MODE_RTL ||
            input->flight.flight_mode == VP_FLIGHT_MODE_LAND) {
            set_land_or_unresolved(&decision, input,
                                   VP_FAILSAFE_PRIORITY_BATTERY,
                                   VP_FAILSAFE_REASON_BATTERY_CRITICAL, false);
        } else {
            route_rtl_or_land(&decision, input, VP_FAILSAFE_PRIORITY_BATTERY,
                              VP_FAILSAFE_REASON_BATTERY_CRITICAL, false);
        }
        decision.critical_latched = true;
    } else if (input->battery_state == VP_FAILSAFE_BATTERY_UNKNOWN) {
        set_land_or_unresolved(&decision, input,
                               VP_FAILSAFE_PRIORITY_BATTERY,
                               VP_FAILSAFE_REASON_BATTERY_INVALID, false);
        decision.critical_latched = true;
    } else if (input->flight.flight_mode == VP_FLIGHT_MODE_AUTO_MISSION &&
               reasons & VP_FAILSAFE_REASON_COMMUNICATION) {
        const bool continue_mission =
            failsafe->config.continue_auto_mission_until_timeout &&
            input->communication_loss_detected &&
            input->communication_heartbeat_valid &&
            input->communication_age_valid &&
            input->communication_age_us <
                failsafe->config.communication_timeout_us;
        if (continue_mission) {
            decision.action = VP_FAILSAFE_ACTION_REPORT_WARNING;
            decision.priority = VP_FAILSAFE_PRIORITY_COMMUNICATION;
            decision.selected_reason = VP_FAILSAFE_REASON_COMMUNICATION;
        } else {
            route_rtl_or_land(&decision, input,
                              VP_FAILSAFE_PRIORITY_COMMUNICATION,
                              VP_FAILSAFE_REASON_COMMUNICATION, true);
        }
    } else if (receiver_lost &&
               input->flight.flight_mode != VP_FLIGHT_MODE_LAND) {
        route_rtl_or_land(&decision, input,
                          VP_FAILSAFE_PRIORITY_COMMUNICATION,
                          VP_FAILSAFE_REASON_RECEIVER, false);
    } else if (input->mission_abort_requested &&
               input->flight.flight_mode == VP_FLIGHT_MODE_AUTO_MISSION) {
        route_rtl_or_land(&decision, input, VP_FAILSAFE_PRIORITY_MISSION,
                          VP_FAILSAFE_REASON_MISSION_ABORT, true);
    } else if (input->flight.mode_exit_required) {
        if (input->flight.flight_mode == VP_FLIGHT_MODE_AUTO_MISSION) {
            route_rtl_or_land(&decision, input,
                              VP_FAILSAFE_PRIORITY_ESTIMATOR,
                              VP_FAILSAFE_REASON_MODE_NOT_READY, true);
        } else if (input->flight.flight_mode == VP_FLIGHT_MODE_POS_HOLD &&
                   stabilize_available(input)) {
            set_mode_decision(&decision, input, VP_FLIGHT_MODE_STABILIZE,
                              VP_FAILSAFE_PRIORITY_ESTIMATOR,
                              VP_FAILSAFE_REASON_MODE_NOT_READY, false);
        } else if (input->flight.flight_mode == VP_FLIGHT_MODE_RTL) {
            set_land_or_unresolved(&decision, input,
                                   VP_FAILSAFE_PRIORITY_ESTIMATOR,
                                   VP_FAILSAFE_REASON_MODE_NOT_READY, false);
        } else if (input->flight.flight_mode != VP_FLIGHT_MODE_LAND) {
            set_land_or_unresolved(&decision, input,
                                   VP_FAILSAFE_PRIORITY_ESTIMATOR,
                                   VP_FAILSAFE_REASON_MODE_NOT_READY, false);
        }
    } else if (input->battery_state == VP_FAILSAFE_BATTERY_WARNING) {
        decision.action = VP_FAILSAFE_ACTION_REPORT_WARNING;
        decision.priority = VP_FAILSAFE_PRIORITY_BATTERY;
        decision.selected_reason = VP_FAILSAFE_REASON_BATTERY_WARNING;
    } else if (input->noncritical_fault) {
        decision.action = VP_FAILSAFE_ACTION_REPORT_WARNING;
        decision.priority = VP_FAILSAFE_PRIORITY_NONCRITICAL;
        decision.selected_reason = VP_FAILSAFE_REASON_NONCRITICAL;
    }

    if (decision.action == VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE) {
        decision.critical_latched = true;
    }
    if (decision.critical_latched) {
        decision.block_mode_commands = true;
        failsafe->critical_latched = true;
        failsafe->latched_decision = decision;
    }
    *out_decision = decision;
    return VP_RESULT_OK;
}

vp_result_t vp_failsafe_clear_critical(
    vp_failsafe_t *failsafe,
    const vp_failsafe_recovery_t *recovery)
{
    if (failsafe == 0 || recovery == 0) return VP_RESULT_INVALID_ARGUMENT;
    if (!failsafe->critical_latched) return VP_RESULT_NOT_READY;
    if (!recovery->disarmed || !recovery->sensors_healthy ||
        !recovery->estimator_healthy || !recovery->control_authority_healthy ||
        !recovery->safety_conditions_valid ||
        !recovery->no_critical_source_active) {
        return VP_RESULT_NOT_READY;
    }
    failsafe->critical_latched = false;
    failsafe->latched_decision = (vp_failsafe_decision_t){0};
    return VP_RESULT_OK;
}
