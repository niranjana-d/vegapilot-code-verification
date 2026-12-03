#include "receiver_health_binding.h"

vp_result_t vp_receiver_health_bind_snapshot(
    const vp_receiver_health_snapshot_t *snapshot,
    vp_flight_readiness_t *out_readiness,
    vp_failsafe_input_t *out_failsafe_input)
{
    if (snapshot == 0 || out_readiness == 0 || out_failsafe_input == 0)
        return VP_RESULT_INVALID_ARGUMENT;

    out_readiness->receiver_valid = snapshot->receiver_valid;
    out_readiness->receiver_fresh = snapshot->receiver_fresh;
    out_readiness->control_input_valid = snapshot->control_input_valid;
    out_failsafe_input->receiver_healthy = snapshot->receiver_healthy;
    out_failsafe_input->control_input_valid = snapshot->control_input_valid;
    return VP_RESULT_OK;
}

vp_result_t vp_receiver_health_evaluate_policy(
    const vp_receiver_health_snapshot_t *snapshot,
    const vp_flight_modes_t *modes,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_failsafe_t *failsafe,
    vp_flight_readiness_t *out_readiness,
    vp_failsafe_input_t *out_failsafe_input,
    vp_failsafe_decision_t *out_decision)
{
    vp_flight_readiness_t readiness;
    vp_failsafe_input_t failsafe_input;
    vp_failsafe_t failsafe_candidate;
    vp_failsafe_decision_t decision;
    vp_result_t result;

    if (snapshot == 0 || modes == 0 || base_readiness == 0 ||
        base_failsafe_input == 0 || failsafe == 0 || out_readiness == 0 ||
        out_failsafe_input == 0 || out_decision == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    readiness = *base_readiness;
    failsafe_input = *base_failsafe_input;
    failsafe_candidate = *failsafe;
    readiness.critical_failsafe_active = readiness.critical_failsafe_active ||
                                          failsafe_candidate.critical_latched;
    result = vp_receiver_health_bind_snapshot(snapshot, &readiness,
                                              &failsafe_input);
    if (result != VP_RESULT_OK) return result;
    result = vp_flight_modes_get_status(modes, &readiness,
                                        &failsafe_input.flight);
    if (result != VP_RESULT_OK) return result;
    result = vp_failsafe_evaluate(&failsafe_candidate, &failsafe_input,
                                  &decision);
    if (result != VP_RESULT_OK) return result;

    if (!readiness.critical_failsafe_active &&
        failsafe_candidate.critical_latched) {
        readiness.critical_failsafe_active = true;
        result = vp_flight_modes_get_status(modes, &readiness,
                                            &failsafe_input.flight);
        if (result != VP_RESULT_OK) return result;
    }

    *out_readiness = readiness;
    *out_failsafe_input = failsafe_input;
    *out_decision = decision;
    *failsafe = failsafe_candidate;
    return VP_RESULT_OK;
}
