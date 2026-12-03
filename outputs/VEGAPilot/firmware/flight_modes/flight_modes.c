#include "flight_modes.h"

static uint32_t mode_failure_reasons(const vp_flight_mode_t mode,
                                     const vp_flight_readiness_t *readiness)
{
    uint32_t reasons = 0U;
    if (!readiness->attitude_valid) reasons |= VP_MODE_FAIL_ATTITUDE;
    if (!readiness->controllers_healthy) reasons |= VP_MODE_FAIL_CONTROLLERS;
    if (!readiness->actuator_healthy) reasons |= VP_MODE_FAIL_ACTUATOR;
    switch (mode) {
    case VP_FLIGHT_MODE_STABILIZE:
        if (!readiness->control_input_valid) reasons |= VP_MODE_FAIL_CONTROL_INPUT;
        break;
    case VP_FLIGHT_MODE_ALT_HOLD:
        if (!readiness->control_input_valid) reasons |= VP_MODE_FAIL_CONTROL_INPUT;
        if (!readiness->altitude_valid) reasons |= VP_MODE_FAIL_ALTITUDE;
        if (!readiness->vertical_state_valid) reasons |= VP_MODE_FAIL_VERTICAL_STATE;
        break;
    case VP_FLIGHT_MODE_POS_HOLD:
        if (!readiness->control_input_valid) reasons |= VP_MODE_FAIL_CONTROL_INPUT;
        if (!readiness->navigation_valid) reasons |= VP_MODE_FAIL_NAVIGATION;
        if (!readiness->ekf_position_valid) reasons |= VP_MODE_FAIL_EKF_POSITION;
        break;
    case VP_FLIGHT_MODE_AUTO_MISSION:
        if (!readiness->estimator_valid) reasons |= VP_MODE_FAIL_ESTIMATOR;
        if (!readiness->navigation_valid) reasons |= VP_MODE_FAIL_NAVIGATION;
        if (!readiness->home_valid) reasons |= VP_MODE_FAIL_HOME;
        if (!readiness->mission_committed) reasons |= VP_MODE_FAIL_MISSION;
        if (!readiness->mission_executor_ready)
            reasons |= VP_MODE_FAIL_MISSION_EXECUTOR;
        if (!readiness->timing_healthy) reasons |= VP_MODE_FAIL_TIMING;
        break;
    case VP_FLIGHT_MODE_RTL:
        if (!readiness->estimator_valid) reasons |= VP_MODE_FAIL_ESTIMATOR;
        if (!readiness->navigation_valid) reasons |= VP_MODE_FAIL_NAVIGATION;
        if (!readiness->home_valid) reasons |= VP_MODE_FAIL_HOME;
        if (!readiness->rtl_guidance_ready) reasons |= VP_MODE_FAIL_RTL_GUIDANCE;
        if (!readiness->timing_healthy) reasons |= VP_MODE_FAIL_TIMING;
        break;
    case VP_FLIGHT_MODE_LAND:
        if (!readiness->estimator_valid) reasons |= VP_MODE_FAIL_ESTIMATOR;
        if (!readiness->altitude_valid) reasons |= VP_MODE_FAIL_ALTITUDE;
        if (!readiness->vertical_state_valid) reasons |= VP_MODE_FAIL_VERTICAL_STATE;
        if (!readiness->land_guidance_ready) reasons |= VP_MODE_FAIL_LAND_GUIDANCE;
        if (!readiness->timing_healthy) reasons |= VP_MODE_FAIL_TIMING;
        break;
    default:
        return UINT32_MAX;
    }
    return reasons;
}

static uint32_t prearm_failure_reasons(const vp_flight_readiness_t *readiness)
{
    uint32_t reasons = 0U;
    if (!readiness->imu_healthy) reasons |= VP_PREARM_FAIL_IMU;
    if (!readiness->estimator_initialized)
        reasons |= VP_PREARM_FAIL_ESTIMATOR_INIT;
    if (!readiness->attitude_valid) reasons |= VP_PREARM_FAIL_ATTITUDE;
    if (!readiness->receiver_valid) reasons |= VP_PREARM_FAIL_RECEIVER;
    if (!readiness->receiver_fresh) reasons |= VP_PREARM_FAIL_RECEIVER_STALE;
    if (!readiness->battery_valid) reasons |= VP_PREARM_FAIL_BATTERY;
    if (!readiness->actuator_healthy) reasons |= VP_PREARM_FAIL_ACTUATOR;
    if (!readiness->esc_ready) reasons |= VP_PREARM_FAIL_ESC;
    if (!readiness->parameters_valid) reasons |= VP_PREARM_FAIL_PARAMETERS;
    if (readiness->critical_failsafe_active)
        reasons |= VP_PREARM_FAIL_CRITICAL_FAILSAFE;
    if (!readiness->timing_healthy) reasons |= VP_PREARM_FAIL_TIMING;
    return reasons;
}

static bool manual_inputs_allowed(const vp_flight_mode_t mode)
{
    return mode == VP_FLIGHT_MODE_STABILIZE ||
           mode == VP_FLIGHT_MODE_ALT_HOLD ||
           mode == VP_FLIGHT_MODE_POS_HOLD;
}

vp_result_t vp_flight_modes_initialize(vp_flight_modes_t *out_modes)
{
    if (out_modes == 0) return VP_RESULT_INVALID_ARGUMENT;
    out_modes->safety_state = VP_VEHICLE_DISARMED;
    out_modes->flight_mode = VP_FLIGHT_MODE_STABILIZE;
    return VP_RESULT_OK;
}

vp_result_t vp_flight_modes_select(
    vp_flight_modes_t *modes,
    const vp_flight_mode_t requested_mode,
    const vp_flight_readiness_t *readiness,
    vp_flight_mode_transition_t *out_transition)
{
    vp_flight_mode_transition_t transition = {0};
    if (modes == 0 || readiness == 0 || out_transition == 0 ||
        (int32_t)modes->flight_mode < 0 ||
        modes->flight_mode >= VP_FLIGHT_MODE_COUNT ||
        (int32_t)modes->safety_state < 0 ||
        modes->safety_state > VP_VEHICLE_ARMED ||
        (int32_t)requested_mode < 0 ||
        requested_mode >= VP_FLIGHT_MODE_COUNT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    transition.previous_mode = modes->flight_mode;
    transition.requested_mode = requested_mode;
    transition.current_mode = modes->flight_mode;
    transition.not_ready_reasons = mode_failure_reasons(requested_mode,
                                                       readiness);
    if (transition.not_ready_reasons != 0U) {
        *out_transition = transition;
        return VP_RESULT_NOT_READY;
    }
    transition.current_mode = requested_mode;
    transition.mode_changed = requested_mode != modes->flight_mode;
    transition.capture_altitude_on_entry =
        transition.mode_changed && requested_mode == VP_FLIGHT_MODE_ALT_HOLD;
    transition.capture_position_on_entry =
        transition.mode_changed && requested_mode == VP_FLIGHT_MODE_POS_HOLD;
    transition.initialize_position_controller =
        transition.capture_position_on_entry;
    transition.initialize_velocity_controller =
        transition.capture_position_on_entry;
    modes->flight_mode = requested_mode;
    *out_transition = transition;
    return VP_RESULT_OK;
}

vp_result_t vp_flight_modes_arm(
    vp_flight_modes_t *modes,
    const vp_flight_readiness_t *readiness,
    uint32_t *out_failure_reasons)
{
    uint32_t reasons;
    if (modes == 0 || readiness == 0 || out_failure_reasons == 0 ||
        (int32_t)modes->safety_state < 0 ||
        modes->safety_state > VP_VEHICLE_ARMED ||
        (int32_t)modes->flight_mode < 0 ||
        modes->flight_mode >= VP_FLIGHT_MODE_COUNT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (modes->safety_state != VP_VEHICLE_DISARMED) {
        *out_failure_reasons = 0U;
        return VP_RESULT_NOT_READY;
    }
    reasons = prearm_failure_reasons(readiness) |
              mode_failure_reasons(modes->flight_mode, readiness);
    *out_failure_reasons = reasons;
    if (reasons != 0U) {
        return VP_RESULT_NOT_READY;
    }
    modes->safety_state = VP_VEHICLE_ARMED;
    return VP_RESULT_OK;
}

vp_result_t vp_flight_modes_disarm(vp_flight_modes_t *modes)
{
    if (modes == 0) return VP_RESULT_INVALID_ARGUMENT;
    modes->safety_state = VP_VEHICLE_DISARMED;
    return VP_RESULT_OK;
}

vp_result_t vp_flight_modes_get_status(
    const vp_flight_modes_t *modes,
    const vp_flight_readiness_t *readiness,
    vp_flight_mode_status_t *out_status)
{
    vp_flight_mode_status_t status;
    if (modes == 0 || readiness == 0 || out_status == 0 ||
        (int32_t)modes->safety_state < 0 ||
        modes->safety_state > VP_VEHICLE_ARMED ||
        (int32_t)modes->flight_mode < 0 ||
        modes->flight_mode >= VP_FLIGHT_MODE_COUNT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    status.safety_state = modes->safety_state;
    status.flight_mode = modes->flight_mode;
    status.not_ready_reasons = mode_failure_reasons(modes->flight_mode,
                                                    readiness);
    if (modes->safety_state == VP_VEHICLE_DISARMED) {
        status.not_ready_reasons |= prearm_failure_reasons(readiness);
    }
    status.mode_ready = mode_failure_reasons(modes->flight_mode, readiness) == 0U;
    status.armable = modes->safety_state == VP_VEHICLE_DISARMED &&
                     status.not_ready_reasons == 0U;
    status.mode_exit_required = modes->safety_state == VP_VEHICLE_ARMED &&
                                !status.mode_ready;
    status.manual_inputs_allowed = manual_inputs_allowed(modes->flight_mode);
    *out_status = status;
    return VP_RESULT_OK;
}
