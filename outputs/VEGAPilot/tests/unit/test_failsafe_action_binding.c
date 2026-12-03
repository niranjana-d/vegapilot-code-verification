#include <assert.h>

#include "failsafe_action_binding.h"

static vp_flight_readiness_t ready_snapshot(void)
{
    vp_flight_readiness_t readiness = {0};
    readiness.imu_healthy = true;
    readiness.estimator_initialized = true;
    readiness.estimator_valid = true;
    readiness.attitude_valid = true;
    readiness.receiver_valid = true;
    readiness.receiver_fresh = true;
    readiness.control_input_valid = true;
    readiness.battery_valid = true;
    readiness.altitude_valid = true;
    readiness.vertical_state_valid = true;
    readiness.navigation_valid = true;
    readiness.ekf_position_valid = true;
    readiness.home_valid = true;
    readiness.mission_committed = true;
    readiness.mission_executor_ready = true;
    readiness.rtl_guidance_ready = true;
    readiness.land_guidance_ready = true;
    readiness.controllers_healthy = true;
    readiness.actuator_healthy = true;
    readiness.esc_ready = true;
    readiness.parameters_valid = true;
    readiness.timing_healthy = true;
    return readiness;
}

static vp_altitude_mode_runtime_config_t runtime_config(void)
{
    vp_altitude_mode_runtime_config_t config = {0};
    config.controller.altitude.kp = 1.0f;
    config.controller.altitude.minimum_dt_s = 0.001f;
    config.controller.altitude.maximum_dt_s = 0.1f;
    config.controller.altitude.integrator_minimum = -1.0f;
    config.controller.altitude.integrator_maximum = 1.0f;
    config.controller.vertical_velocity.kp = 1.0f;
    config.controller.vertical_velocity.minimum_dt_s = 0.001f;
    config.controller.vertical_velocity.maximum_dt_s = 0.1f;
    config.controller.vertical_velocity.integrator_minimum = -1.0f;
    config.controller.vertical_velocity.integrator_maximum = 1.0f;
    config.controller.maximum_vertical_velocity_m_s = 2.0f;
    config.controller.maximum_vertical_acceleration_m_s2 = 3.0f;
    config.setpoint.maximum_climb_rate_m_s = 2.0f;
    config.setpoint.command_deadband = 0.1f;
    config.setpoint.minimum_altitude_m = 0.0f;
    config.setpoint.maximum_altitude_m = 50.0f;
    config.setpoint.maximum_update_dt_s = 0.1f;
    config.throttle.minimum = 0.0f;
    config.throttle.neutral = 0.5f;
    config.throttle.maximum = 1.0f;
    return config;
}

static void initialize_active_mission(vp_mission_t *mission)
{
    const vp_mission_config_t config = {5U, 10000U};
    vp_mission_start_eligibility_t eligibility = {0};
    vp_mission_waypoint_t waypoint = {0};
    uint16_t sequence;

    assert(vp_mission_initialize(mission, &config) == VP_RESULT_OK);
    assert(vp_mission_upload_begin(mission, 7U, 5U, 0U) == VP_RESULT_OK);
    waypoint.position.latitude_deg = 37.0;
    waypoint.position.longitude_deg = -122.0;
    waypoint.position.altitude_m = 10.0;
    waypoint.position.altitude_reference = VP_ALTITUDE_REFERENCE_MSL;
    waypoint.acceptance_radius_m = 2.0f;
    waypoint.vertical_acceptance_radius_m = 1.0f;
    waypoint.maximum_speed_m_s = 0.5f;
    waypoint.timeout_us = 100000U;
    for (sequence = 0U; sequence < 5U; ++sequence) {
        waypoint.position.latitude_deg += 0.001;
        assert(vp_mission_upload_item(mission, 7U, sequence, &waypoint,
                                      (uint64_t)sequence + 1U) == VP_RESULT_OK);
    }
    assert(vp_mission_upload_commit(mission, 7U, 6U) == VP_RESULT_OK);
    eligibility.valid_committed_mission = true;
    eligibility.estimator_valid = true;
    eligibility.navigation_valid = true;
    eligibility.home_valid = true;
    eligibility.prearm_conditions_valid = true;
    eligibility.actuator_healthy = true;
    eligibility.auto_mission_mode_selected = true;
    assert(vp_mission_start(mission, &eligibility, 7U) == VP_RESULT_OK);
}

static void test_failsafe_mode_request_and_action_events(void)
{
    vp_altitude_mode_runtime_t runtime;
    vp_altitude_mode_runtime_config_t config = runtime_config();
    vp_flight_readiness_t readiness = ready_snapshot();
    vp_flight_mode_transition_t initial_transition;
    vp_failsafe_decision_t decision = {0};
    vp_failsafe_action_event_t event = {0};
    uint32_t failures = 0U;

    assert(vp_altitude_mode_runtime_initialize(&config, &runtime) ==
           VP_RESULT_OK);
    assert(vp_altitude_mode_runtime_select(&runtime, VP_FLIGHT_MODE_ALT_HOLD,
                                           &readiness, 10.0f,
                                           &initial_transition) == VP_RESULT_OK);
    assert(vp_altitude_mode_runtime_arm(&runtime, &readiness, 10.0f,
                                        &failures) == VP_RESULT_OK);
    assert(runtime.altitude_hold.reference_valid);

    decision.action = VP_FAILSAFE_ACTION_REQUEST_MODE;
    decision.target_mode = VP_FLIGHT_MODE_LAND;
    decision.has_target_mode = true;
    decision.block_mode_commands = true;
    assert(vp_failsafe_apply_altitude_mode_decision(
               &decision, &runtime, &readiness, 10.0f, &event) ==
           VP_RESULT_OK);
    assert(event.mode_transition_applied);
    assert(event.block_mode_commands);
    assert(event.transition.current_mode == VP_FLIGHT_MODE_LAND);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_LAND);
    assert(!runtime.altitude_hold.reference_valid);

    decision = (vp_failsafe_decision_t){0};
    decision.action = VP_FAILSAFE_ACTION_ABORT_MISSION_AND_REQUEST_MODE;
    decision.mission_abort_required = true;
    decision.target_mode = VP_FLIGHT_MODE_RTL;
    decision.has_target_mode = true;
    assert(vp_failsafe_apply_altitude_mode_decision(
               &decision, &runtime, &readiness, 10.0f, &event) ==
           VP_RESULT_OK);
    assert(event.mission_abort_required);
    assert(event.mode_transition_applied);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_RTL);

    decision = (vp_failsafe_decision_t){0};
    decision.action = VP_FAILSAFE_ACTION_DISARM_LANDED;
    decision.disarm_required = true;
    assert(vp_failsafe_apply_altitude_mode_decision(
               &decision, &runtime, &readiness, 10.0f, &event) ==
           VP_RESULT_OK);
    assert(event.actuator_disarm_required);
    assert(event.block_mode_commands);
    /* This adapter emits a request; it does not claim to disarm hardware. */
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);

    decision = (vp_failsafe_decision_t){0};
    decision.action = VP_FAILSAFE_ACTION_INHIBIT_ARM;
    assert(vp_failsafe_apply_altitude_mode_decision(
               &decision, &runtime, &readiness, 10.0f, &event) ==
           VP_RESULT_OK);
    assert(event.arm_inhibit_required);
    assert(event.block_mode_commands);
}

static void test_denied_mode_request_is_transactional(void)
{
    vp_altitude_mode_runtime_t runtime;
    vp_altitude_mode_runtime_config_t config = runtime_config();
    vp_flight_readiness_t readiness = ready_snapshot();
    vp_flight_mode_transition_t transition;
    vp_failsafe_decision_t decision = {0};
    vp_failsafe_action_event_t event = {0};

    assert(vp_altitude_mode_runtime_initialize(&config, &runtime) ==
           VP_RESULT_OK);
    assert(vp_altitude_mode_runtime_select(&runtime, VP_FLIGHT_MODE_ALT_HOLD,
                                           &readiness, 10.0f,
                                           &transition) == VP_RESULT_OK);
    decision.action = VP_FAILSAFE_ACTION_REQUEST_MODE;
    decision.target_mode = VP_FLIGHT_MODE_LAND;
    decision.has_target_mode = true;
    readiness.altitude_valid = false;
    assert(vp_failsafe_apply_altitude_mode_decision(
               &decision, &runtime, &readiness, 10.0f, &event) ==
           VP_RESULT_NOT_READY);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_ALT_HOLD);
    assert(runtime.altitude_hold.reference_valid);
    assert(!event.mode_transition_applied);
    assert((event.transition.not_ready_reasons & VP_MODE_FAIL_ALTITUDE) != 0U);
}

static void test_mission_abort_event_is_transactional(void)
{
    vp_mission_t mission;
    vp_failsafe_action_event_t event = {0};
    vp_mission_update_result_t result = {0};
    bool abort_applied = false;

    initialize_active_mission(&mission);
    event.mission_abort_required = true;
    assert(vp_failsafe_apply_mission_abort_event(
               &event, &mission, true, true, true, &abort_applied, &result) ==
           VP_RESULT_OK);
    assert(abort_applied);
    assert(mission.state == VP_MISSION_STATE_ABORTED);
    assert(result.event == VP_MISSION_EVENT_MISSION_ABORTED);
    assert(result.error == VP_MISSION_ERROR_ABORTED);
    assert(result.recommendation == VP_MISSION_ACTION_REQUEST_RTL);

    event.mission_abort_required = false;
    abort_applied = true;
    result.event = VP_MISSION_EVENT_MISSION_COMPLETE;
    assert(vp_failsafe_apply_mission_abort_event(
               &event, &mission, true, true, true, &abort_applied, &result) ==
           VP_RESULT_OK);
    assert(!abort_applied);
    assert(result.event == VP_MISSION_EVENT_NONE);

    assert(vp_mission_initialize(&mission, &(vp_mission_config_t){5U, 10000U}) ==
           VP_RESULT_OK);
    event.mission_abort_required = true;
    abort_applied = false;
    result.event = VP_MISSION_EVENT_MISSION_COMPLETE;
    assert(vp_failsafe_apply_mission_abort_event(
               &event, &mission, false, false, true, &abort_applied, &result) ==
           VP_RESULT_NOT_READY);
    assert(mission.state == VP_MISSION_STATE_EMPTY);
    assert(!abort_applied);
    assert(result.event == VP_MISSION_EVENT_MISSION_COMPLETE);
}

static void test_failsafe_event_blocks_external_mode_commands(void)
{
    vp_altitude_mode_runtime_t runtime;
    const vp_altitude_mode_runtime_config_t config = runtime_config();
    vp_flight_readiness_t readiness = ready_snapshot();
    vp_flight_mode_transition_t initial_transition;
    vp_flight_mode_transition_t transition = {0};
    vp_failsafe_action_event_t event = {0};
    uint32_t failures = 0U;

    assert(vp_altitude_mode_runtime_initialize(&config, &runtime) ==
           VP_RESULT_OK);
    assert(vp_altitude_mode_runtime_select(&runtime, VP_FLIGHT_MODE_ALT_HOLD,
                                           &readiness, 10.0f,
                                           &initial_transition) == VP_RESULT_OK);
    assert(vp_altitude_mode_runtime_arm(&runtime, &readiness, 10.0f,
                                        &failures) == VP_RESULT_OK);
    assert(runtime.altitude_hold.reference_valid);

    event.block_mode_commands = true;
    event.actuator_disarm_required = true;
    transition.current_mode = VP_FLIGHT_MODE_POS_HOLD;
    assert(vp_failsafe_apply_external_mode_command(
               &event, &runtime, VP_FLIGHT_MODE_LAND, &readiness, 10.0f,
               &transition) == VP_RESULT_NOT_READY);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_ALT_HOLD);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);
    assert(runtime.altitude_hold.reference_valid);
    assert(transition.current_mode == VP_FLIGHT_MODE_POS_HOLD);

    event = (vp_failsafe_action_event_t){0};
    assert(vp_failsafe_apply_external_mode_command(
               &event, &runtime, VP_FLIGHT_MODE_LAND, &readiness, 10.0f,
               &transition) == VP_RESULT_OK);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_LAND);
    assert(!runtime.altitude_hold.reference_valid);
}

static void test_failsafe_event_blocks_external_arm_command(void)
{
    vp_altitude_mode_runtime_t runtime;
    const vp_altitude_mode_runtime_config_t config = runtime_config();
    vp_flight_readiness_t readiness = ready_snapshot();
    vp_failsafe_action_event_t event = {0};
    uint32_t failure_reasons = 0xA5A5U;

    assert(vp_altitude_mode_runtime_initialize(&config, &runtime) ==
           VP_RESULT_OK);
    event.arm_inhibit_required = true;
    assert(vp_failsafe_apply_external_arm_command(
               &event, &runtime, &readiness, 10.0f, &failure_reasons) ==
           VP_RESULT_NOT_READY);
    assert(runtime.modes.safety_state == VP_VEHICLE_DISARMED);
    assert(failure_reasons == 0xA5A5U);

    event = (vp_failsafe_action_event_t){0};
    failure_reasons = 0U;
    assert(vp_failsafe_apply_external_arm_command(
               &event, &runtime, &readiness, 10.0f, &failure_reasons) ==
           VP_RESULT_OK);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);
    assert(failure_reasons == 0U);
}

int main(void)
{
    test_failsafe_mode_request_and_action_events();
    test_denied_mode_request_is_transactional();
    test_mission_abort_event_is_transactional();
    test_failsafe_event_blocks_external_mode_commands();
    test_failsafe_event_blocks_external_arm_command();
    return 0;
}
