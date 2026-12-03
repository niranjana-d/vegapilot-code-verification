#include <assert.h>

#include "failsafe.h"

static void test_critical_control_routes_to_land_and_latches(void)
{
    vp_failsafe_t failsafe;
    const vp_failsafe_config_t config = {100U, 1000U, 10000U, false};
    vp_failsafe_input_t input = {0};
    vp_failsafe_decision_t decision;
    assert(vp_failsafe_initialize(&config, &failsafe) == VP_RESULT_OK);
    input.flight.safety_state = VP_VEHICLE_ARMED;
    input.flight.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    input.flight.armable = true;
    input.critical_control_failure = true;
    input.attitude_valid = true;
    input.controllers_healthy = true;
    input.actuator_healthy = true;
    input.altitude_valid = true;
    input.land_guidance_ready = true;
    input.gnss_valid = true;
    input.estimator_valid = true;
    input.receiver_healthy = true;
    input.battery_state = VP_FAILSAFE_BATTERY_VALID;
    assert(vp_failsafe_evaluate(&failsafe, &input, &decision) == VP_RESULT_OK);
    assert(decision.action == VP_FAILSAFE_ACTION_REQUEST_MODE);
    assert(decision.has_target_mode);
    assert(decision.target_mode == VP_FLIGHT_MODE_LAND);
    assert(decision.priority == VP_FAILSAFE_PRIORITY_CRITICAL_CONTROL);
    assert(decision.critical_latched);
    assert(failsafe.critical_latched);
}

static void test_disarmed_critical_battery_inhibits_arm(void)
{
    vp_failsafe_t failsafe;
    const vp_failsafe_config_t config = {100U, 1000U, 10000U, false};
    vp_failsafe_input_t input = {0};
    vp_failsafe_decision_t decision;
    assert(vp_failsafe_initialize(&config, &failsafe) == VP_RESULT_OK);
    input.flight.safety_state = VP_VEHICLE_DISARMED;
    input.flight.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    input.flight.armable = true;
    input.battery_state = VP_FAILSAFE_BATTERY_CRITICAL;
    assert(vp_failsafe_evaluate(&failsafe, &input, &decision) == VP_RESULT_OK);
    assert(decision.action == VP_FAILSAFE_ACTION_INHIBIT_ARM);
    assert(decision.critical_latched);
    assert((decision.selected_reason & VP_FAILSAFE_REASON_BATTERY_CRITICAL) != 0U);
}

static void test_emergency_landing_requests_land_and_aborts_mission(void)
{
    vp_failsafe_t failsafe;
    const vp_failsafe_config_t config = {100U, 1000U, 10000U, false};
    vp_failsafe_input_t input = {0};
    vp_failsafe_decision_t decision;
    assert(vp_failsafe_initialize(&config, &failsafe) == VP_RESULT_OK);
    input.flight.safety_state = VP_VEHICLE_ARMED;
    input.flight.flight_mode = VP_FLIGHT_MODE_AUTO_MISSION;
    input.flight.armable = true;
    input.emergency_landing_requested = true;
    input.land_guidance_ready = true;
    input.altitude_valid = true;
    input.attitude_valid = true;
    input.controllers_healthy = true;
    input.actuator_healthy = true;
    input.battery_state = VP_FAILSAFE_BATTERY_VALID;
    assert(vp_failsafe_evaluate(&failsafe, &input, &decision) == VP_RESULT_OK);
    assert(decision.action ==
           VP_FAILSAFE_ACTION_ABORT_MISSION_AND_REQUEST_MODE);
    assert(decision.target_mode == VP_FLIGHT_MODE_LAND);
    assert(decision.mission_abort_required);
    assert(decision.critical_latched);
    assert((decision.selected_reason &
            VP_FAILSAFE_REASON_EMERGENCY_LANDING) != 0U);
}

static void test_emergency_landing_without_guidance_latches_unresolved(void)
{
    vp_failsafe_t failsafe;
    const vp_failsafe_config_t config = {100U, 1000U, 10000U, false};
    vp_failsafe_input_t input = {0};
    vp_failsafe_decision_t decision;
    assert(vp_failsafe_initialize(&config, &failsafe) == VP_RESULT_OK);
    input.flight.safety_state = VP_VEHICLE_ARMED;
    input.flight.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    input.flight.armable = true;
    input.emergency_landing_requested = true;
    input.battery_state = VP_FAILSAFE_BATTERY_VALID;
    assert(vp_failsafe_evaluate(&failsafe, &input, &decision) == VP_RESULT_OK);
    assert(decision.action == VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE);
    assert(decision.critical_latched);
    assert(failsafe.critical_latched);
    assert((decision.selected_reason &
            VP_FAILSAFE_REASON_EMERGENCY_LANDING) != 0U);
}

static void test_disarmed_emergency_landing_request_inhibits_arm(void)
{
    vp_failsafe_t failsafe;
    const vp_failsafe_config_t config = {100U, 1000U, 10000U, false};
    vp_failsafe_input_t input = {0};
    vp_failsafe_decision_t decision;
    assert(vp_failsafe_initialize(&config, &failsafe) == VP_RESULT_OK);
    input.flight.safety_state = VP_VEHICLE_DISARMED;
    input.flight.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    input.flight.armable = true;
    input.emergency_landing_requested = true;
    input.battery_state = VP_FAILSAFE_BATTERY_VALID;
    assert(vp_failsafe_evaluate(&failsafe, &input, &decision) == VP_RESULT_OK);
    assert(decision.action == VP_FAILSAFE_ACTION_INHIBIT_ARM);
    assert(decision.critical_latched && failsafe.critical_latched);
    assert((decision.selected_reason &
            VP_FAILSAFE_REASON_EMERGENCY_LANDING) != 0U);
}

int main(void)
{
    test_critical_control_routes_to_land_and_latches();
    test_disarmed_critical_battery_inhibits_arm();
    test_emergency_landing_requests_land_and_aborts_mission();
    test_emergency_landing_without_guidance_latches_unresolved();
    test_disarmed_emergency_landing_request_inhibits_arm();
    return 0;
}
