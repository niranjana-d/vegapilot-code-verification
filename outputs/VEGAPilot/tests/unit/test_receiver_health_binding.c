#include <assert.h>

#include "receiver_health_binding.h"

static void test_snapshot_binding(void)
{
    vp_receiver_health_snapshot_t snapshot = {0};
    vp_flight_readiness_t readiness = {0};
    vp_failsafe_input_t failsafe_input = {0};

    snapshot.receiver_valid = true;
    snapshot.receiver_fresh = true;
    snapshot.receiver_healthy = true;
    snapshot.control_input_valid = true;
    readiness.imu_healthy = true;
    failsafe_input.gnss_valid = true;

    assert(vp_receiver_health_bind_snapshot(&snapshot, &readiness,
                                             &failsafe_input) == VP_RESULT_OK);
    assert(readiness.receiver_valid);
    assert(readiness.receiver_fresh);
    assert(readiness.control_input_valid);
    assert(failsafe_input.receiver_healthy);
    assert(failsafe_input.control_input_valid);
    assert(readiness.imu_healthy);
    assert(failsafe_input.gnss_valid);

    snapshot.receiver_valid = false;
    snapshot.receiver_fresh = false;
    snapshot.receiver_healthy = false;
    snapshot.control_input_valid = false;
    assert(vp_receiver_health_bind_snapshot(&snapshot, &readiness,
                                             &failsafe_input) == VP_RESULT_OK);
    assert(!readiness.receiver_valid);
    assert(!readiness.receiver_fresh);
    assert(!readiness.control_input_valid);
    assert(!failsafe_input.receiver_healthy);
    assert(!failsafe_input.control_input_valid);

    assert(vp_receiver_health_bind_snapshot(0, &readiness,
                                             &failsafe_input) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert(vp_receiver_health_bind_snapshot(&snapshot, 0,
                                             &failsafe_input) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert(vp_receiver_health_bind_snapshot(&snapshot, &readiness, 0) ==
           VP_RESULT_INVALID_ARGUMENT);
}

static vp_flight_readiness_t base_readiness(void)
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

static void test_policy_evaluation_uses_one_snapshot(void)
{
    const vp_failsafe_config_t config = {100U, 1000U, 10000U, false};
    vp_receiver_health_snapshot_t snapshot = {0};
    vp_flight_modes_t modes = {VP_VEHICLE_DISARMED,
                               VP_FLIGHT_MODE_STABILIZE};
    vp_flight_readiness_t readiness = base_readiness();
    vp_flight_readiness_t evaluated_readiness = {0};
    vp_failsafe_input_t failsafe_input = {0};
    vp_failsafe_input_t evaluated_input = {0};
    vp_failsafe_decision_t decision = {0};
    vp_failsafe_t failsafe;

    snapshot.receiver_valid = true;
    snapshot.receiver_fresh = true;
    snapshot.receiver_healthy = true;
    snapshot.control_input_valid = true;
    failsafe_input.estimator_valid = true;
    failsafe_input.attitude_valid = true;
    failsafe_input.gnss_valid = true;
    failsafe_input.altitude_valid = true;
    failsafe_input.land_guidance_ready = true;
    failsafe_input.controllers_healthy = true;
    failsafe_input.actuator_healthy = true;
    failsafe_input.battery_state = VP_FAILSAFE_BATTERY_VALID;

    assert(vp_failsafe_initialize(&config, &failsafe) == VP_RESULT_OK);
    assert(vp_receiver_health_evaluate_policy(
               &snapshot, &modes, &readiness, &failsafe_input, &failsafe,
               &evaluated_readiness, &evaluated_input, &decision) ==
           VP_RESULT_OK);
    assert(evaluated_input.flight.armable);
    assert(evaluated_input.receiver_healthy);
    assert(decision.action == VP_FAILSAFE_ACTION_CONTINUE);

    snapshot.receiver_valid = false;
    snapshot.receiver_fresh = false;
    snapshot.receiver_healthy = false;
    snapshot.control_input_valid = false;
    assert(vp_receiver_health_evaluate_policy(
               &snapshot, &modes, &readiness, &failsafe_input, &failsafe,
               &evaluated_readiness, &evaluated_input, &decision) ==
           VP_RESULT_OK);
    assert(!evaluated_input.flight.armable);
    assert(!evaluated_input.receiver_healthy);
    assert(!evaluated_readiness.receiver_fresh);
    assert(decision.action == VP_FAILSAFE_ACTION_INHIBIT_ARM);
    assert((decision.active_reasons & VP_FAILSAFE_REASON_RECEIVER) != 0U);

    modes.safety_state = VP_VEHICLE_ARMED;
    assert(vp_receiver_health_evaluate_policy(
               &snapshot, &modes, &readiness, &failsafe_input, &failsafe,
               &evaluated_readiness, &evaluated_input, &decision) ==
           VP_RESULT_OK);
    assert(evaluated_input.flight.mode_exit_required);
    assert(decision.action == VP_FAILSAFE_ACTION_REQUEST_MODE);
    assert(decision.has_target_mode);
    assert(decision.target_mode == VP_FLIGHT_MODE_LAND);

    {
        vp_failsafe_input_t invalid_input = failsafe_input;
        vp_flight_readiness_t unchanged_readiness = {0};
        vp_failsafe_input_t unchanged_input = {0};
        vp_failsafe_decision_t unchanged_decision = {0};
        const bool latch_before = failsafe.critical_latched;
        invalid_input.battery_state = (vp_failsafe_battery_state_t)99;
        unchanged_readiness.imu_healthy = false;
        unchanged_input.gnss_valid = false;
        unchanged_decision.action = VP_FAILSAFE_ACTION_REPORT_WARNING;
        assert(vp_receiver_health_evaluate_policy(
                   &snapshot, &modes, &readiness, &invalid_input, &failsafe,
                   &unchanged_readiness, &unchanged_input,
                   &unchanged_decision) == VP_RESULT_INVALID_ARGUMENT);
        assert(!unchanged_readiness.imu_healthy);
        assert(!unchanged_input.gnss_valid);
        assert(unchanged_decision.action == VP_FAILSAFE_ACTION_REPORT_WARNING);
        assert(failsafe.critical_latched == latch_before);
    }
}

static void test_critical_failsafe_latch_blocks_arming(void)
{
    const vp_failsafe_config_t config = {100U, 1000U, 10000U, false};
    vp_receiver_health_snapshot_t snapshot = {0};
    vp_flight_modes_t modes = {VP_VEHICLE_DISARMED,
                               VP_FLIGHT_MODE_STABILIZE};
    vp_flight_readiness_t readiness = base_readiness();
    vp_flight_readiness_t evaluated_readiness = {0};
    vp_failsafe_input_t failsafe_input = {0};
    vp_failsafe_input_t evaluated_input = {0};
    vp_failsafe_decision_t decision = {0};
    vp_failsafe_t failsafe;

    snapshot.receiver_valid = true;
    snapshot.receiver_fresh = true;
    snapshot.receiver_healthy = true;
    snapshot.control_input_valid = true;
    failsafe_input.estimator_valid = true;
    failsafe_input.attitude_valid = true;
    failsafe_input.gnss_valid = true;
    failsafe_input.battery_state = VP_FAILSAFE_BATTERY_VALID;
    failsafe_input.critical_control_failure = true;
    assert(vp_failsafe_initialize(&config, &failsafe) == VP_RESULT_OK);

    assert(vp_receiver_health_evaluate_policy(
               &snapshot, &modes, &readiness, &failsafe_input, &failsafe,
               &evaluated_readiness, &evaluated_input, &decision) ==
           VP_RESULT_OK);
    assert(decision.critical_latched);
    assert(failsafe.critical_latched);
    assert(evaluated_readiness.critical_failsafe_active);
    assert(!evaluated_input.flight.armable);

    failsafe_input.critical_control_failure = false;
    assert(vp_receiver_health_evaluate_policy(
               &snapshot, &modes, &readiness, &failsafe_input, &failsafe,
               &evaluated_readiness, &evaluated_input, &decision) ==
           VP_RESULT_OK);
    assert(!evaluated_input.flight.armable);
    assert(evaluated_readiness.critical_failsafe_active);
    assert(decision.action == VP_FAILSAFE_ACTION_INHIBIT_ARM);
}

int main(void)
{
    test_snapshot_binding();
    test_policy_evaluation_uses_one_snapshot();
    test_critical_failsafe_latch_blocks_arming();
    return 0;
}
