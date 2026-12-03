#include <assert.h>

#include "flight_modes.h"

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

static void test_mode_readiness_and_arming_policy(void)
{
    vp_flight_modes_t modes;
    vp_flight_readiness_t readiness = ready_snapshot();
    vp_flight_mode_transition_t transition;
    uint32_t failures = 0U;
    assert(vp_flight_modes_initialize(&modes) == VP_RESULT_OK);
    readiness.navigation_valid = false;
    readiness.timing_healthy = false;
    assert(vp_flight_modes_select(&modes, VP_FLIGHT_MODE_POS_HOLD, &readiness,
                                  &transition) == VP_RESULT_NOT_READY);
    assert((transition.not_ready_reasons & VP_MODE_FAIL_NAVIGATION) != 0U);
    assert(modes.flight_mode == VP_FLIGHT_MODE_STABILIZE);
    assert(vp_flight_modes_arm(&modes, &readiness, &failures) ==
           VP_RESULT_NOT_READY);
    assert((failures & VP_PREARM_FAIL_TIMING) != 0U);
    readiness.navigation_valid = true;
    readiness.timing_healthy = true;
    assert(vp_flight_modes_select(&modes, VP_FLIGHT_MODE_POS_HOLD, &readiness,
                                  &transition) == VP_RESULT_OK);
    assert(transition.capture_position_on_entry);
    assert(vp_flight_modes_arm(&modes, &readiness, &failures) == VP_RESULT_OK);
    assert(modes.safety_state == VP_VEHICLE_ARMED);
    assert(vp_flight_modes_disarm(&modes) == VP_RESULT_OK);
    assert(modes.safety_state == VP_VEHICLE_DISARMED);
}

static void test_alt_hold_entry_capture_signal(void)
{
    vp_flight_modes_t modes;
    vp_flight_readiness_t readiness = ready_snapshot();
    vp_flight_mode_transition_t transition;

    assert(vp_flight_modes_initialize(&modes) == VP_RESULT_OK);
    assert(vp_flight_modes_select(&modes, VP_FLIGHT_MODE_ALT_HOLD, &readiness,
                                  &transition) == VP_RESULT_OK);
    assert(transition.mode_changed);
    assert(transition.capture_altitude_on_entry);
    assert(!transition.capture_position_on_entry);
    assert(!transition.initialize_position_controller);
    assert(!transition.initialize_velocity_controller);

    assert(vp_flight_modes_select(&modes, VP_FLIGHT_MODE_ALT_HOLD, &readiness,
                                  &transition) == VP_RESULT_OK);
    assert(!transition.mode_changed);
    assert(!transition.capture_altitude_on_entry);

    assert(vp_flight_modes_select(&modes, VP_FLIGHT_MODE_STABILIZE, &readiness,
                                  &transition) == VP_RESULT_OK);
    assert(transition.mode_changed);
    assert(!transition.capture_altitude_on_entry);

    readiness.altitude_valid = false;
    assert(vp_flight_modes_select(&modes, VP_FLIGHT_MODE_ALT_HOLD, &readiness,
                                  &transition) == VP_RESULT_NOT_READY);
    assert((transition.not_ready_reasons & VP_MODE_FAIL_ALTITUDE) != 0U);
    assert(!transition.capture_altitude_on_entry);
    assert(modes.flight_mode == VP_FLIGHT_MODE_STABILIZE);

    readiness.altitude_valid = true;
    readiness.vertical_state_valid = false;
    assert(vp_flight_modes_select(&modes, VP_FLIGHT_MODE_ALT_HOLD, &readiness,
                                  &transition) == VP_RESULT_NOT_READY);
    assert((transition.not_ready_reasons & VP_MODE_FAIL_VERTICAL_STATE) != 0U);
    assert(!transition.capture_altitude_on_entry);
    assert(modes.flight_mode == VP_FLIGHT_MODE_STABILIZE);
}

int main(void)
{
    test_mode_readiness_and_arming_policy();
    test_alt_hold_entry_capture_signal();
    return 0;
}
