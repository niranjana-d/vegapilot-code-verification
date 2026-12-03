#include <assert.h>
#include <string.h>

#include "../../firmware/system/mission_recommendation_binding.h"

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

static vp_flight_readiness_t ready_snapshot(void)
{
    vp_flight_readiness_t readiness = {0};
    readiness.attitude_valid = true;
    readiness.estimator_valid = true;
    readiness.navigation_valid = true;
    readiness.home_valid = true;
    readiness.rtl_guidance_ready = true;
    readiness.land_guidance_ready = true;
    readiness.controllers_healthy = true;
    readiness.actuator_healthy = true;
    readiness.altitude_valid = true;
    readiness.vertical_state_valid = true;
    readiness.timing_healthy = true;
    return readiness;
}

int main(void)
{
    const vp_altitude_mode_runtime_config_t config = runtime_config();
    vp_altitude_mode_runtime_t runtime;
    vp_flight_readiness_t readiness = ready_snapshot();
    vp_mission_update_result_t result = {0};
    vp_flight_mode_transition_t transition;

    assert(vp_altitude_mode_runtime_initialize(&config, &runtime) ==
           VP_RESULT_OK);
    runtime.modes.safety_state = VP_VEHICLE_ARMED;
    result.event = VP_MISSION_EVENT_MISSION_COMPLETE;
    result.recommendation = VP_MISSION_ACTION_REQUEST_RTL;
    assert(vp_mission_recommendation_binding_apply(&result, &runtime,
        &readiness, 12.0f, &transition) == VP_RESULT_OK);
    assert(transition.mode_changed && transition.current_mode == VP_FLIGHT_MODE_RTL);

    assert(vp_altitude_mode_runtime_initialize(&config, &runtime) ==
           VP_RESULT_OK);
    runtime.modes.safety_state = VP_VEHICLE_ARMED;
    result.event = VP_MISSION_EVENT_MISSION_ABORTED;
    result.recommendation = VP_MISSION_ACTION_REQUEST_LAND;
    assert(vp_mission_recommendation_binding_apply(&result, &runtime,
        &readiness, 12.0f, &transition) == VP_RESULT_OK);
    assert(transition.mode_changed && transition.current_mode == VP_FLIGHT_MODE_LAND);

    assert(vp_altitude_mode_runtime_initialize(&config, &runtime) ==
           VP_RESULT_OK);
    runtime.modes.safety_state = VP_VEHICLE_ARMED;
    result.event = VP_MISSION_EVENT_MISSION_COMPLETE;
    result.recommendation = VP_MISSION_ACTION_REQUEST_RTL;
    readiness.rtl_guidance_ready = false;
    assert(vp_mission_recommendation_binding_apply(&result, &runtime,
        &readiness, 12.0f, &transition) == VP_RESULT_NOT_READY);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_STABILIZE);

    readiness.rtl_guidance_ready = true;
    assert(vp_mission_recommendation_binding_apply(&result, &runtime,
        &readiness, 12.0f, &transition) == VP_RESULT_OK);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_RTL);

    assert(vp_altitude_mode_runtime_initialize(&config, &runtime) ==
           VP_RESULT_OK);
    runtime.modes.safety_state = VP_VEHICLE_ARMED;
    readiness.critical_failsafe_active = true;
    assert(vp_mission_recommendation_binding_apply(&result, &runtime,
        &readiness, 12.0f, &transition) == VP_RESULT_NOT_READY);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_STABILIZE);
    readiness.critical_failsafe_active = false;
    result.recommendation = VP_MISSION_ACTION_NONE;
    assert(vp_mission_recommendation_binding_apply(&result, &runtime,
        &readiness, 12.0f, &transition) == VP_RESULT_NOT_READY);
    result.recommendation = VP_MISSION_ACTION_NO_SAFE_GUIDANCE;
    assert(vp_mission_recommendation_binding_apply(&result, &runtime,
        &readiness, 12.0f, &transition) == VP_RESULT_UNSUPPORTED);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_STABILIZE);

    result.recommendation = VP_MISSION_ACTION_REQUEST_RTL;
    result.event = VP_MISSION_EVENT_WAYPOINT_REACHED;
    assert(vp_mission_recommendation_binding_apply(&result, &runtime,
        &readiness, 12.0f, &transition) == VP_RESULT_NOT_READY);
    runtime.modes.safety_state = VP_VEHICLE_DISARMED;
    result.event = VP_MISSION_EVENT_MISSION_COMPLETE;
    assert(vp_mission_recommendation_binding_apply(&result, &runtime,
        &readiness, 12.0f, &transition) == VP_RESULT_NOT_READY);
    return 0;
}
