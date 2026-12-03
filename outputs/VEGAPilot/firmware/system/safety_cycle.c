#include "safety_cycle.h"

#include "battery_health_binding.h"

static bool actuator_owner_healthy(const vp_actuator_output_t *output)
{
    return output->initialized &&
        (output->state == VP_ACTUATOR_OUTPUT_SAFE ||
         output->state == VP_ACTUATOR_OUTPUT_ACTIVE);
}

static vp_result_t fulfill_actuator_safety(
    vp_actuator_output_t *actuator_output,
    const vp_failsafe_action_event_t *event)
{
    vp_result_t result = vp_actuator_output_handle_failsafe_event(
        actuator_output, event);

    if (result != VP_RESULT_OK) return result;
    if (!event->actuator_disarm_required && !event->arm_inhibit_required &&
        actuator_output->state == VP_ACTUATOR_OUTPUT_FAULT) {
        return vp_actuator_output_force_safe(actuator_output);
    }
    return VP_RESULT_OK;
}

static vp_result_t run_policy_with_actuator_state(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    const vp_actuator_output_t *actuator_output,
    const float current_altitude_m,
    vp_safety_cycle_output_t *out_cycle)
{
    vp_flight_readiness_t readiness;
    vp_failsafe_input_t failsafe_input;

    if (receiver_snapshot == 0 || base_readiness == 0 ||
        base_failsafe_input == 0 || runtime == 0 || failsafe == 0 ||
        actuator_output == 0 || out_cycle == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    readiness = *base_readiness;
    failsafe_input = *base_failsafe_input;
    readiness.actuator_healthy = readiness.actuator_healthy &&
                                 actuator_owner_healthy(actuator_output);
    failsafe_input.actuator_healthy = failsafe_input.actuator_healthy &&
                                      actuator_owner_healthy(actuator_output);
    return vp_safety_cycle_run(receiver_snapshot, &readiness, &failsafe_input,
                               runtime, failsafe, current_altitude_m,
                               out_cycle);
}

vp_result_t vp_safety_cycle_run(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    const float current_altitude_m,
    vp_safety_cycle_output_t *out_cycle)
{
    vp_altitude_mode_runtime_t runtime_candidate;
    vp_failsafe_t failsafe_candidate;
    vp_safety_cycle_output_t cycle = {0};
    vp_result_t result;

    if (receiver_snapshot == 0 || base_readiness == 0 ||
        base_failsafe_input == 0 || runtime == 0 || failsafe == 0 ||
        out_cycle == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    runtime_candidate = *runtime;
    failsafe_candidate = *failsafe;
    result = vp_receiver_health_evaluate_policy(
        receiver_snapshot, &runtime_candidate.modes, base_readiness,
        base_failsafe_input, &failsafe_candidate, &cycle.readiness,
        &cycle.failsafe_input, &cycle.decision);
    if (result != VP_RESULT_OK) return result;

    result = vp_failsafe_apply_altitude_mode_decision(
        &cycle.decision, &runtime_candidate, &cycle.readiness,
        current_altitude_m, &cycle.action_event);
    if (result != VP_RESULT_OK && result != VP_RESULT_NOT_READY) return result;

    /* Keep the failsafe decision/latch even when its requested mode is denied. */
    *failsafe = failsafe_candidate;
    if (result == VP_RESULT_OK) *runtime = runtime_candidate;
    *out_cycle = cycle;
    return result;
}

vp_result_t vp_safety_cycle_run_with_actuator(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_actuator_output_t *actuator_output,
    const float current_altitude_m,
    vp_safety_cycle_output_t *out_cycle)
{
    vp_safety_cycle_output_t cycle = {0};
    vp_result_t policy_result;
    vp_result_t action_result;

    if (actuator_output == 0 || out_cycle == 0)
        return VP_RESULT_INVALID_ARGUMENT;

    policy_result = run_policy_with_actuator_state(
        receiver_snapshot, base_readiness, base_failsafe_input, runtime,
        failsafe, actuator_output, current_altitude_m, &cycle);
    if (policy_result != VP_RESULT_OK && policy_result != VP_RESULT_NOT_READY)
        return policy_result;

    action_result = fulfill_actuator_safety(actuator_output,
                                            &cycle.action_event);
    if (action_result != VP_RESULT_OK) {
        *out_cycle = cycle;
        return action_result;
    }

    if (cycle.action_event.actuator_disarm_required) {
        action_result = vp_altitude_mode_runtime_disarm(runtime);
        if (action_result != VP_RESULT_OK) {
            *out_cycle = cycle;
            return action_result;
        }
    }

    *out_cycle = cycle;
    return policy_result;
}

vp_result_t vp_safety_cycle_run_with_actions(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    const float current_altitude_m,
    vp_safety_cycle_output_t *out_cycle)
{
    vp_safety_cycle_output_t cycle = {0};
    vp_result_t policy_result;
    vp_result_t actuator_result;
    vp_result_t mission_result;

    if (mission == 0 || actuator_output == 0 || out_cycle == 0)
        return VP_RESULT_INVALID_ARGUMENT;

    policy_result = run_policy_with_actuator_state(
        receiver_snapshot, base_readiness, base_failsafe_input, runtime,
        failsafe, actuator_output, current_altitude_m, &cycle);
    if (policy_result != VP_RESULT_OK && policy_result != VP_RESULT_NOT_READY)
        return policy_result;

    actuator_result = fulfill_actuator_safety(actuator_output,
                                              &cycle.action_event);
    if (actuator_result == VP_RESULT_OK &&
        cycle.action_event.actuator_disarm_required) {
        actuator_result = vp_altitude_mode_runtime_disarm(runtime);
    }

    mission_result = vp_failsafe_apply_mission_abort_event(
        &cycle.action_event, mission,
        cycle.failsafe_input.navigation_valid,
        cycle.failsafe_input.rtl_guidance_ready,
        cycle.failsafe_input.land_guidance_ready,
        &cycle.mission_abort_applied, &cycle.mission_abort_result);
    cycle.mission_abort_status = mission_result;

    *out_cycle = cycle;
    if (actuator_result != VP_RESULT_OK) return actuator_result;
    if (mission_result != VP_RESULT_OK) return mission_result;
    return policy_result;
}

vp_result_t vp_safety_cycle_run_with_landing_and_actions(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_landing_guidance_t *landing_guidance,
    vp_position_controller_t *landing_position_controller,
    vp_altitude_controller_t *landing_altitude_controller,
    const vp_landing_guidance_input_t *landing_input,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    const float current_altitude_m,
    vp_landing_safety_cycle_output_t *out_cycle)
{
    vp_landing_safety_cycle_output_t cycle = {0};
    vp_failsafe_input_t failsafe_input;

    if (receiver_snapshot == 0 || base_readiness == 0 ||
        base_failsafe_input == 0 || landing_guidance == 0 ||
        landing_position_controller == 0 || landing_altitude_controller == 0 ||
        landing_input == 0 || runtime == 0 || failsafe == 0 || mission == 0 ||
        actuator_output == 0 || out_cycle == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    failsafe_input = *base_failsafe_input;
    cycle.landing_status = vp_landing_runtime_step(
        landing_guidance, landing_position_controller,
        landing_altitude_controller, landing_input, &failsafe_input,
        &cycle.landing);
    cycle.safety_cycle_status = vp_safety_cycle_run_with_actions(
        receiver_snapshot, base_readiness, &failsafe_input, runtime, failsafe,
        mission, actuator_output, current_altitude_m, &cycle.safety_cycle);
    *out_cycle = cycle;

    if (cycle.safety_cycle_status != VP_RESULT_OK &&
        cycle.safety_cycle_status != VP_RESULT_NOT_READY) {
        return cycle.safety_cycle_status;
    }
    if (cycle.safety_cycle_status == VP_RESULT_NOT_READY)
        return VP_RESULT_NOT_READY;
    return cycle.landing_status;
}

vp_result_t vp_safety_cycle_run_with_landing_battery_mavlink_and_actions(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_battery_health_snapshot_t *battery_snapshot,
    const vp_mavlink_link_status_t *mavlink_link_status,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_landing_guidance_t *landing_guidance,
    vp_position_controller_t *landing_position_controller,
    vp_altitude_controller_t *landing_altitude_controller,
    const vp_landing_guidance_input_t *landing_input,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    const float current_altitude_m,
    vp_landing_safety_cycle_output_t *out_cycle)
{
    vp_flight_readiness_t readiness;
    vp_failsafe_input_t failsafe_input;
    vp_result_t result;

    if (receiver_snapshot == 0 || battery_snapshot == 0 ||
        mavlink_link_status == 0 || base_readiness == 0 ||
        base_failsafe_input == 0 || landing_guidance == 0 ||
        landing_position_controller == 0 || landing_altitude_controller == 0 ||
        landing_input == 0 || runtime == 0 || failsafe == 0 || mission == 0 ||
        actuator_output == 0 || out_cycle == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    readiness = *base_readiness;
    failsafe_input = *base_failsafe_input;
    result = vp_battery_health_bind_snapshot(battery_snapshot, &readiness,
                                              &failsafe_input);
    if (result != VP_RESULT_OK) return result;
    result = vp_mavlink_link_status_bind_failsafe(mavlink_link_status,
                                                   &failsafe_input);
    if (result != VP_RESULT_OK) return result;
    return vp_safety_cycle_run_with_landing_and_actions(
        receiver_snapshot, &readiness, &failsafe_input, landing_guidance,
        landing_position_controller, landing_altitude_controller,
        landing_input, runtime, failsafe, mission, actuator_output,
        current_altitude_m, out_cycle);
}

static vp_result_t rtl_landing_cycle_run(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_battery_health_snapshot_t *battery_snapshot,
    const vp_mavlink_link_status_t *mavlink_link_status,
    const vp_sensor_health_snapshot_t *gnss_health_snapshot,
    const vp_sensor_health_snapshot_t *imu_health_snapshot,
    const vp_sensor_health_snapshot_t *barometer_health_snapshot,
    const vp_estimator_health_binding_config_t *estimator_config,
    const vp_ekf_output_t *estimator_output,
    const uint64_t estimator_now_us,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    const vp_navigation_t *navigation,
    vp_rtl_guidance_t *rtl_guidance,
    vp_landing_guidance_t *landing_guidance,
    vp_position_controller_t *position_controller,
    vp_altitude_controller_t *altitude_controller,
    const vp_rtl_guidance_input_t *rtl_input,
    const vp_landing_guidance_input_t *landing_input,
    const float ground_altitude_m,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    const float current_altitude_m,
    vp_rtl_landing_safety_cycle_output_t *out_cycle)
{
    vp_rtl_landing_safety_cycle_output_t cycle = {0};
    vp_flight_readiness_t readiness;
    vp_failsafe_input_t failsafe_input;
    vp_rtl_guidance_input_t rtl_runtime_input;
    vp_landing_guidance_input_t landing_runtime_input;
    bool composed_altitude_valid;
    bool composed_vertical_state_valid;
    vp_result_t result;

    if (receiver_snapshot == 0 || battery_snapshot == 0 ||
        mavlink_link_status == 0 || base_readiness == 0 ||
        base_failsafe_input == 0 || navigation == 0 || rtl_guidance == 0 ||
        landing_guidance == 0 || position_controller == 0 ||
        altitude_controller == 0 || rtl_input == 0 || landing_input == 0 ||
        runtime == 0 || failsafe == 0 || mission == 0 ||
        actuator_output == 0 || out_cycle == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if ((imu_health_snapshot == 0) != (barometer_health_snapshot == 0))
        return VP_RESULT_INVALID_ARGUMENT;
    if ((estimator_config == 0) != (estimator_output == 0))
        return VP_RESULT_INVALID_ARGUMENT;

    readiness = *base_readiness;
    failsafe_input = *base_failsafe_input;
    rtl_runtime_input = *rtl_input;
    landing_runtime_input = *landing_input;
    composed_altitude_valid = landing_runtime_input.altitude_valid &&
        readiness.altitude_valid && failsafe_input.altitude_valid;
    composed_vertical_state_valid =
        landing_runtime_input.vertical_state_valid &&
        readiness.vertical_state_valid && failsafe_input.vertical_state_valid;
    result = vp_battery_health_bind_snapshot(battery_snapshot, &readiness,
                                              &failsafe_input);
    if (result != VP_RESULT_OK) return result;
    result = vp_mavlink_link_status_bind_failsafe(mavlink_link_status,
                                                   &failsafe_input);
    if (result != VP_RESULT_OK) return result;
    failsafe_input.flight.safety_state = runtime->modes.safety_state;
    if (gnss_health_snapshot != 0) {
        result = vp_gnss_health_bind_snapshot(gnss_health_snapshot,
                                               &failsafe_input);
        if (result != VP_RESULT_OK) return result;
    }
    if (imu_health_snapshot != 0) {
        result = vp_motion_sensor_health_bind_snapshots(
            imu_health_snapshot, barometer_health_snapshot, &readiness,
            &failsafe_input);
        if (result != VP_RESULT_OK) return result;
        composed_altitude_valid =
            composed_altitude_valid && readiness.altitude_valid;
    }
    if (estimator_output != 0) {
        result = vp_estimator_health_bind_output(
            estimator_config, estimator_output, estimator_now_us, &readiness,
            &failsafe_input);
        if (result != VP_RESULT_OK) return result;
        composed_altitude_valid =
            composed_altitude_valid && readiness.altitude_valid;
        rtl_runtime_input.navigation_valid =
            rtl_runtime_input.navigation_valid && readiness.navigation_valid &&
            base_readiness->navigation_valid;
        landing_runtime_input.navigation_valid =
            landing_runtime_input.navigation_valid && readiness.navigation_valid &&
            base_readiness->navigation_valid;
        composed_vertical_state_valid =
            composed_vertical_state_valid && readiness.vertical_state_valid;
    }
    if (imu_health_snapshot != 0 || estimator_output != 0) {
        readiness.altitude_valid = composed_altitude_valid;
        failsafe_input.altitude_valid = composed_altitude_valid;
        landing_runtime_input.altitude_valid = composed_altitude_valid;
    }
    if (estimator_output != 0) {
        readiness.vertical_state_valid = composed_vertical_state_valid;
        failsafe_input.vertical_state_valid = composed_vertical_state_valid;
        landing_runtime_input.vertical_state_valid = composed_vertical_state_valid;
    }

    cycle.navigation_status = vp_rtl_landing_runtime_step(
        navigation, rtl_guidance, landing_guidance, position_controller,
        altitude_controller, &rtl_runtime_input, &landing_runtime_input,
        ground_altitude_m,
        &failsafe_input, &cycle.navigation);
    cycle.safety_cycle_status = vp_safety_cycle_run_with_actions(
        receiver_snapshot, &readiness, &failsafe_input, runtime, failsafe,
        mission, actuator_output, current_altitude_m, &cycle.safety_cycle);
    *out_cycle = cycle;

    if (cycle.safety_cycle_status != VP_RESULT_OK &&
        cycle.safety_cycle_status != VP_RESULT_NOT_READY) {
        return cycle.safety_cycle_status;
    }
    if (cycle.safety_cycle_status == VP_RESULT_NOT_READY)
        return VP_RESULT_NOT_READY;
    return cycle.navigation_status;
}

vp_result_t vp_safety_cycle_run_with_rtl_landing_battery_mavlink_and_actions(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_battery_health_snapshot_t *battery_snapshot,
    const vp_mavlink_link_status_t *mavlink_link_status,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    const vp_navigation_t *navigation,
    vp_rtl_guidance_t *rtl_guidance,
    vp_landing_guidance_t *landing_guidance,
    vp_position_controller_t *position_controller,
    vp_altitude_controller_t *altitude_controller,
    const vp_rtl_guidance_input_t *rtl_input,
    const vp_landing_guidance_input_t *landing_input,
    const float ground_altitude_m,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    const float current_altitude_m,
    vp_rtl_landing_safety_cycle_output_t *out_cycle)
{
    return rtl_landing_cycle_run(
        receiver_snapshot, battery_snapshot, mavlink_link_status, 0, 0, 0,
        0, 0, 0U,
        base_readiness, base_failsafe_input, navigation, rtl_guidance,
        landing_guidance, position_controller, altitude_controller, rtl_input,
        landing_input, ground_altitude_m, runtime, failsafe, mission,
        actuator_output, current_altitude_m, out_cycle);
}

vp_result_t vp_safety_cycle_run_with_rtl_landing_battery_mavlink_gnss_and_actions(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_battery_health_snapshot_t *battery_snapshot,
    const vp_mavlink_link_status_t *mavlink_link_status,
    const vp_sensor_health_snapshot_t *gnss_health_snapshot,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    const vp_navigation_t *navigation,
    vp_rtl_guidance_t *rtl_guidance,
    vp_landing_guidance_t *landing_guidance,
    vp_position_controller_t *position_controller,
    vp_altitude_controller_t *altitude_controller,
    const vp_rtl_guidance_input_t *rtl_input,
    const vp_landing_guidance_input_t *landing_input,
    const float ground_altitude_m,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    const float current_altitude_m,
    vp_rtl_landing_safety_cycle_output_t *out_cycle)
{
    if (gnss_health_snapshot == 0) return VP_RESULT_INVALID_ARGUMENT;
    return rtl_landing_cycle_run(
        receiver_snapshot, battery_snapshot, mavlink_link_status,
        gnss_health_snapshot, 0, 0, 0, 0, 0U, base_readiness,
        base_failsafe_input, navigation,
        rtl_guidance, landing_guidance, position_controller,
        altitude_controller, rtl_input, landing_input, ground_altitude_m,
        runtime, failsafe, mission, actuator_output, current_altitude_m,
        out_cycle);
}

vp_result_t vp_safety_cycle_run_with_rtl_landing_all_health_and_actions(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_battery_health_snapshot_t *battery_snapshot,
    const vp_mavlink_link_status_t *mavlink_link_status,
    const vp_sensor_health_snapshot_t *imu_health_snapshot,
    const vp_sensor_health_snapshot_t *barometer_health_snapshot,
    const vp_sensor_health_snapshot_t *gnss_health_snapshot,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    const vp_navigation_t *navigation,
    vp_rtl_guidance_t *rtl_guidance,
    vp_landing_guidance_t *landing_guidance,
    vp_position_controller_t *position_controller,
    vp_altitude_controller_t *altitude_controller,
    const vp_rtl_guidance_input_t *rtl_input,
    const vp_landing_guidance_input_t *landing_input,
    const float ground_altitude_m,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    const float current_altitude_m,
    vp_rtl_landing_safety_cycle_output_t *out_cycle)
{
    if (imu_health_snapshot == 0 || barometer_health_snapshot == 0 ||
        gnss_health_snapshot == 0) return VP_RESULT_INVALID_ARGUMENT;
    return rtl_landing_cycle_run(
        receiver_snapshot, battery_snapshot, mavlink_link_status,
        gnss_health_snapshot, imu_health_snapshot, barometer_health_snapshot,
        0, 0, 0U,
        base_readiness, base_failsafe_input, navigation, rtl_guidance,
        landing_guidance, position_controller, altitude_controller, rtl_input,
        landing_input, ground_altitude_m, runtime, failsafe, mission,
        actuator_output, current_altitude_m, out_cycle);
}

vp_result_t vp_safety_cycle_run_with_rtl_landing_all_health_and_estimator_and_actions(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_battery_health_snapshot_t *battery_snapshot,
    const vp_mavlink_link_status_t *mavlink_link_status,
    const vp_sensor_health_snapshot_t *imu_health_snapshot,
    const vp_sensor_health_snapshot_t *barometer_health_snapshot,
    const vp_sensor_health_snapshot_t *gnss_health_snapshot,
    const vp_estimator_health_binding_config_t *estimator_config,
    const vp_ekf_output_t *estimator_output,
    const uint64_t now_us,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    const vp_navigation_t *navigation,
    vp_rtl_guidance_t *rtl_guidance,
    vp_landing_guidance_t *landing_guidance,
    vp_position_controller_t *position_controller,
    vp_altitude_controller_t *altitude_controller,
    const vp_rtl_guidance_input_t *rtl_input,
    const vp_landing_guidance_input_t *landing_input,
    const float ground_altitude_m,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    const float current_altitude_m,
    vp_rtl_landing_safety_cycle_output_t *out_cycle)
{
    if (estimator_config == 0 || estimator_output == 0)
        return VP_RESULT_INVALID_ARGUMENT;
    return rtl_landing_cycle_run(
        receiver_snapshot, battery_snapshot, mavlink_link_status,
        gnss_health_snapshot, imu_health_snapshot, barometer_health_snapshot,
        estimator_config, estimator_output, now_us, base_readiness,
        base_failsafe_input, navigation, rtl_guidance, landing_guidance,
        position_controller, altitude_controller, rtl_input, landing_input,
        ground_altitude_m, runtime, failsafe, mission, actuator_output,
        current_altitude_m, out_cycle);
}

vp_result_t vp_safety_cycle_run_with_battery_and_actions(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_battery_health_snapshot_t *battery_snapshot,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    const float current_altitude_m,
    vp_safety_cycle_output_t *out_cycle)
{
    vp_flight_readiness_t readiness;
    vp_failsafe_input_t failsafe_input;
    vp_result_t result;

    if (receiver_snapshot == 0 || battery_snapshot == 0 ||
        base_readiness == 0 || base_failsafe_input == 0 || runtime == 0 ||
        failsafe == 0 || mission == 0 || actuator_output == 0 ||
        out_cycle == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    readiness = *base_readiness;
    failsafe_input = *base_failsafe_input;
    result = vp_battery_health_bind_snapshot(
        battery_snapshot, &readiness, &failsafe_input);
    if (result != VP_RESULT_OK) return result;

    return vp_safety_cycle_run_with_actions(
        receiver_snapshot, &readiness, &failsafe_input, runtime, failsafe,
        mission, actuator_output, current_altitude_m, out_cycle);
}

vp_result_t vp_safety_cycle_run_with_battery_mavlink_and_actions(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_battery_health_snapshot_t *battery_snapshot,
    const vp_mavlink_link_status_t *mavlink_link_status,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    const float current_altitude_m,
    vp_safety_cycle_output_t *out_cycle)
{
    vp_flight_readiness_t readiness;
    vp_failsafe_input_t failsafe_input;
    vp_result_t result;

    if (receiver_snapshot == NULL || battery_snapshot == NULL ||
        mavlink_link_status == NULL || base_readiness == NULL ||
        base_failsafe_input == NULL || runtime == NULL || failsafe == NULL ||
        mission == NULL || actuator_output == NULL || out_cycle == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    readiness = *base_readiness;
    failsafe_input = *base_failsafe_input;
    result = vp_battery_health_bind_snapshot(battery_snapshot, &readiness,
                                              &failsafe_input);
    if (result != VP_RESULT_OK) return result;
    result = vp_mavlink_link_status_bind_failsafe(mavlink_link_status,
                                                   &failsafe_input);
    if (result != VP_RESULT_OK) return result;
    return vp_safety_cycle_run_with_actions(
        receiver_snapshot, &readiness, &failsafe_input, runtime, failsafe,
        mission, actuator_output, current_altitude_m, out_cycle);
}
