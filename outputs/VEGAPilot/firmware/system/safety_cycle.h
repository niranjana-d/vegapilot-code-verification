#ifndef VEGAPILOT_SYSTEM_SAFETY_CYCLE_H
#define VEGAPILOT_SYSTEM_SAFETY_CYCLE_H

#include "failsafe_action_binding.h"
#include "receiver_health_binding.h"
#include "actuator_output.h"
#include "../health/battery_health.h"
#include "mavlink_health_binding.h"
#include "landing_runtime_binding.h"
#include "rtl_landing_runtime_binding.h"
#include "gnss_health_binding.h"
#include "motion_sensor_health_binding.h"
#include "estimator_health_binding.h"

typedef struct {
    vp_flight_readiness_t readiness;
    vp_failsafe_input_t failsafe_input;
    vp_failsafe_decision_t decision;
    vp_failsafe_action_event_t action_event;
    vp_result_t mission_abort_status;
    bool mission_abort_applied;
    vp_mission_update_result_t mission_abort_result;
} vp_safety_cycle_output_t;

typedef struct {
    vp_landing_runtime_output_t landing;
    vp_result_t landing_status;
    vp_safety_cycle_output_t safety_cycle;
    vp_result_t safety_cycle_status;
} vp_landing_safety_cycle_output_t;

typedef struct {
    vp_rtl_landing_runtime_output_t navigation;
    vp_result_t navigation_status;
    vp_safety_cycle_output_t safety_cycle;
    vp_result_t safety_cycle_status;
} vp_rtl_landing_safety_cycle_output_t;

/* Evaluate one receiver snapshot, then apply any failsafe mode request. */
vp_result_t vp_safety_cycle_run(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    float current_altitude_m,
    vp_safety_cycle_output_t *out_cycle);

/* Run policy, fulfill safe-output events, then commit a confirmed disarm. */
vp_result_t vp_safety_cycle_run_with_actuator(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_actuator_output_t *actuator_output,
    float current_altitude_m,
    vp_safety_cycle_output_t *out_cycle);

/* Also fulfill mission-abort events; actuator and mission results are reported. */
vp_result_t vp_safety_cycle_run_with_actions(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    float current_altitude_m,
    vp_safety_cycle_output_t *out_cycle);

/* Advance landing guidance/controllers, then always evaluate failsafe/actions. */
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
    float current_altitude_m,
    vp_landing_safety_cycle_output_t *out_cycle);

/* Bind battery and MAVLink health before the composed landing safety cycle. */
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
    float current_altitude_m,
    vp_landing_safety_cycle_output_t *out_cycle);

/* Compose RTL-to-LAND guidance, health bindings, failsafe, and safe actions. */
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
    float ground_altitude_m,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    float current_altitude_m,
    vp_rtl_landing_safety_cycle_output_t *out_cycle);

/* Also bind fresh GNSS position/fix health before RTL and failsafe policy. */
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
    float ground_altitude_m,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    float current_altitude_m,
    vp_rtl_landing_safety_cycle_output_t *out_cycle);

/* Bind IMU, barometer, and GNSS health with battery/link health and actions. */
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
    float ground_altitude_m,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    float current_altitude_m,
    vp_rtl_landing_safety_cycle_output_t *out_cycle);

/* Also bind timestamped estimator health and uncertainty before navigation. */
vp_result_t vp_safety_cycle_run_with_rtl_landing_all_health_and_estimator_and_actions(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_battery_health_snapshot_t *battery_snapshot,
    const vp_mavlink_link_status_t *mavlink_link_status,
    const vp_sensor_health_snapshot_t *imu_health_snapshot,
    const vp_sensor_health_snapshot_t *barometer_health_snapshot,
    const vp_sensor_health_snapshot_t *gnss_health_snapshot,
    const vp_estimator_health_binding_config_t *estimator_config,
    const vp_ekf_output_t *estimator_output,
    uint64_t now_us,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    const vp_navigation_t *navigation,
    vp_rtl_guidance_t *rtl_guidance,
    vp_landing_guidance_t *landing_guidance,
    vp_position_controller_t *position_controller,
    vp_altitude_controller_t *altitude_controller,
    const vp_rtl_guidance_input_t *rtl_input,
    const vp_landing_guidance_input_t *landing_input,
    float ground_altitude_m,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    float current_altitude_m,
    vp_rtl_landing_safety_cycle_output_t *out_cycle);

/* Bind one battery snapshot before running receiver/failsafe/action policy. */
vp_result_t vp_safety_cycle_run_with_battery_and_actions(
    const vp_receiver_health_snapshot_t *receiver_snapshot,
    const vp_battery_health_snapshot_t *battery_snapshot,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_altitude_mode_runtime_t *runtime,
    vp_failsafe_t *failsafe,
    vp_mission_t *mission,
    vp_actuator_output_t *actuator_output,
    float current_altitude_m,
    vp_safety_cycle_output_t *out_cycle);

/* Bind battery and received MAVLink heartbeat age before failsafe/actions. */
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
    float current_altitude_m,
    vp_safety_cycle_output_t *out_cycle);

#endif /* VEGAPILOT_SYSTEM_SAFETY_CYCLE_H */
