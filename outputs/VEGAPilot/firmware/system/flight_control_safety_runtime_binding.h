#ifndef VEGAPILOT_SYSTEM_FLIGHT_CONTROL_SAFETY_RUNTIME_BINDING_H
#define VEGAPILOT_SYSTEM_FLIGHT_CONTROL_SAFETY_RUNTIME_BINDING_H

#include "flight_control_runtime_binding.h"
#include "safety_cycle.h"

typedef struct {
    vp_flight_control_runtime_binding_config_t control;
} vp_flight_control_safety_runtime_binding_config_t;

typedef struct {
    vp_flight_control_runtime_binding_t control;
} vp_flight_control_safety_runtime_binding_t;

typedef struct {
    const vp_receiver_health_snapshot_t *receiver_snapshot;
    const vp_flight_readiness_t *base_readiness;
    vp_flight_control_runtime_input_t control;
    vp_altitude_mode_runtime_t *mode_runtime;
    vp_failsafe_t *failsafe;
    vp_mission_t *mission;
    float current_altitude_m;
} vp_flight_control_safety_runtime_binding_input_t;

typedef struct {
    bool control_skipped_for_safety;
    vp_result_t control_status;
    vp_flight_control_runtime_output_t control;
    bool control_fault_safe_output_attempted;
    vp_result_t control_fault_safe_output_status;
    bool safety_rechecked_after_control_fault;
    vp_result_t safety_recheck_status;
    vp_result_t safety_status;
    vp_safety_cycle_output_t safety;
} vp_flight_control_safety_runtime_binding_output_t;

vp_result_t vp_flight_control_safety_runtime_binding_initialize(
    const vp_flight_control_safety_runtime_binding_config_t *config,
    vp_flight_control_safety_runtime_binding_t *out_binding);

/* Evaluate safety before control. Skip output after policy actions. A control
 * fault immediately attempts safe output, then reevaluates policy in the same
 * call. The mode runtime is authoritative for both control and policy. */
vp_result_t vp_flight_control_safety_runtime_binding_step(
    vp_flight_control_safety_runtime_binding_t *binding,
    const vp_flight_control_safety_runtime_binding_input_t *input,
    vp_flight_control_safety_runtime_binding_output_t *out_output);

/* Recover an initialized actuator owner and clear a latched failsafe only
 * while disarmed, after caller-confirmed recovery conditions and controller
 * history reset succeed. */
vp_result_t vp_flight_control_safety_runtime_binding_recover(
    vp_flight_control_safety_runtime_binding_t *binding,
    vp_altitude_mode_runtime_t *mode_runtime,
    vp_actuator_output_t *actuator_output,
    vp_failsafe_t *failsafe,
    vp_failsafe_input_t *failsafe_input,
    const vp_failsafe_recovery_t *recovery);

#endif
