#ifndef VEGAPILOT_SYSTEM_FLIGHT_CONTROL_RUNTIME_BINDING_H
#define VEGAPILOT_SYSTEM_FLIGHT_CONTROL_RUNTIME_BINDING_H

#include "autonomous_setpoint_binding.h"
#include "flight_control_cycle_binding.h"

typedef struct {
    vp_autonomous_setpoint_binding_config_t autonomous_setpoint;
    vp_flight_control_dispatch_config_t control_dispatch;
} vp_flight_control_runtime_binding_config_t;

typedef struct {
    vp_autonomous_setpoint_binding_t autonomous_setpoint;
    vp_flight_control_dispatch_binding_t control_dispatch;
} vp_flight_control_runtime_binding_t;

typedef struct {
    bool autonomous_setpoint_attempted;
    vp_result_t autonomous_setpoint_result;
    bool tracking_feedback_preflight_attempted;
    vp_result_t tracking_feedback_preflight_result;
    bool tracking_feedback_attempted;
    vp_result_t tracking_feedback_result;
    vp_flight_control_cycle_output_t cycle;
} vp_flight_control_runtime_output_t;

typedef struct {
    const vp_flight_mode_status_t *mode;
    const vp_stabilized_control_binding_input_t *stabilized;
    const vp_autonomous_setpoint_binding_input_t *autonomous_setpoint;
    const vp_motor_mixer_t *mixer;
    vp_actuator_output_t *actuator_output;
    vp_failsafe_input_t *failsafe_input;
} vp_flight_control_runtime_input_t;

vp_result_t vp_flight_control_runtime_binding_initialize(
    const vp_flight_control_runtime_binding_config_t *config,
    vp_flight_control_runtime_binding_t *out_binding);
vp_result_t vp_flight_control_runtime_binding_reset(
    vp_flight_control_runtime_binding_t *binding);

/* Compose autonomous mode outputs, preflight tracking feedback on copies,
 * dispatch STABILIZE/autonomous control, then apply only valid motor output
 * through the actuator owner and update failsafe inputs. The top-level mode
 * status is authoritative throughout the cycle. */
vp_result_t vp_flight_control_runtime_binding_step(
    vp_flight_control_runtime_binding_t *binding,
    const vp_flight_control_runtime_input_t *input,
    vp_flight_control_runtime_output_t *out_output);

#endif
