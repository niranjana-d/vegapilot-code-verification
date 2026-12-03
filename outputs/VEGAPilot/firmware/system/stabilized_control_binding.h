#ifndef VEGAPILOT_SYSTEM_STABILIZED_CONTROL_BINDING_H
#define VEGAPILOT_SYSTEM_STABILIZED_CONTROL_BINDING_H

#include "../control/attitude_controller/attitude_controller.h"
#include "../control/manual_control/manual_control.h"
#include "../control/motor_mixer/motor_mixer.h"
#include "../control/rate_controller/rate_controller.h"
#include "../flight_modes/flight_modes.h"

typedef struct {
    vp_manual_control_config_t manual_control_limits;
    float minimum_dt_s;
    float maximum_dt_s;
    vp_attitude_controller_config_t attitude_controller;
    vp_rate_controller_config_t rate_controller;
} vp_stabilized_control_binding_config_t;

/* Fixed caller-owned state/scratch; call serially from the control task. */
typedef struct {
    vp_stabilized_control_binding_config_t config;
    vp_attitude_controller_t attitude_candidate;
    vp_rate_controller_t rate_candidate;
    float yaw_target_rad;
    bool yaw_target_initialized;
} vp_stabilized_control_binding_t;

typedef struct {
    const vp_flight_mode_status_t *mode;
    const vp_manual_control_setpoint_t *manual_setpoint;
    vp_quatf_t estimated_attitude_body_to_ned;
    vp_vec3f_t measured_rate_body_frd_rad_s;
    bool attitude_valid;
    bool rate_valid;
    float dt_s;
    vp_time_us_t now_us;
} vp_stabilized_control_binding_input_t;

typedef struct {
    vp_quatf_t desired_attitude_body_to_ned;
    vp_attitude_controller_output_t attitude;
    vp_rate_controller_output_t rate;
    vp_motor_mixer_output_t mixer;
    bool motor_command_valid;
} vp_stabilized_control_binding_output_t;

vp_result_t vp_stabilized_control_binding_initialize(
    const vp_stabilized_control_binding_config_t *config,
    vp_stabilized_control_binding_t *out_binding);
vp_result_t vp_stabilized_control_binding_reset(
    vp_stabilized_control_binding_t *binding);

/*
 * STABILIZE-only manual control: bounded roll/pitch and integrated yaw-rate
 * input produce a desired body-FRD-to-NED attitude, body-rate control effort,
 * then normalized motor demands through the supplied verified mixer config.
 * This does not write physical actuators. Disarmed state always emits a safe
 * disabled mixer command; stale/invalid armed input never emits a valid one.
 */
vp_result_t vp_stabilized_control_binding_step(
    vp_stabilized_control_binding_t *binding,
    const vp_motor_mixer_t *mixer,
    const vp_stabilized_control_binding_input_t *input,
    vp_stabilized_control_binding_output_t *out_output);

#endif
