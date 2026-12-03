#ifndef VEGAPILOT_SYSTEM_AUTONOMOUS_CONTROL_BINDING_H
#define VEGAPILOT_SYSTEM_AUTONOMOUS_CONTROL_BINDING_H

#include "acceleration_to_attitude_binding.h"
#include "../control/attitude_controller/attitude_controller.h"
#include "../control/motor_mixer/motor_mixer.h"
#include "../control/rate_controller/rate_controller.h"
#include "../flight_modes/flight_modes.h"

typedef struct {
    float minimum_dt_s;
    float maximum_dt_s;
    vp_acceleration_to_attitude_config_t acceleration_to_attitude;
    vp_attitude_controller_config_t attitude_controller;
    vp_rate_controller_config_t rate_controller;
} vp_autonomous_control_binding_config_t;

typedef struct {
    vp_autonomous_control_binding_config_t config;
    vp_acceleration_to_attitude_binding_t acceleration_to_attitude;
    vp_attitude_controller_t attitude_controller;
    vp_rate_controller_t rate_controller;
} vp_autonomous_control_binding_t;

typedef struct {
    const vp_flight_mode_status_t *mode;
    vp_vec3f_t desired_acceleration_ned_m_s2;
    float desired_yaw_rad;
    vp_quatf_t estimated_attitude_body_to_ned;
    vp_vec3f_t measured_rate_body_frd_rad_s;
    bool acceleration_valid;
    bool attitude_valid;
    bool rate_valid;
    float dt_s;
} vp_autonomous_control_binding_input_t;

typedef struct {
    vp_acceleration_to_attitude_output_t acceleration_to_attitude;
    vp_attitude_controller_output_t attitude;
    vp_rate_controller_output_t rate;
    vp_motor_mixer_output_t mixer;
    bool motor_command_valid;
} vp_autonomous_control_binding_output_t;

vp_result_t vp_autonomous_control_binding_initialize(
    const vp_autonomous_control_binding_config_t *config,
    vp_autonomous_control_binding_t *out_binding);
vp_result_t vp_autonomous_control_binding_reset(
    vp_autonomous_control_binding_t *binding);

/* Armed ALT_HOLD/POS_HOLD/AUTO_MISSION/RTL/LAND acceleration requests flow
 * through attitude, rate, and the configured mixer to normalized motor demands. */
vp_result_t vp_autonomous_control_binding_step(
    vp_autonomous_control_binding_t *binding,
    const vp_motor_mixer_t *mixer,
    const vp_autonomous_control_binding_input_t *input,
    vp_autonomous_control_binding_output_t *out_output);

#endif /* VEGAPILOT_SYSTEM_AUTONOMOUS_CONTROL_BINDING_H */
