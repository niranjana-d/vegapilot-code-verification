#ifndef VEGAPILOT_SYSTEM_AUTONOMOUS_SETPOINT_BINDING_H
#define VEGAPILOT_SYSTEM_AUTONOMOUS_SETPOINT_BINDING_H

#include "autonomous_control_binding.h"
#include "landing_runtime_binding.h"
#include "mission_control_binding.h"
#include "position_hold_binding.h"
#include "rtl_landing_runtime_binding.h"
#include "altitude_mode_runtime.h"
#include "../control/velocity_controller/velocity_controller.h"

typedef struct {
    vp_velocity_controller_config_t return_velocity_controller;
} vp_autonomous_setpoint_binding_config_t;

typedef struct {
    vp_velocity_controller_t return_velocity_controller;
    vp_flight_mode_t last_mode;
    vp_vehicle_safety_state_t last_safety_state;
    bool mode_valid;
} vp_autonomous_setpoint_binding_t;

typedef struct {
    const vp_flight_mode_status_t *mode;
    const vp_altitude_controller_output_t *altitude;
    bool altitude_valid;
    vp_altitude_mode_runtime_t *altitude_runtime;
    vp_vec3f_t horizontal_acceleration_ned_m_s2;
    const vp_position_hold_binding_output_t *position_hold;
    vp_position_hold_binding_t *position_hold_state;
    const vp_mission_control_output_t *mission;
    vp_velocity_controller_t *mission_velocity_controller;
    const vp_rtl_landing_runtime_output_t *rtl_landing;
    const vp_landing_runtime_output_t *landing;
    vp_altitude_controller_t *landing_altitude_controller;
    vp_result_t landing_status;
    vp_vec3f_t measured_velocity_ned_m_s;
    bool velocity_valid;
    float desired_yaw_rad;
    bool yaw_valid;
    vp_quatf_t estimated_attitude_body_to_ned;
    bool attitude_valid;
    vp_vec3f_t measured_rate_body_frd_rad_s;
    bool rate_valid;
    float dt_s;
} vp_autonomous_setpoint_binding_input_t;

vp_result_t vp_autonomous_setpoint_binding_initialize(
    const vp_autonomous_setpoint_binding_config_t *config,
    vp_autonomous_setpoint_binding_t *out_binding);
vp_result_t vp_autonomous_setpoint_binding_reset(
    vp_autonomous_setpoint_binding_t *binding);

/* Compose existing mode-controller outputs into the autonomous control-chain
 * input. ALT_HOLD converts positive-up acceleration to NED Down sign; POS and
 * mission sources already provide NED acceleration. RTL and LAND pass their
 * velocity targets through a bounded velocity controller. */
vp_result_t vp_autonomous_setpoint_binding_step(
    vp_autonomous_setpoint_binding_t *binding,
    const vp_autonomous_setpoint_binding_input_t *input,
    vp_autonomous_control_binding_input_t *out_control_input);

/* Apply achieved NED acceleration to the active upstream controller state.
 * Source state pointers in input identify the controllers advanced earlier in
 * this cycle; updates are staged and committed only when all feedback succeeds. */
vp_result_t vp_autonomous_setpoint_binding_apply_tracking_feedback(
    vp_autonomous_setpoint_binding_t *binding,
    const vp_autonomous_setpoint_binding_input_t *input,
    vp_vec3f_t achieved_acceleration_ned_m_s2);

#endif
