#ifndef VEGAPILOT_SYSTEM_POSITION_HOLD_BINDING_H
#define VEGAPILOT_SYSTEM_POSITION_HOLD_BINDING_H

#include "../control/position_controller/position_controller.h"
#include "../control/velocity_controller/velocity_controller.h"
#include "../flight_modes/flight_modes.h"

typedef struct {
    float minimum_dt_s;
    float maximum_dt_s;
    vp_position_controller_config_t position_controller;
    vp_velocity_controller_config_t velocity_controller;
} vp_position_hold_binding_config_t;

/* Caller-owned controller state and transaction workspace. */
typedef struct {
    vp_position_hold_binding_config_t config;
    vp_position_controller_t position_candidate;
    vp_velocity_controller_t velocity_candidate;
    vp_vec3f_t hold_position_ned_m;
    bool target_valid;
    bool was_armed_in_position_hold;
} vp_position_hold_binding_t;

typedef struct {
    const vp_flight_mode_status_t *mode;
    vp_vec3f_t position_ned_m;
    vp_vec3f_t velocity_ned_m_s;
    bool navigation_valid;
    bool position_valid;
    bool velocity_valid;
    float dt_s;
} vp_position_hold_binding_input_t;

typedef struct {
    vp_vec3f_t hold_position_ned_m;
    vp_position_controller_output_t position;
    vp_velocity_controller_output_t velocity;
    bool acceleration_setpoint_valid;
} vp_position_hold_binding_output_t;

vp_result_t vp_position_hold_binding_initialize(
    const vp_position_hold_binding_config_t *config,
    vp_position_hold_binding_t *out_binding);
void vp_position_hold_binding_reset(vp_position_hold_binding_t *binding);

/*
 * In armed, ready POS_HOLD, capture local NED position on the first control
 * tick after arming and produce bounded velocity and acceleration setpoints.
 * Leaving POS_HOLD clears the captured reference. Rejected inputs produce no
 * valid setpoint, and candidate controller state is committed atomically.
 */
vp_result_t vp_position_hold_binding_step(
    vp_position_hold_binding_t *binding,
    const vp_position_hold_binding_input_t *input,
    vp_position_hold_binding_output_t *out_output);

#endif
