#ifndef VEGAPILOT_SYSTEM_MISSION_CONTROL_BINDING_H
#define VEGAPILOT_SYSTEM_MISSION_CONTROL_BINDING_H

#include "../control/velocity_controller/velocity_controller.h"
#include "../mission/mission_guidance.h"

typedef struct {
    vp_mission_guidance_output_t guidance;
    vp_velocity_controller_output_t velocity;
    bool acceleration_setpoint_valid;
} vp_mission_control_output_t;

/* Candidate copies are caller-owned to keep mission-sized scratch off the
 * task stack. One binding workspace may be used by one serialized call path.
 */
typedef struct {
    vp_mission_t mission_candidate;
    vp_position_controller_t position_candidate;
    vp_velocity_controller_t velocity_candidate;
} vp_mission_control_binding_t;

/* Advance waypoint guidance through bounded NED velocity and acceleration
 * setpoints as one transaction across mission and both controllers. If either
 * controller rejects the sample, all three input states remain unchanged.
 * Mission events are committed without emitting a stale acceleration target.
 */
vp_result_t vp_mission_control_binding_step(
    vp_mission_control_binding_t *binding,
    vp_mission_t *mission,
    const vp_navigation_t *navigation,
    vp_position_controller_t *position_controller,
    vp_velocity_controller_t *velocity_controller,
    const vp_mission_guidance_input_t *input,
    vp_mission_control_output_t *out_output);

#endif
