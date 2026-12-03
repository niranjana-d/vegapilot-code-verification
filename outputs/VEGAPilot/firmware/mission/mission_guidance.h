#ifndef VEGAPILOT_MISSION_GUIDANCE_H
#define VEGAPILOT_MISSION_GUIDANCE_H

#include "mission.h"
#include "../control/position_controller/position_controller.h"

typedef struct {
    bool auto_mission_mode_active;
    bool navigation_valid;
    bool required_conditions_met;
    bool rtl_guidance_ready;
    bool land_guidance_ready;
    vp_vec3f_t position_ned_m;
    vp_vec3f_t velocity_ned_m_s;
    bool velocity_valid;
    float dt_s;
    uint64_t now_us;
} vp_mission_guidance_input_t;

typedef struct {
    bool target_valid;
    vp_vec3f_t target_position_ned_m;
    float horizontal_distance_to_waypoint_m;
    float vertical_distance_to_waypoint_m;
    float speed_m_s;
    vp_position_controller_output_t position;
    vp_mission_update_result_t mission;
} vp_mission_guidance_output_t;

/*
 * Converts the active waypoint to local NED, advances mission policy using
 * horizontal/vertical position and total-speed acceptance limits, then
 * requests a bounded velocity setpoint.
 * No actuator output or RTL/LAND guidance is performed here.
 */
vp_result_t vp_mission_guidance_step(
    vp_mission_t *mission,
    const vp_navigation_t *navigation,
    vp_position_controller_t *position_controller,
    const vp_mission_guidance_input_t *input,
    vp_mission_guidance_output_t *out_output);

#endif /* VEGAPILOT_MISSION_GUIDANCE_H */
