#ifndef VEGAPILOT_LANDING_CONTROLLER_BINDING_H
#define VEGAPILOT_LANDING_CONTROLLER_BINDING_H

#include "landing_guidance.h"
#include "../control/altitude_controller/altitude_controller.h"
#include "../control/position_controller/position_controller.h"

typedef struct {
    bool navigation_valid;
    bool altitude_valid;
    bool vertical_state_valid;
    vp_vec3f_t position_ned_m;
    float altitude_m;
    float vertical_velocity_m_s;
    float dt_s;
} vp_landing_controller_binding_input_t;

typedef struct {
    bool target_applied;
    vp_position_controller_output_t position;
    vp_altitude_controller_output_t altitude;
} vp_landing_controller_binding_output_t;

/*
 * Apply one active landing target to bounded horizontal position and altitude
 * controllers. Controller state is committed only if both updates succeed.
 */
vp_result_t vp_landing_controller_binding_step(
    vp_position_controller_t *position_controller,
    vp_altitude_controller_t *altitude_controller,
    const vp_landing_guidance_output_t *guidance_output,
    const vp_landing_controller_binding_input_t *input,
    vp_landing_controller_binding_output_t *out_output);

#endif /* VEGAPILOT_LANDING_CONTROLLER_BINDING_H */
