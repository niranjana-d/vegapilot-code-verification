#ifndef VEGAPILOT_RTL_GUIDANCE_H
#define VEGAPILOT_RTL_GUIDANCE_H

#include "navigation.h"
#include "../control/position_controller/position_controller.h"

typedef enum {
    VP_RTL_PHASE_INACTIVE = 0,
    VP_RTL_PHASE_CLIMB,
    VP_RTL_PHASE_RETURN,
    VP_RTL_PHASE_COMPLETE,
    VP_RTL_PHASE_FAULT
} vp_rtl_phase_t;

typedef enum {
    VP_RTL_EVENT_NONE = 0,
    VP_RTL_EVENT_LAND_HANDOFF,
    VP_RTL_EVENT_NO_SAFE_GUIDANCE
} vp_rtl_event_t;

typedef struct {
    float altitude_above_home_m;
    float horizontal_acceptance_radius_m;
    float vertical_acceptance_tolerance_m;
    uint64_t maximum_phase_duration_us;
} vp_rtl_guidance_config_t;

typedef struct {
    vp_rtl_guidance_config_t config;
    vp_rtl_phase_t phase;
    vp_vec3f_t climb_hold_position_ned_m;
    uint64_t phase_started_us;
} vp_rtl_guidance_t;

typedef struct {
    bool navigation_valid;
    bool land_guidance_ready;
    vp_vec3f_t position_ned_m;
    float dt_s;
    uint64_t now_us;
} vp_rtl_guidance_input_t;

typedef struct {
    vp_rtl_event_t event;
    vp_rtl_phase_t phase;
    bool target_valid;
    vp_vec3f_t target_position_ned_m;
    vp_position_controller_output_t position;
} vp_rtl_guidance_output_t;

vp_result_t vp_rtl_guidance_initialize(
    const vp_rtl_guidance_config_t *config,
    vp_rtl_guidance_t *out_guidance);

/* Starts only with a valid captured home and caller-validated current position. */
vp_result_t vp_rtl_guidance_start(vp_rtl_guidance_t *guidance,
                                 const vp_navigation_t *navigation,
                                 vp_vec3f_t current_position_ned_m,
                                 uint64_t now_us);

/* Produces bounded position-controller setpoints; never commands actuators. */
vp_result_t vp_rtl_guidance_step(
    vp_rtl_guidance_t *guidance,
    vp_position_controller_t *position_controller,
    const vp_rtl_guidance_input_t *input,
    vp_rtl_guidance_output_t *out_output);

#endif /* VEGAPILOT_RTL_GUIDANCE_H */
