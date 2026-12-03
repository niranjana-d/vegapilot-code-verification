#ifndef VEGAPILOT_LANDING_GUIDANCE_H
#define VEGAPILOT_LANDING_GUIDANCE_H

#include "navigation.h"

typedef enum {
    VP_LANDING_PHASE_INACTIVE = 0,
    VP_LANDING_PHASE_DESCEND,
    VP_LANDING_PHASE_FLARE,
    VP_LANDING_PHASE_TOUCHDOWN_CONFIRM,
    VP_LANDING_PHASE_COMPLETE,
    VP_LANDING_PHASE_FAULT
} vp_landing_phase_t;

typedef enum {
    VP_LANDING_EVENT_NONE = 0,
    VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED,
    VP_LANDING_EVENT_NO_SAFE_GUIDANCE
} vp_landing_event_t;

typedef struct {
    float horizontal_acceptance_radius_m;
    float flare_height_above_ground_m;
    float descent_rate_m_s;
    float flare_descent_rate_m_s;
    float maximum_touchdown_vertical_speed_m_s;
    float maximum_step_dt_s;
    uint64_t touchdown_confirmation_us;
    uint64_t maximum_landing_duration_us;
} vp_landing_guidance_config_t;

typedef struct {
    vp_landing_guidance_config_t config;
    vp_landing_phase_t phase;
    float target_altitude_m;
    float ground_altitude_m;
    float touchdown_hold_altitude_m;
    uint64_t started_us;
    uint64_t last_update_us;
    uint64_t touchdown_started_us;
    bool touchdown_timer_valid;
} vp_landing_guidance_t;

typedef struct {
    bool navigation_valid;
    bool altitude_valid;
    bool vertical_state_valid;
    bool touchdown_detected;
    vp_vec3f_t position_ned_m;
    float altitude_m;
    float vertical_velocity_m_s; /* Positive up, same datum as altitude. */
    float dt_s;
    uint64_t now_us;
} vp_landing_guidance_input_t;

typedef struct {
    vp_landing_event_t event;
    vp_landing_phase_t phase;
    bool target_valid;
    vp_vec3f_t horizontal_target_ned_m;
    float target_altitude_m;
} vp_landing_guidance_output_t;

vp_result_t vp_landing_guidance_initialize(
    const vp_landing_guidance_config_t *config,
    vp_landing_guidance_t *out_guidance);

/* Requires a valid home and current local position inside the landing radius. */
vp_result_t vp_landing_guidance_start(
    vp_landing_guidance_t *guidance,
    const vp_navigation_t *navigation,
    vp_vec3f_t current_position_ned_m,
    float current_altitude_m,
    float ground_altitude_m,
    uint64_t now_us);

/* Caller supplies validated navigation, altitude, velocity and touchdown data. */
vp_result_t vp_landing_guidance_step(
    vp_landing_guidance_t *guidance,
    const vp_landing_guidance_input_t *input,
    vp_landing_guidance_output_t *out_output);

#endif /* VEGAPILOT_LANDING_GUIDANCE_H */
