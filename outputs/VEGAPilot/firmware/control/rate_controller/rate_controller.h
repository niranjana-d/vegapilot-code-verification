#ifndef VEGAPILOT_RATE_CONTROLLER_H
#define VEGAPILOT_RATE_CONTROLLER_H

#include "../pid/pid.h"

typedef enum {
    VP_RATE_AXIS_ROLL = 0,
    VP_RATE_AXIS_PITCH,
    VP_RATE_AXIS_YAW,
    VP_RATE_AXIS_COUNT
} vp_rate_axis_t;

enum {
    VP_RATE_LIMITED_ROLL = 1U << VP_RATE_AXIS_ROLL,
    VP_RATE_LIMITED_PITCH = 1U << VP_RATE_AXIS_PITCH,
    VP_RATE_LIMITED_YAW = 1U << VP_RATE_AXIS_YAW
};

typedef struct {
    vp_pid_config_t axis[VP_RATE_AXIS_COUNT];
} vp_rate_controller_config_t;

typedef struct {
    vp_pid_t axis[VP_RATE_AXIS_COUNT];
} vp_rate_controller_t;

typedef struct {
    /* Per-axis control effort; units/ranges are agreed with the mixer config. */
    vp_vec3f_t control_effort;
    uint32_t saturated_axes;
    uint32_t output_limited_axes;
    uint32_t downstream_limited_axes;
    vp_pid_output_t axis_output[VP_RATE_AXIS_COUNT];
} vp_rate_controller_output_t;

vp_result_t vp_rate_controller_initialize(
    const vp_rate_controller_config_t *config,
    vp_rate_controller_t *out_controller);
vp_result_t vp_rate_controller_reset(vp_rate_controller_t *controller);
vp_result_t vp_rate_controller_set_enabled(vp_rate_controller_t *controller,
                                           bool enabled);
vp_result_t vp_rate_controller_set_hold(vp_rate_controller_t *controller,
                                        bool hold);

/* Desired and measured body rates use FRD axes and radians/second. */
vp_result_t vp_rate_controller_step(
    vp_rate_controller_t *controller,
    vp_vec3f_t desired_rate_body_frd_rad_s,
    vp_vec3f_t measured_rate_body_frd_rad_s,
    float dt_s,
    vp_rate_controller_output_t *out_output);

/* Apply achieved mixer effort independently to roll, pitch and yaw loops. */
vp_result_t vp_rate_controller_apply_tracking_feedback(
    vp_rate_controller_t *controller,
    vp_vec3f_t achieved_control_effort,
    float dt_s);

vp_result_t vp_rate_controller_track_output(
    vp_rate_controller_t *controller,
    vp_vec3f_t desired_control_effort);

#endif /* VEGAPILOT_RATE_CONTROLLER_H */
