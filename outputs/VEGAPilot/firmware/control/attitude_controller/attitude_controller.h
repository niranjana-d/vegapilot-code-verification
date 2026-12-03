#ifndef VEGAPILOT_ATTITUDE_CONTROLLER_H
#define VEGAPILOT_ATTITUDE_CONTROLLER_H

#include "../../common/types.h"

typedef struct {
    /* Proportional gains in (rad/s)/rad, ordered roll/pitch/yaw. */
    vp_vec3f_t rate_gain_per_rad;
    vp_vec3f_t maximum_rate_body_frd_rad_s;
    float minimum_quaternion_norm;
} vp_attitude_controller_config_t;

typedef struct {
    vp_attitude_controller_config_t config;
    vp_vec3f_t last_desired_rate_body_frd_rad_s;
    bool enabled;
    bool held;
} vp_attitude_controller_t;

typedef struct {
    /* Error rotation is expressed from current body FRD toward desired body. */
    vp_quatf_t attitude_error;
    vp_vec3f_t desired_rate_body_frd_rad_s;
    uint32_t limited_axes;
    bool enabled;
    bool held;
} vp_attitude_controller_output_t;

enum {
    VP_ATTITUDE_LIMITED_ROLL = 1U << 0,
    VP_ATTITUDE_LIMITED_PITCH = 1U << 1,
    VP_ATTITUDE_LIMITED_YAW = 1U << 2
};

vp_result_t vp_attitude_controller_initialize(
    const vp_attitude_controller_config_t *config,
    vp_attitude_controller_t *out_controller);
vp_result_t vp_attitude_controller_reset(vp_attitude_controller_t *controller);
vp_result_t vp_attitude_controller_set_enabled(
    vp_attitude_controller_t *controller,
    bool enabled);
vp_result_t vp_attitude_controller_set_hold(
    vp_attitude_controller_t *controller,
    bool hold);

/* Both attitudes are normalized body-FRD-to-NED quaternions. */
vp_result_t vp_attitude_controller_step(
    vp_attitude_controller_t *controller,
    vp_quatf_t desired_attitude_body_to_ned,
    vp_quatf_t estimated_attitude_body_to_ned,
    vp_attitude_controller_output_t *out_output);

#endif /* VEGAPILOT_ATTITUDE_CONTROLLER_H */
