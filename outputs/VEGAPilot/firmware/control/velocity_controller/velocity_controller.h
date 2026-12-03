#ifndef VEGAPILOT_VELOCITY_CONTROLLER_H
#define VEGAPILOT_VELOCITY_CONTROLLER_H

#include "../pid/pid.h"

typedef enum {
    VP_VELOCITY_AXIS_NORTH = 0,
    VP_VELOCITY_AXIS_EAST,
    VP_VELOCITY_AXIS_DOWN,
    VP_VELOCITY_AXIS_COUNT
} vp_velocity_axis_t;

enum {
    VP_ACCEL_LIMITED_NORTH = 1U << VP_VELOCITY_AXIS_NORTH,
    VP_ACCEL_LIMITED_EAST = 1U << VP_VELOCITY_AXIS_EAST,
    VP_ACCEL_LIMITED_DOWN = 1U << VP_VELOCITY_AXIS_DOWN
};

typedef struct {
    vp_pid_config_t axis[VP_VELOCITY_AXIS_COUNT];
    float maximum_velocity_m_s;
    float maximum_acceleration_m_s2;
} vp_velocity_controller_config_t;

typedef struct {
    vp_pid_t axis[VP_VELOCITY_AXIS_COUNT];
    float maximum_velocity_m_s;
    float maximum_acceleration_m_s2;
} vp_velocity_controller_t;

typedef struct {
    vp_vec3f_t velocity_setpoint_ned_m_s;
    vp_vec3f_t acceleration_setpoint_ned_m_s2;
    bool velocity_limited;
    bool acceleration_magnitude_limited;
    uint32_t acceleration_limited_axes;
    vp_pid_output_t axis_output[VP_VELOCITY_AXIS_COUNT];
} vp_velocity_controller_output_t;

vp_result_t vp_velocity_controller_initialize(
    const vp_velocity_controller_config_t *config,
    vp_velocity_controller_t *out_controller);
vp_result_t vp_velocity_controller_reset(vp_velocity_controller_t *controller);
vp_result_t vp_velocity_controller_set_enabled(
    vp_velocity_controller_t *controller,
    bool enabled);
vp_result_t vp_velocity_controller_set_hold(
    vp_velocity_controller_t *controller,
    bool hold);

/* NED velocities in m/s; acceleration output is NED in m/s^2. */
vp_result_t vp_velocity_controller_step(
    vp_velocity_controller_t *controller,
    vp_vec3f_t desired_velocity_ned_m_s,
    vp_vec3f_t measured_velocity_ned_m_s,
    float dt_s,
    vp_velocity_controller_output_t *out_output);

/* Feed acceleration actually achieved after downstream attitude/thrust limits. */
vp_result_t vp_velocity_controller_apply_tracking_feedback(
    vp_velocity_controller_t *controller,
    vp_vec3f_t achieved_acceleration_ned_m_s2,
    float dt_s);

#endif /* VEGAPILOT_VELOCITY_CONTROLLER_H */
