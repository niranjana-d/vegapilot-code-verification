#ifndef VEGAPILOT_POSITION_CONTROLLER_H
#define VEGAPILOT_POSITION_CONTROLLER_H

#include "../pid/pid.h"

typedef enum {
    VP_POSITION_AXIS_NORTH = 0,
    VP_POSITION_AXIS_EAST,
    VP_POSITION_AXIS_DOWN,
    VP_POSITION_AXIS_COUNT
} vp_position_axis_t;

enum {
    VP_POSITION_VELOCITY_LIMITED_NORTH = 1U << VP_POSITION_AXIS_NORTH,
    VP_POSITION_VELOCITY_LIMITED_EAST = 1U << VP_POSITION_AXIS_EAST,
    VP_POSITION_VELOCITY_LIMITED_DOWN = 1U << VP_POSITION_AXIS_DOWN
};

typedef struct {
    vp_pid_config_t axis[VP_POSITION_AXIS_COUNT];
    float maximum_velocity_m_s;
    float maximum_acceleration_m_s2;
} vp_position_controller_config_t;

typedef struct {
    vp_pid_t axis[VP_POSITION_AXIS_COUNT];
    float maximum_velocity_m_s;
    float maximum_acceleration_m_s2;
    vp_vec3f_t previous_velocity_setpoint_ned_m_s;
} vp_position_controller_t;

typedef struct {
    vp_vec3f_t velocity_setpoint_ned_m_s;
    bool velocity_magnitude_limited;
    bool acceleration_slew_limited;
    uint32_t velocity_limited_axes;
    vp_pid_output_t axis_output[VP_POSITION_AXIS_COUNT];
} vp_position_controller_output_t;

vp_result_t vp_position_controller_initialize(
    const vp_position_controller_config_t *config,
    vp_position_controller_t *out_controller);
vp_result_t vp_position_controller_reset(vp_position_controller_t *controller);
vp_result_t vp_position_controller_set_enabled(
    vp_position_controller_t *controller,
    bool enabled);
vp_result_t vp_position_controller_set_hold(
    vp_position_controller_t *controller,
    bool hold);

/* NED positions in meters; output is bounded NED velocity in m/s. */
vp_result_t vp_position_controller_step(
    vp_position_controller_t *controller,
    vp_vec3f_t desired_position_ned_m,
    vp_vec3f_t measured_position_ned_m,
    float dt_s,
    vp_position_controller_output_t *out_output);

#endif /* VEGAPILOT_POSITION_CONTROLLER_H */
