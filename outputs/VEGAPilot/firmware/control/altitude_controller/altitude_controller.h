#ifndef VEGAPILOT_CONTROL_ALTITUDE_CONTROLLER_H
#define VEGAPILOT_CONTROL_ALTITUDE_CONTROLLER_H

#include "../pid/pid.h"

typedef struct {
    vp_pid_config_t altitude;
    vp_pid_config_t vertical_velocity;
    float maximum_vertical_velocity_m_s;
    float maximum_vertical_acceleration_m_s2;
} vp_altitude_controller_config_t;

typedef struct {
    vp_pid_t altitude;
    vp_pid_t vertical_velocity;
    float maximum_vertical_velocity_m_s;
    float maximum_vertical_acceleration_m_s2;
} vp_altitude_controller_t;

typedef struct {
    float vertical_velocity_setpoint_m_s;
    float vertical_acceleration_setpoint_m_s2;
    bool vertical_velocity_limited;
    bool vertical_acceleration_limited;
    vp_pid_output_t altitude_axis;
    vp_pid_output_t vertical_velocity_axis;
} vp_altitude_controller_output_t;

vp_result_t vp_altitude_controller_initialize(
    const vp_altitude_controller_config_t *config,
    vp_altitude_controller_t *out_controller);
vp_result_t vp_altitude_controller_reset(vp_altitude_controller_t *controller);
vp_result_t vp_altitude_controller_set_enabled(
    vp_altitude_controller_t *controller,
    bool enabled);
vp_result_t vp_altitude_controller_set_hold(
    vp_altitude_controller_t *controller,
    bool hold);

/*
 * Altitude and vertical velocity use positive-up SI units. The desired and
 * measured altitudes must share the same reference. For NED state, negate the
 * Down position/velocity before calling this controller. Health flags must
 * come from validated estimator/sensor status; this module does not estimate
 * altitude or select/exit flight modes.
 */
vp_result_t vp_altitude_controller_step(
    vp_altitude_controller_t *controller,
    float desired_altitude_m,
    float measured_altitude_m,
    float measured_vertical_velocity_m_s,
    bool altitude_valid,
    bool vertical_state_valid,
    float dt_s,
    vp_altitude_controller_output_t *out_output);

/* Feed downstream-achieved velocity and acceleration back for anti-windup. */
vp_result_t vp_altitude_controller_apply_tracking_feedback(
    vp_altitude_controller_t *controller,
    float achieved_vertical_velocity_m_s,
    float achieved_vertical_acceleration_m_s2,
    float dt_s);

#endif /* VEGAPILOT_CONTROL_ALTITUDE_CONTROLLER_H */
