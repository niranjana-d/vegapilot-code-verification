#ifndef VEGAPILOT_SYSTEM_ACCELERATION_TO_ATTITUDE_BINDING_H
#define VEGAPILOT_SYSTEM_ACCELERATION_TO_ATTITUDE_BINDING_H

#include "../common/types.h"

/* Caller supplies a verified vehicle/actuator calibration. This callback is
 * bounded, deterministic, and must not perform transport or actuator I/O. */
typedef vp_result_t (*vp_collective_for_thrust_acceleration_fn)(
    void *context,
    float requested_thrust_acceleration_m_s2,
    float *out_collective_thrust_normalized);
typedef vp_result_t (*vp_thrust_acceleration_for_collective_fn)(
    void *context,
    float collective_thrust_normalized,
    float *out_thrust_acceleration_m_s2);

typedef struct {
    float gravity_m_s2;
    float maximum_tilt_rad;
    float minimum_vertical_thrust_acceleration_m_s2;
    float minimum_quaternion_norm;
    vp_collective_for_thrust_acceleration_fn map_thrust_acceleration;
    vp_thrust_acceleration_for_collective_fn
        get_thrust_acceleration_for_collective;
    void *thrust_map_context;
} vp_acceleration_to_attitude_config_t;

typedef struct {
    vp_acceleration_to_attitude_config_t config;
} vp_acceleration_to_attitude_binding_t;

typedef struct {
    vp_vec3f_t desired_acceleration_ned_m_s2;
    float desired_yaw_rad;
} vp_acceleration_to_attitude_input_t;

typedef struct {
    vp_quatf_t desired_attitude_body_to_ned;
    float collective_thrust_normalized;
    float requested_thrust_acceleration_m_s2;
    float achieved_thrust_acceleration_m_s2;
    vp_vec3f_t thrust_direction_ned;
    vp_vec3f_t achieved_acceleration_ned_m_s2;
    bool tilt_limited;
} vp_acceleration_to_attitude_output_t;

vp_result_t vp_acceleration_to_attitude_binding_initialize(
    const vp_acceleration_to_attitude_config_t *config,
    vp_acceleration_to_attitude_binding_t *out_binding);

/* Converts NED acceleration plus a heading target into body-FRD-to-NED
 * attitude and calibrated normalized collective thrust. */
vp_result_t vp_acceleration_to_attitude_binding_step(
    const vp_acceleration_to_attitude_binding_t *binding,
    const vp_acceleration_to_attitude_input_t *input,
    vp_acceleration_to_attitude_output_t *out_output);

/* Re-evaluate thrust tracking after the mixer has limited collective demand. */
vp_result_t vp_acceleration_to_attitude_binding_apply_mixer_feedback(
    const vp_acceleration_to_attitude_binding_t *binding,
    float achieved_collective_thrust_normalized,
    vp_acceleration_to_attitude_output_t *in_out_output);

#endif /* VEGAPILOT_SYSTEM_ACCELERATION_TO_ATTITUDE_BINDING_H */
