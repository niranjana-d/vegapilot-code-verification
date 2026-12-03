#ifndef VEGAPILOT_MOTOR_MIXER_H
#define VEGAPILOT_MOTOR_MIXER_H

#include "../../interfaces/actuator.h"

typedef enum {
    VP_MOTOR_ROTATION_CW = 0,
    VP_MOTOR_ROTATION_CCW
} vp_motor_rotation_t;

typedef struct {
    uint32_t actuator_index;
    vp_vec3f_t position_body_m;
    vp_motor_rotation_t rotation;
    /* Configured contributions for roll, pitch and yaw control effort. */
    vp_vec3f_t control_contribution;
} vp_motor_mixer_motor_config_t;

typedef struct {
    vp_motor_mixer_motor_config_t motor[VP_MOTOR_COUNT];
    /* Normalized command range, constrained to the actuator's [0, 1]. */
    float minimum_demand;
    float maximum_demand;
} vp_motor_mixer_config_t;

typedef struct {
    vp_motor_mixer_config_t config;
} vp_motor_mixer_t;

typedef struct {
    vp_actuator_command_t actuator_command;
    float achieved_collective_thrust;
    vp_vec3f_t achieved_control_effort;
    float control_authority_scale;
    bool collective_limited;
    bool control_authority_limited;
    uint32_t saturated_motor_mask;
} vp_motor_mixer_output_t;

vp_result_t vp_motor_mixer_initialize(
    const vp_motor_mixer_config_t *config,
    vp_motor_mixer_t *out_mixer);

/*
 * Collective thrust is normalized. Effort axes are roll, pitch, yaw; their
 * units and contribution factors are defined together by the verified vehicle
 * configuration. `armed` comes from the authoritative safety state machine;
 * false always returns safe output.
 */
vp_result_t vp_motor_mixer_step(
    const vp_motor_mixer_t *mixer,
    float collective_thrust,
    vp_vec3f_t control_effort,
    bool armed,
    vp_motor_mixer_output_t *out_output);

#endif /* VEGAPILOT_MOTOR_MIXER_H */
