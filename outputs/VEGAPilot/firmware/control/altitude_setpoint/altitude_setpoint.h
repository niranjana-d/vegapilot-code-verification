#ifndef VEGAPILOT_CONTROL_ALTITUDE_SETPOINT_H
#define VEGAPILOT_CONTROL_ALTITUDE_SETPOINT_H

#include "../../common/types.h"

typedef struct {
    float maximum_climb_rate_m_s;
    float command_deadband;
    float minimum_altitude_m;
    float maximum_altitude_m;
    float maximum_update_dt_s;
} vp_altitude_setpoint_config_t;

typedef struct {
    vp_altitude_setpoint_config_t config;
    float desired_altitude_m;
    bool initialized;
} vp_altitude_setpoint_t;

vp_result_t vp_altitude_setpoint_initialize(
    const vp_altitude_setpoint_config_t *config,
    vp_altitude_setpoint_t *out_setpoint);

vp_result_t vp_altitude_setpoint_capture(
    vp_altitude_setpoint_t *setpoint,
    float current_altitude_m,
    bool altitude_valid,
    bool vertical_state_valid);

/* Command is normalized [-1,+1]; positive commands climb. */
vp_result_t vp_altitude_setpoint_update(
    vp_altitude_setpoint_t *setpoint,
    float normalized_vertical_command,
    float dt_s,
    float *out_desired_altitude_m);

vp_result_t vp_altitude_setpoint_set_absolute(
    vp_altitude_setpoint_t *setpoint,
    float desired_altitude_m);

vp_result_t vp_altitude_setpoint_clear(vp_altitude_setpoint_t *setpoint);

#endif /* VEGAPILOT_CONTROL_ALTITUDE_SETPOINT_H */
