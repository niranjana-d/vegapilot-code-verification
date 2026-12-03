#ifndef VEGAPILOT_CONTROL_PID_H
#define VEGAPILOT_CONTROL_PID_H

#include "../../common/types.h"

typedef struct {
    float kp;
    float ki;
    float kd;
    float derivative_time_constant_s;
    float anti_windup_gain;
    float minimum_dt_s;
    float maximum_dt_s;
    float output_minimum;
    float output_maximum;
    float integrator_minimum;
    float integrator_maximum;
} vp_pid_config_t;

typedef struct {
    float output;
    float unsaturated_output;
    bool saturated;
    bool output_limited;
    bool downstream_limited;
    bool enabled;
    bool held;
} vp_pid_output_t;

/* Fixed-size controller state. Gains/limits are supplied by configuration. */
typedef struct {
    vp_pid_config_t config;
    float integrator;
    float derivative;
    float previous_measurement;
    float last_output;
    float last_unsaturated_output;
    float last_proportional;
    bool has_previous_measurement;
    bool enabled;
    bool held;
    bool saturated;
    bool downstream_limited;
} vp_pid_t;

vp_result_t vp_pid_initialize(const vp_pid_config_t *config,
                              vp_pid_t *out_pid);
vp_result_t vp_pid_reset(vp_pid_t *pid);
vp_result_t vp_pid_set_enabled(vp_pid_t *pid, bool enabled);
vp_result_t vp_pid_set_hold(vp_pid_t *pid, bool hold);

/*
 * Derivative is on measurement to avoid setpoint kick. Disabled controllers
 * return NOT_READY with zero output; held controllers return the prior output.
 */
vp_result_t vp_pid_step(vp_pid_t *pid,
                        float setpoint,
                        float measurement,
                        float dt_s,
                        vp_pid_output_t *out_output);

/* Feed downstream-achieved output back for outer-loop anti-windup. */
vp_result_t vp_pid_apply_tracking_feedback(vp_pid_t *pid,
                                           float achieved_output,
                                           float dt_s);

/* Initialize the integrator for a requested output before a mode transfer. */
vp_result_t vp_pid_track_output(vp_pid_t *pid, float desired_output);

#endif /* VEGAPILOT_CONTROL_PID_H */
