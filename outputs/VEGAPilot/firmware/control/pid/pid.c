#include "pid.h"

#include "../../math/math_utils.h"

static bool config_valid(const vp_pid_config_t *c)
{
    return c != 0 && vp_math_f32_is_finite(c->kp) &&
           vp_math_f32_is_finite(c->ki) && vp_math_f32_is_finite(c->kd) &&
           vp_math_f32_is_finite(c->derivative_time_constant_s) &&
           c->derivative_time_constant_s >= 0.0f &&
           vp_math_f32_is_finite(c->anti_windup_gain) &&
           c->anti_windup_gain >= 0.0f &&
           vp_math_f32_is_finite(c->minimum_dt_s) && c->minimum_dt_s > 0.0f &&
           vp_math_f32_is_finite(c->maximum_dt_s) &&
           c->maximum_dt_s >= c->minimum_dt_s &&
           vp_math_f32_is_finite(c->output_minimum) &&
           vp_math_f32_is_finite(c->output_maximum) &&
           c->output_minimum <= c->output_maximum &&
           vp_math_f32_is_finite(c->integrator_minimum) &&
           vp_math_f32_is_finite(c->integrator_maximum) &&
           c->integrator_minimum <= c->integrator_maximum;
}

static float clamp(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

static bool finite_output(float value)
{
    return vp_math_f32_is_finite(value);
}

vp_result_t vp_pid_initialize(const vp_pid_config_t *config,
                              vp_pid_t *out_pid)
{
    if (out_pid == 0 || !config_valid(config)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_pid = (vp_pid_t){0};
    out_pid->config = *config;
    return VP_RESULT_OK;
}

vp_result_t vp_pid_reset(vp_pid_t *pid)
{
    if (pid == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    pid->integrator = 0.0f;
    pid->derivative = 0.0f;
    pid->previous_measurement = 0.0f;
    pid->last_output = 0.0f;
    pid->last_unsaturated_output = 0.0f;
    pid->last_proportional = 0.0f;
    pid->has_previous_measurement = false;
    pid->saturated = false;
    pid->downstream_limited = false;
    return VP_RESULT_OK;
}

vp_result_t vp_pid_set_enabled(vp_pid_t *pid, const bool enabled)
{
    if (pid == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (pid->enabled != enabled) {
        pid->enabled = enabled;
        pid->has_previous_measurement = false;
        pid->derivative = 0.0f;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_pid_set_hold(vp_pid_t *pid, const bool hold)
{
    if (pid == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (pid->held != hold) {
        pid->held = hold;
        pid->has_previous_measurement = false;
        pid->derivative = 0.0f;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_pid_step(vp_pid_t *pid,
                        const float setpoint,
                        const float measurement,
                        const float dt_s,
                        vp_pid_output_t *out_output)
{
    float error;
    float proportional;
    float derivative = 0.0f;
    float integrator_candidate;
    float unsaturated;
    float output;
    float alpha;
    bool saturated;

    if (pid == 0 || out_output == 0 || !finite_output(setpoint) ||
        !finite_output(measurement) || !finite_output(dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!pid->enabled) {
        *out_output = (vp_pid_output_t){0.0f, 0.0f, false, false,
                                        pid->downstream_limited, false,
                                        pid->held};
        return VP_RESULT_NOT_READY;
    }
    if (pid->held) {
        *out_output = (vp_pid_output_t){pid->last_output,
                                        pid->last_unsaturated_output,
                                        pid->saturated || pid->downstream_limited,
                                        pid->saturated,
                                        pid->downstream_limited, true, true};
        return VP_RESULT_OK;
    }
    if (dt_s < pid->config.minimum_dt_s || dt_s > pid->config.maximum_dt_s) {
        return VP_RESULT_DATA_INVALID;
    }

    error = setpoint - measurement;
    proportional = pid->config.kp * error;
    if (pid->has_previous_measurement && pid->config.kd != 0.0f) {
        const float raw_derivative =
            -(measurement - pid->previous_measurement) / dt_s;
        alpha = pid->config.derivative_time_constant_s == 0.0f
                    ? 1.0f
                    : dt_s / (pid->config.derivative_time_constant_s + dt_s);
        derivative = pid->derivative + alpha * (raw_derivative - pid->derivative);
    }
    integrator_candidate = pid->integrator +
                           pid->config.ki * error * dt_s;
    unsaturated = proportional + integrator_candidate +
                  pid->config.kd * derivative;
    if (!finite_output(error) || !finite_output(proportional) ||
        !finite_output(derivative) || !finite_output(integrator_candidate) ||
        !finite_output(unsaturated)) {
        return VP_RESULT_DATA_INVALID;
    }

    /* Conditional integration: do not wind farther into output saturation. */
    if ((unsaturated > pid->config.output_maximum &&
         pid->config.ki * error > 0.0f) ||
        (unsaturated < pid->config.output_minimum &&
         pid->config.ki * error < 0.0f)) {
        integrator_candidate = pid->integrator;
        unsaturated = proportional + integrator_candidate +
                      pid->config.kd * derivative;
    }
    output = clamp(unsaturated, pid->config.output_minimum,
                   pid->config.output_maximum);
    saturated = output != unsaturated;

    /* Back-calculation unwinds the integrator when the output is clipped. */
    integrator_candidate += pid->config.anti_windup_gain *
                            (output - unsaturated) * dt_s;
    integrator_candidate = clamp(integrator_candidate,
                                 pid->config.integrator_minimum,
                                 pid->config.integrator_maximum);
    if (!finite_output(integrator_candidate)) {
        return VP_RESULT_DATA_INVALID;
    }

    pid->integrator = integrator_candidate;
    pid->derivative = derivative;
    pid->previous_measurement = measurement;
    pid->has_previous_measurement = true;
    pid->last_output = output;
    pid->last_unsaturated_output = unsaturated;
    pid->last_proportional = proportional;
    pid->saturated = saturated;
    *out_output = (vp_pid_output_t){output, unsaturated,
                                    saturated || pid->downstream_limited,
                                    saturated, pid->downstream_limited,
                                    true, false};
    return VP_RESULT_OK;
}

vp_result_t vp_pid_apply_tracking_feedback(vp_pid_t *pid,
                                           const float achieved_output,
                                           const float dt_s)
{
    float tracked_integrator;
    if (pid == 0 || !finite_output(achieved_output) ||
        !finite_output(dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!pid->enabled || pid->held) {
        return VP_RESULT_NOT_READY;
    }
    if (dt_s < pid->config.minimum_dt_s || dt_s > pid->config.maximum_dt_s) {
        return VP_RESULT_DATA_INVALID;
    }
    /* Local clipping was already handled in step(); apply only downstream delta. */
    tracked_integrator = pid->integrator + pid->config.anti_windup_gain *
                         (achieved_output - pid->last_output) * dt_s;
    if (!finite_output(tracked_integrator)) {
        return VP_RESULT_DATA_INVALID;
    }
    pid->integrator = clamp(tracked_integrator,
                            pid->config.integrator_minimum,
                            pid->config.integrator_maximum);
    pid->downstream_limited = achieved_output != pid->last_output;
    return VP_RESULT_OK;
}

vp_result_t vp_pid_track_output(vp_pid_t *pid, const float desired_output)
{
    float target_output;
    float integral;
    if (pid == 0 || !finite_output(desired_output)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!pid->enabled) {
        return VP_RESULT_NOT_READY;
    }
    target_output = clamp(desired_output, pid->config.output_minimum,
                          pid->config.output_maximum);
    /* The derivative is reset for transfer, so exclude it from the balance. */
    integral = target_output - pid->last_proportional;
    if (!finite_output(integral)) {
        return VP_RESULT_DATA_INVALID;
    }
    pid->integrator = clamp(integral, pid->config.integrator_minimum,
                            pid->config.integrator_maximum);
    pid->last_output = target_output;
    pid->last_unsaturated_output = target_output;
    pid->saturated = false;
    pid->downstream_limited = false;
    pid->has_previous_measurement = false;
    pid->derivative = 0.0f;
    return VP_RESULT_OK;
}
