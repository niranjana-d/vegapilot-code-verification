#include "altitude_mode_runtime.h"

#include "../math/math_utils.h"

static bool throttle_calibration_valid(
    const vp_altitude_throttle_calibration_t *calibration)
{
    return calibration != 0 &&
           vp_math_f32_is_finite(calibration->minimum) &&
           vp_math_f32_is_finite(calibration->neutral) &&
           vp_math_f32_is_finite(calibration->maximum) &&
           calibration->minimum >= 0.0f &&
           calibration->minimum < calibration->neutral &&
           calibration->neutral < calibration->maximum &&
           calibration->maximum <= 1.0f;
}

vp_result_t vp_altitude_mode_runtime_initialize(
    const vp_altitude_mode_runtime_config_t *config,
    vp_altitude_mode_runtime_t *out_runtime)
{
    vp_altitude_mode_runtime_t candidate = {0};
    vp_result_t result;

    if (config == 0 || out_runtime == 0 ||
        !throttle_calibration_valid(&config->throttle))
        return VP_RESULT_INVALID_ARGUMENT;
    result = vp_flight_modes_initialize(&candidate.modes);
    if (result != VP_RESULT_OK) return result;
    result = vp_altitude_hold_initialize(&config->controller,
                                         &candidate.altitude_hold);
    if (result != VP_RESULT_OK) return result;
    result = vp_altitude_setpoint_initialize(&config->setpoint,
                                             &candidate.altitude_setpoint);
    if (result != VP_RESULT_OK) return result;
    candidate.throttle_calibration = config->throttle;
    *out_runtime = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_mode_runtime_select(
    vp_altitude_mode_runtime_t *runtime,
    const vp_flight_mode_t requested_mode,
    const vp_flight_readiness_t *readiness,
    const float current_altitude_m,
    vp_flight_mode_transition_t *out_transition)
{
    vp_altitude_mode_runtime_t candidate;
    vp_flight_mode_transition_t transition = {0};
    vp_result_t result;

    if (runtime == 0 || readiness == 0 || out_transition == 0)
        return VP_RESULT_INVALID_ARGUMENT;
    candidate = *runtime;
    result = vp_flight_modes_select(&candidate.modes, requested_mode,
                                    readiness, &transition);
    if (result != VP_RESULT_OK) {
        *out_transition = transition;
        return result;
    }

    if (transition.capture_altitude_on_entry) {
        result = vp_altitude_hold_capture(
            &candidate.altitude_hold, current_altitude_m,
            readiness->altitude_valid, readiness->vertical_state_valid);
        if (result == VP_RESULT_OK) {
            result = vp_altitude_setpoint_capture(
                &candidate.altitude_setpoint, current_altitude_m,
                readiness->altitude_valid, readiness->vertical_state_valid);
        }
        if (result != VP_RESULT_OK) {
            transition.current_mode = runtime->modes.flight_mode;
            transition.mode_changed = false;
            transition.capture_altitude_on_entry = false;
            *out_transition = transition;
            return result;
        }
    } else if (transition.mode_changed &&
               transition.previous_mode == VP_FLIGHT_MODE_ALT_HOLD) {
        result = vp_altitude_hold_exit(&candidate.altitude_hold);
        if (result == VP_RESULT_OK)
            result = vp_altitude_setpoint_clear(&candidate.altitude_setpoint);
        if (result != VP_RESULT_OK) {
            transition.current_mode = runtime->modes.flight_mode;
            transition.mode_changed = false;
            *out_transition = transition;
            return result;
        }
    }

    *runtime = candidate;
    *out_transition = transition;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_mode_runtime_arm(
    vp_altitude_mode_runtime_t *runtime,
    const vp_flight_readiness_t *readiness,
    const float current_altitude_m,
    uint32_t *out_failure_reasons)
{
    vp_altitude_mode_runtime_t candidate;
    vp_result_t result;

    if (runtime == 0 || readiness == 0 || out_failure_reasons == 0)
        return VP_RESULT_INVALID_ARGUMENT;
    candidate = *runtime;
    result = vp_flight_modes_arm(&candidate.modes, readiness,
                                 out_failure_reasons);
    if (result != VP_RESULT_OK) return result;

    if (candidate.modes.flight_mode == VP_FLIGHT_MODE_ALT_HOLD) {
        result = vp_altitude_hold_capture(
            &candidate.altitude_hold, current_altitude_m,
            readiness->altitude_valid, readiness->vertical_state_valid);
        if (result == VP_RESULT_OK) {
            result = vp_altitude_setpoint_capture(
                &candidate.altitude_setpoint, current_altitude_m,
                readiness->altitude_valid, readiness->vertical_state_valid);
        }
        if (result != VP_RESULT_OK) {
            candidate.modes.safety_state = VP_VEHICLE_DISARMED;
            *out_failure_reasons |= VP_MODE_FAIL_ALTITUDE;
            return result;
        }
    }
    *runtime = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_mode_runtime_disarm(
    vp_altitude_mode_runtime_t *runtime)
{
    vp_altitude_mode_runtime_t candidate;
    vp_result_t result;

    if (runtime == 0) return VP_RESULT_INVALID_ARGUMENT;
    candidate = *runtime;
    result = vp_flight_modes_disarm(&candidate.modes);
    if (result != VP_RESULT_OK) return result;
    if (candidate.modes.flight_mode == VP_FLIGHT_MODE_ALT_HOLD) {
        result = vp_altitude_hold_exit(&candidate.altitude_hold);
        if (result != VP_RESULT_OK) return result;
        result = vp_altitude_setpoint_clear(&candidate.altitude_setpoint);
        if (result != VP_RESULT_OK) return result;
    }
    *runtime = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_mode_runtime_set_target(
    vp_altitude_mode_runtime_t *runtime,
    const float target_altitude_m)
{
    if (runtime == 0) return VP_RESULT_INVALID_ARGUMENT;
    if (runtime->modes.safety_state != VP_VEHICLE_ARMED ||
        runtime->modes.flight_mode != VP_FLIGHT_MODE_ALT_HOLD) {
        return VP_RESULT_NOT_READY;
    }
    {
        vp_altitude_mode_runtime_t candidate = *runtime;
        vp_result_t result = vp_altitude_setpoint_set_absolute(
            &candidate.altitude_setpoint, target_altitude_m);
        if (result != VP_RESULT_OK) return result;
        result = vp_altitude_hold_set_target(&candidate.altitude_hold,
                                             target_altitude_m);
        if (result != VP_RESULT_OK) return result;
        *runtime = candidate;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_mode_runtime_update_vertical_command(
    vp_altitude_mode_runtime_t *runtime,
    const float normalized_vertical_command,
    const float dt_s)
{
    vp_altitude_mode_runtime_t candidate;
    float target_altitude_m = 0.0f;
    vp_result_t result;

    if (runtime == 0) return VP_RESULT_INVALID_ARGUMENT;
    if (runtime->modes.safety_state != VP_VEHICLE_ARMED ||
        runtime->modes.flight_mode != VP_FLIGHT_MODE_ALT_HOLD) {
        return VP_RESULT_NOT_READY;
    }
    candidate = *runtime;
    result = vp_altitude_setpoint_update(
        &candidate.altitude_setpoint, normalized_vertical_command, dt_s,
        &target_altitude_m);
    if (result != VP_RESULT_OK) return result;
    result = vp_altitude_hold_set_target(&candidate.altitude_hold,
                                         target_altitude_m);
    if (result != VP_RESULT_OK) return result;
    *runtime = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_altitude_mode_runtime_update_receiver(
    vp_altitude_mode_runtime_t *runtime,
    const vp_receiver_sample_t *sample,
    const vp_receiver_health_snapshot_t *receiver_health,
    const float dt_s)
{
    float command;
    const vp_altitude_throttle_calibration_t *calibration;

    if (runtime == 0 || sample == 0 || receiver_health == 0 ||
        !vp_math_f32_is_finite(dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (runtime->modes.safety_state != VP_VEHICLE_ARMED ||
        runtime->modes.flight_mode != VP_FLIGHT_MODE_ALT_HOLD) {
        return VP_RESULT_NOT_READY;
    }
    if (!receiver_health->receiver_valid || !receiver_health->receiver_fresh ||
        !receiver_health->receiver_healthy ||
        !receiver_health->control_input_valid || !sample->timestamp_valid ||
        !sample->source_valid ||
        (sample->receiver_failsafe_valid && sample->receiver_failsafe) ||
        sample->sample_time_us != receiver_health->sample_time_us ||
        (sample->valid_fields & VP_RC_HAS_THROTTLE) == 0U ||
        (receiver_health->valid_fields & VP_RC_HAS_THROTTLE) == 0U) {
        return VP_RESULT_NOT_READY;
    }
    if (!vp_math_f32_is_finite(sample->throttle) || sample->throttle < 0.0f ||
        sample->throttle > 1.0f) {
        return VP_RESULT_DATA_INVALID;
    }

    calibration = &runtime->throttle_calibration;
    if (sample->throttle <= calibration->neutral) {
        command = (sample->throttle - calibration->neutral) /
                  (calibration->neutral - calibration->minimum);
        if (command < -1.0f) command = -1.0f;
    } else {
        command = (sample->throttle - calibration->neutral) /
                  (calibration->maximum - calibration->neutral);
        if (command > 1.0f) command = 1.0f;
    }
    if (calibration->inverted) command = -command;
    return vp_altitude_mode_runtime_update_vertical_command(runtime, command,
                                                            dt_s);
}

vp_result_t vp_altitude_mode_runtime_step(
    vp_altitude_mode_runtime_t *runtime,
    const float measured_altitude_m,
    const float measured_vertical_velocity_m_s,
    const bool altitude_valid,
    const bool vertical_state_valid,
    const float dt_s,
    vp_altitude_controller_output_t *out_output)
{
    if (runtime == 0 || out_output == 0) return VP_RESULT_INVALID_ARGUMENT;
    if (runtime->modes.safety_state != VP_VEHICLE_ARMED ||
        runtime->modes.flight_mode != VP_FLIGHT_MODE_ALT_HOLD) {
        *out_output = (vp_altitude_controller_output_t){0};
        return VP_RESULT_NOT_READY;
    }
    return vp_altitude_hold_step(
        &runtime->altitude_hold, measured_altitude_m,
        measured_vertical_velocity_m_s, altitude_valid, vertical_state_valid,
        dt_s, out_output);
}

vp_result_t vp_altitude_mode_runtime_apply_tracking_feedback(
    vp_altitude_mode_runtime_t *runtime,
    const float achieved_vertical_velocity_m_s,
    const float achieved_vertical_acceleration_m_s2,
    const float dt_s)
{
    if (runtime == 0) return VP_RESULT_INVALID_ARGUMENT;
    if (runtime->modes.safety_state != VP_VEHICLE_ARMED ||
        runtime->modes.flight_mode != VP_FLIGHT_MODE_ALT_HOLD) {
        return VP_RESULT_NOT_READY;
    }
    return vp_altitude_hold_apply_tracking_feedback(
        &runtime->altitude_hold, achieved_vertical_velocity_m_s,
        achieved_vertical_acceleration_m_s2, dt_s);
}
