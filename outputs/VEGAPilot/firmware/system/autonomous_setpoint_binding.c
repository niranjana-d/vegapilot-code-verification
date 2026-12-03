#include "autonomous_setpoint_binding.h"

#include <math.h>
#include <string.h>

static bool finite_vec3(vp_vec3f_t value)
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static vp_result_t landing_acceleration(
    vp_autonomous_setpoint_binding_t *binding,
    const vp_autonomous_setpoint_binding_input_t *input,
    const vp_landing_runtime_output_t *landing,
    vp_vec3f_t *out_acceleration)
{
    vp_velocity_controller_t candidate = binding->return_velocity_controller;
    vp_vec3f_t desired_velocity;
    vp_velocity_controller_output_t velocity_output = {0};
    vp_result_t result;

    if (landing == NULL || !input->velocity_valid) {
        return VP_RESULT_NOT_READY;
    }
    if (input->landing_status != VP_RESULT_OK) return input->landing_status;
    if (!landing->controllers.target_applied) return VP_RESULT_NOT_READY;
    if (!isfinite(landing->controllers.altitude.vertical_velocity_setpoint_m_s) ||
        !isfinite(landing->controllers.altitude.vertical_acceleration_setpoint_m_s2) ||
        !finite_vec3(landing->controllers.position.velocity_setpoint_ned_m_s) ||
        !finite_vec3(input->measured_velocity_ned_m_s)) {
        return VP_RESULT_DATA_INVALID;
    }

    desired_velocity = landing->controllers.position.velocity_setpoint_ned_m_s;
    desired_velocity.z = 0.0f;
    {
        vp_vec3f_t measured_horizontal_velocity =
            input->measured_velocity_ned_m_s;
        measured_horizontal_velocity.z = 0.0f;
        result = vp_pid_reset(
            &candidate.axis[VP_VELOCITY_AXIS_DOWN]);
        if (result != VP_RESULT_OK) return result;
        result = vp_velocity_controller_step(
            &candidate, desired_velocity, measured_horizontal_velocity,
            input->dt_s, &velocity_output);
    }
    if (result != VP_RESULT_OK) return result;
    result = vp_pid_reset(&candidate.axis[VP_VELOCITY_AXIS_DOWN]);
    if (result != VP_RESULT_OK) return result;
    velocity_output.acceleration_setpoint_ned_m_s2.z =
        -landing->controllers.altitude.vertical_acceleration_setpoint_m_s2;
    *out_acceleration = velocity_output.acceleration_setpoint_ned_m_s2;
    binding->return_velocity_controller = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_autonomous_setpoint_binding_initialize(
    const vp_autonomous_setpoint_binding_config_t *config,
    vp_autonomous_setpoint_binding_t *out_binding)
{
    vp_autonomous_setpoint_binding_t binding = {0};
    vp_result_t result;
    if (config == NULL || out_binding == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_velocity_controller_initialize(
        &config->return_velocity_controller,
        &binding.return_velocity_controller);
    if (result != VP_RESULT_OK) return result;
    result = vp_velocity_controller_set_enabled(
        &binding.return_velocity_controller, true);
    if (result != VP_RESULT_OK) return result;
    *out_binding = binding;
    return VP_RESULT_OK;
}

vp_result_t vp_autonomous_setpoint_binding_reset(
    vp_autonomous_setpoint_binding_t *binding)
{
    vp_velocity_controller_t candidate;
    vp_result_t result;
    if (binding == NULL) return VP_RESULT_INVALID_ARGUMENT;
    candidate = binding->return_velocity_controller;
    result = vp_velocity_controller_reset(&candidate);
    if (result != VP_RESULT_OK) return result;
    binding->return_velocity_controller = candidate;
    binding->mode_valid = false;
    return VP_RESULT_OK;
}

vp_result_t vp_autonomous_setpoint_binding_step(
    vp_autonomous_setpoint_binding_t *binding,
    const vp_autonomous_setpoint_binding_input_t *input,
    vp_autonomous_control_binding_input_t *out_control_input)
{
    vp_autonomous_control_binding_input_t output = {0};
    vp_autonomous_setpoint_binding_t candidate;
    vp_vec3f_t acceleration = {0};
    bool mode_changed;
    vp_result_t result = VP_RESULT_NOT_READY;

    if (out_control_input == NULL) return VP_RESULT_INVALID_ARGUMENT;
    *out_control_input = output;
    if (binding == NULL || input == NULL || input->mode == NULL ||
        (int32_t)input->mode->flight_mode <
            (int32_t)VP_FLIGHT_MODE_STABILIZE ||
        input->mode->flight_mode >= VP_FLIGHT_MODE_COUNT ||
        (int32_t)input->mode->safety_state < (int32_t)VP_VEHICLE_DISARMED ||
        input->mode->safety_state > VP_VEHICLE_ARMED) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    candidate = *binding;
    mode_changed = !candidate.mode_valid ||
                   candidate.last_mode != input->mode->flight_mode ||
                   candidate.last_safety_state != input->mode->safety_state;
    if (mode_changed) {
        result = vp_velocity_controller_reset(
            &candidate.return_velocity_controller);
        if (result != VP_RESULT_OK) return result;
    }

    output.mode = input->mode;
    output.estimated_attitude_body_to_ned =
        input->estimated_attitude_body_to_ned;
    output.measured_rate_body_frd_rad_s = input->measured_rate_body_frd_rad_s;
    output.attitude_valid = input->attitude_valid;
    output.rate_valid = input->rate_valid;
    output.dt_s = input->dt_s;
    if (input->mode->safety_state == VP_VEHICLE_DISARMED) {
        candidate.last_mode = input->mode->flight_mode;
        candidate.last_safety_state = input->mode->safety_state;
        candidate.mode_valid = true;
        *binding = candidate;
        *out_control_input = output;
        return VP_RESULT_OK;
    }
    if (input->mode->flight_mode == VP_FLIGHT_MODE_STABILIZE) {
        result = vp_velocity_controller_reset(
            &candidate.return_velocity_controller);
        if (result != VP_RESULT_OK) return result;
        candidate.last_mode = input->mode->flight_mode;
        candidate.last_safety_state = input->mode->safety_state;
        candidate.mode_valid = true;
        *binding = candidate;
        return VP_RESULT_UNSUPPORTED;
    }
    if (!input->mode->mode_ready || !input->yaw_valid ||
        !isfinite(input->desired_yaw_rad)) {
        result = vp_velocity_controller_reset(
            &candidate.return_velocity_controller);
        if (result != VP_RESULT_OK) return result;
        candidate.last_mode = input->mode->flight_mode;
        candidate.last_safety_state = input->mode->safety_state;
        candidate.mode_valid = true;
        *binding = candidate;
        return VP_RESULT_NOT_READY;
    }

    switch (input->mode->flight_mode) {
    case VP_FLIGHT_MODE_ALT_HOLD:
        if (!input->altitude_valid || input->altitude == NULL ||
            !isfinite(input->horizontal_acceleration_ned_m_s2.x) ||
            !isfinite(input->horizontal_acceleration_ned_m_s2.y) ||
            !isfinite(input->altitude->vertical_acceleration_setpoint_m_s2)) {
            result = VP_RESULT_NOT_READY;
            break;
        }
        acceleration = input->horizontal_acceleration_ned_m_s2;
        acceleration.z = -input->altitude->vertical_acceleration_setpoint_m_s2;
        result = VP_RESULT_OK;
        break;
    case VP_FLIGHT_MODE_POS_HOLD:
        if (input->position_hold == NULL ||
            !input->position_hold->acceleration_setpoint_valid) {
            result = VP_RESULT_NOT_READY;
            break;
        }
        acceleration = input->position_hold->velocity.acceleration_setpoint_ned_m_s2;
        result = finite_vec3(acceleration) ? VP_RESULT_OK : VP_RESULT_DATA_INVALID;
        break;
    case VP_FLIGHT_MODE_AUTO_MISSION:
        if (input->mission == NULL ||
            !input->mission->acceleration_setpoint_valid) {
            result = VP_RESULT_NOT_READY;
            break;
        }
        acceleration = input->mission->velocity.acceleration_setpoint_ned_m_s2;
        result = finite_vec3(acceleration) ? VP_RESULT_OK : VP_RESULT_DATA_INVALID;
        break;
    case VP_FLIGHT_MODE_RTL:
        if (input->rtl_landing == NULL) {
            result = VP_RESULT_NOT_READY;
            break;
        }
        if (input->rtl_landing->landing_active) {
            result = landing_acceleration(
                &candidate, input, &input->rtl_landing->landing,
                &acceleration);
        } else if (input->rtl_landing->rtl_status != VP_RESULT_OK) {
            result = input->rtl_landing->rtl_status;
        } else if (!input->rtl_landing->rtl.target_valid ||
                   !input->velocity_valid ||
                   !finite_vec3(input->measured_velocity_ned_m_s) ||
                   !finite_vec3(input->rtl_landing->rtl.position
                                    .velocity_setpoint_ned_m_s)) {
            result = VP_RESULT_NOT_READY;
        } else {
            vp_velocity_controller_output_t velocity_output = {0};
            result = vp_velocity_controller_step(
                &candidate.return_velocity_controller,
                input->rtl_landing->rtl.position.velocity_setpoint_ned_m_s,
                input->measured_velocity_ned_m_s, input->dt_s,
                &velocity_output);
            acceleration = velocity_output.acceleration_setpoint_ned_m_s2;
        }
        break;
    case VP_FLIGHT_MODE_LAND:
        result = landing_acceleration(&candidate, input, input->landing,
                                      &acceleration);
        break;
    default:
        result = VP_RESULT_UNSUPPORTED;
        break;
    }

    if (result != VP_RESULT_OK) {
        vp_result_t reset_result = vp_velocity_controller_reset(
            &candidate.return_velocity_controller);
        if (reset_result != VP_RESULT_OK) return reset_result;
        candidate.last_mode = input->mode->flight_mode;
        candidate.last_safety_state = input->mode->safety_state;
        candidate.mode_valid = true;
        *binding = candidate;
        return result;
    }
    if (!finite_vec3(acceleration)) return VP_RESULT_DATA_INVALID;

    candidate.last_mode = input->mode->flight_mode;
    candidate.last_safety_state = input->mode->safety_state;
    candidate.mode_valid = true;
    *binding = candidate;
    output.desired_acceleration_ned_m_s2 = acceleration;
    output.desired_yaw_rad = input->desired_yaw_rad;
    output.acceleration_valid = true;
    *out_control_input = output;
    return VP_RESULT_OK;
}

vp_result_t vp_autonomous_setpoint_binding_apply_tracking_feedback(
    vp_autonomous_setpoint_binding_t *binding,
    const vp_autonomous_setpoint_binding_input_t *input,
    const vp_vec3f_t achieved_acceleration_ned_m_s2)
{
    vp_result_t result;
    if (binding == NULL || input == NULL || input->mode == NULL ||
        !finite_vec3(achieved_acceleration_ned_m_s2) ||
        !isfinite(input->dt_s)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (input->mode->safety_state != VP_VEHICLE_ARMED) {
        return VP_RESULT_NOT_READY;
    }

    switch (input->mode->flight_mode) {
    case VP_FLIGHT_MODE_ALT_HOLD: {
        vp_altitude_mode_runtime_t candidate;
        if (input->altitude_runtime == NULL || input->altitude == NULL ||
            !input->altitude_valid) return VP_RESULT_NOT_READY;
        candidate = *input->altitude_runtime;
        result = vp_altitude_mode_runtime_apply_tracking_feedback(
            &candidate, input->altitude->vertical_velocity_setpoint_m_s,
            -achieved_acceleration_ned_m_s2.z, input->dt_s);
        if (result != VP_RESULT_OK) return result;
        *input->altitude_runtime = candidate;
        return VP_RESULT_OK;
    }
    case VP_FLIGHT_MODE_POS_HOLD: {
        vp_position_hold_binding_t candidate;
        if (input->position_hold_state == NULL || input->position_hold == NULL ||
            !input->position_hold->acceleration_setpoint_valid) {
            return VP_RESULT_NOT_READY;
        }
        candidate = *input->position_hold_state;
        result = vp_velocity_controller_apply_tracking_feedback(
            &candidate.velocity_candidate, achieved_acceleration_ned_m_s2,
            input->dt_s);
        if (result != VP_RESULT_OK) return result;
        *input->position_hold_state = candidate;
        return VP_RESULT_OK;
    }
    case VP_FLIGHT_MODE_AUTO_MISSION: {
        vp_velocity_controller_t candidate;
        if (input->mission_velocity_controller == NULL || input->mission == NULL ||
            !input->mission->acceleration_setpoint_valid) {
            return VP_RESULT_NOT_READY;
        }
        candidate = *input->mission_velocity_controller;
        result = vp_velocity_controller_apply_tracking_feedback(
            &candidate, achieved_acceleration_ned_m_s2, input->dt_s);
        if (result != VP_RESULT_OK) return result;
        *input->mission_velocity_controller = candidate;
        return VP_RESULT_OK;
    }
    case VP_FLIGHT_MODE_RTL:
        if (input->rtl_landing != NULL && input->rtl_landing->landing_active) {
            vp_autonomous_setpoint_binding_t binding_candidate = *binding;
            vp_altitude_controller_t altitude_candidate;
            vp_vec3f_t horizontal_achieved = achieved_acceleration_ned_m_s2;
            const vp_landing_runtime_output_t *landing =
                &input->rtl_landing->landing;
            if (input->landing_altitude_controller == NULL ||
                input->rtl_landing->landing_status != VP_RESULT_OK ||
                !landing->controllers.target_applied) {
                return VP_RESULT_NOT_READY;
            }
            altitude_candidate = *input->landing_altitude_controller;
            result = vp_altitude_controller_apply_tracking_feedback(
                &altitude_candidate,
                landing->controllers.altitude.vertical_velocity_setpoint_m_s,
                -achieved_acceleration_ned_m_s2.z, input->dt_s);
            if (result != VP_RESULT_OK) return result;
            horizontal_achieved.z = 0.0f;
            result = vp_velocity_controller_apply_tracking_feedback(
                &binding_candidate.return_velocity_controller,
                horizontal_achieved, input->dt_s);
            if (result != VP_RESULT_OK) return result;
            *input->landing_altitude_controller = altitude_candidate;
            *binding = binding_candidate;
            return VP_RESULT_OK;
        }
        if (input->rtl_landing == NULL ||
            input->rtl_landing->rtl_status != VP_RESULT_OK ||
            !input->rtl_landing->rtl.target_valid) return VP_RESULT_NOT_READY;
        {
            vp_autonomous_setpoint_binding_t candidate = *binding;
            result = vp_velocity_controller_apply_tracking_feedback(
                &candidate.return_velocity_controller,
                achieved_acceleration_ned_m_s2, input->dt_s);
            if (result != VP_RESULT_OK) return result;
            *binding = candidate;
            return VP_RESULT_OK;
        }
    case VP_FLIGHT_MODE_LAND: {
        vp_autonomous_setpoint_binding_t binding_candidate = *binding;
        vp_altitude_controller_t altitude_candidate;
        vp_vec3f_t horizontal_achieved = achieved_acceleration_ned_m_s2;
        if (input->landing == NULL || input->landing_altitude_controller == NULL ||
            input->landing_status != VP_RESULT_OK ||
            !input->landing->controllers.target_applied) {
            return VP_RESULT_NOT_READY;
        }
        altitude_candidate = *input->landing_altitude_controller;
        result = vp_altitude_controller_apply_tracking_feedback(
            &altitude_candidate,
            input->landing->controllers.altitude.vertical_velocity_setpoint_m_s,
            -achieved_acceleration_ned_m_s2.z, input->dt_s);
        if (result != VP_RESULT_OK) return result;
        horizontal_achieved.z = 0.0f;
        result = vp_velocity_controller_apply_tracking_feedback(
            &binding_candidate.return_velocity_controller,
            horizontal_achieved, input->dt_s);
        if (result != VP_RESULT_OK) return result;
        *input->landing_altitude_controller = altitude_candidate;
        *binding = binding_candidate;
        return VP_RESULT_OK;
    }
    default:
        return VP_RESULT_UNSUPPORTED;
    }
}
