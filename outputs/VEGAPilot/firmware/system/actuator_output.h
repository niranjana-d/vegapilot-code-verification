#ifndef VEGAPILOT_SYSTEM_ACTUATOR_OUTPUT_H
#define VEGAPILOT_SYSTEM_ACTUATOR_OUTPUT_H

#include "../flight_modes/flight_modes.h"
#include "../interfaces/actuator.h"
#include "failsafe_action_binding.h"
#include "altitude_mode_runtime.h"

#define VP_ACTUATOR_OUTPUT_INITIALIZER {0}

typedef enum {
    VP_ACTUATOR_OUTPUT_UNINITIALIZED = 0,
    VP_ACTUATOR_OUTPUT_SAFE,
    VP_ACTUATOR_OUTPUT_ACTIVE,
    VP_ACTUATOR_OUTPUT_FAULT
} vp_actuator_output_state_t;

typedef struct {
    vp_actuator_interface_t actuator;
    vp_actuator_output_state_t state;
    vp_result_t last_apply_result;
    vp_result_t last_safe_result;
    bool initialized;
} vp_actuator_output_t;

/*
 * Initialize a zero-initialized owner and force safe output before returning.
 * An initialized owner cannot be initialized again; use recover() for FAULT.
 */
vp_result_t vp_actuator_output_initialize(
    const vp_actuator_interface_t *actuator,
    vp_actuator_output_t *out_output);

/* Clear a latched FAULT only by reinitializing while runtime is DISARMED. */
vp_result_t vp_actuator_output_recover(
    vp_actuator_output_t *output,
    const vp_altitude_mode_runtime_t *runtime);

/* The sole application-level path for enabled motor commands and safe output. */
vp_result_t vp_actuator_output_apply(
    vp_actuator_output_t *output,
    vp_vehicle_safety_state_t safety_state,
    const vp_actuator_command_t *command);

/* Reassert safe output, including after a prior driver or command fault. */
vp_result_t vp_actuator_output_force_safe(vp_actuator_output_t *output);

/* Fulfill explicit failsafe arm-inhibit/disarm events through force_safe(). */
vp_result_t vp_actuator_output_handle_failsafe_event(
    vp_actuator_output_t *output,
    const vp_failsafe_action_event_t *event);

#endif /* VEGAPILOT_SYSTEM_ACTUATOR_OUTPUT_H */
