#ifndef VEGAPILOT_SYSTEM_FLIGHT_CONTROL_CYCLE_BINDING_H
#define VEGAPILOT_SYSTEM_FLIGHT_CONTROL_CYCLE_BINDING_H

#include "../failsafe/failsafe.h"
#include "actuator_output.h"
#include "flight_control_dispatch_binding.h"

typedef struct {
    vp_flight_control_dispatch_output_t control;
    vp_result_t control_result;
    vp_result_t actuator_result;
} vp_flight_control_cycle_output_t;

/* Run one control dispatch and pass only a valid result to the actuator owner.
 * Rejected control forces safe output and updates the supplied fresh failsafe
 * input with armed critical-control and actuator-health failures. */
vp_result_t vp_flight_control_cycle_binding_step(
    vp_flight_control_dispatch_binding_t *control_binding,
    const vp_motor_mixer_t *mixer,
    vp_actuator_output_t *actuator_output,
    vp_failsafe_input_t *failsafe_input,
    const vp_flight_control_dispatch_input_t *input,
    vp_flight_control_cycle_output_t *out_output);

#endif
