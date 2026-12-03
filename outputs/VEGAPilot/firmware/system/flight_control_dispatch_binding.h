#ifndef VEGAPILOT_SYSTEM_FLIGHT_CONTROL_DISPATCH_BINDING_H
#define VEGAPILOT_SYSTEM_FLIGHT_CONTROL_DISPATCH_BINDING_H

#include "autonomous_control_binding.h"
#include "stabilized_control_binding.h"

typedef struct {
    vp_stabilized_control_binding_config_t stabilize;
    vp_autonomous_control_binding_config_t autonomous;
} vp_flight_control_dispatch_config_t;

typedef struct {
    vp_stabilized_control_binding_t stabilize;
    vp_autonomous_control_binding_t autonomous;
    vp_flight_mode_t last_mode;
    bool mode_valid;
} vp_flight_control_dispatch_binding_t;

typedef struct {
    const vp_flight_mode_status_t *mode;
    const vp_stabilized_control_binding_input_t *stabilize;
    const vp_autonomous_control_binding_input_t *autonomous;
} vp_flight_control_dispatch_input_t;

typedef enum {
    VP_FLIGHT_CONTROL_DISPATCH_NONE = 0,
    VP_FLIGHT_CONTROL_DISPATCH_STABILIZE,
    VP_FLIGHT_CONTROL_DISPATCH_AUTONOMOUS
} vp_flight_control_dispatch_kind_t;

typedef struct {
    vp_flight_control_dispatch_kind_t kind;
    bool motor_command_valid;
    union {
        vp_stabilized_control_binding_output_t stabilize;
        vp_autonomous_control_binding_output_t autonomous;
    } control;
} vp_flight_control_dispatch_output_t;

vp_result_t vp_flight_control_dispatch_binding_initialize(
    const vp_flight_control_dispatch_config_t *config,
    vp_flight_control_dispatch_binding_t *out_binding);
vp_result_t vp_flight_control_dispatch_binding_reset(
    vp_flight_control_dispatch_binding_t *binding);

/* Route STABILIZE to manual attitude control and other supported modes to the
 * autonomous acceleration-to-mixer chain. A mode transition resets both
 * controller histories before the new mode is evaluated. */
vp_result_t vp_flight_control_dispatch_binding_step(
    vp_flight_control_dispatch_binding_t *binding,
    const vp_motor_mixer_t *mixer,
    const vp_flight_control_dispatch_input_t *input,
    vp_flight_control_dispatch_output_t *out_output);

#endif
