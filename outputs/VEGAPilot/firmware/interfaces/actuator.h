#ifndef VEGAPILOT_INTERFACES_ACTUATOR_H
#define VEGAPILOT_INTERFACES_ACTUATOR_H

#include "../common/types.h"

#define VP_MOTOR_COUNT 4U

/*
 * Normalized motor demand is a portable control-layer quantity, not an ESC
 * pulse width, DShot value, PWM rate, or electrical signal specification.
 * Hardware-specific conversion belongs only in the verified actuator driver.
 */
typedef struct {
    float motor_demand[VP_MOTOR_COUNT]; /* finite values in [0.0, 1.0] */
    bool enabled;                       /* false means request safe output */
} vp_actuator_command_t;

typedef struct {
    void *context;
    /* Must leave the physical outputs safe before returning success. */
    vp_result_t (*initialize)(void *context);
    /* Reject invalid/non-finite/out-of-range commands; never partially apply. */
    vp_result_t (*write)(void *context, const vp_actuator_command_t *command);
    /* Force the platform's verified safe output independently of controllers. */
    vp_result_t (*force_safe)(void *context);
} vp_actuator_interface_t;

/*
 * Only the authoritative actuator path may call write() or force_safe().
 * Disarm and startup use force_safe(); disabled commands ignore motor_demand
 * and request safe output. Invalid commands return VP_RESULT_INVALID_ARGUMENT,
 * are reported to the caller, and must never partially update an output frame.
 * Driver initialization alone does not imply that actuators are healthy or
 * armed. Callbacks are bounded and must not allocate dynamically.
 */

#endif /* VEGAPILOT_INTERFACES_ACTUATOR_H */
