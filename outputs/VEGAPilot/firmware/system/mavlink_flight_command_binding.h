#ifndef VEGAPILOT_SYSTEM_MAVLINK_FLIGHT_COMMAND_BINDING_H
#define VEGAPILOT_SYSTEM_MAVLINK_FLIGHT_COMMAND_BINDING_H

#include "../communication/mavlink/mavlink_command_protocol.h"
#include "actuator_output.h"
#include "failsafe_action_binding.h"

#define VP_MAVLINK_FLIGHT_MODE_MAP_CAPACITY VP_FLIGHT_MODE_COUNT
#define VP_MAV_CMD_DO_SET_MODE 176U
#define VP_MAV_CMD_COMPONENT_ARM_DISARM 400U
#define VP_MAV_MODE_FLAG_CUSTOM_MODE_ENABLED 1U
#define VP_MAVLINK_CUSTOM_MODE_MAX_EXACT_FLOAT_INTEGER 16777216U

typedef struct {
    uint32_t custom_mode_id;
    vp_flight_mode_t flight_mode;
} vp_mavlink_flight_mode_map_entry_t;

typedef vp_result_t (*vp_mavlink_disarm_authorize_fn)(
    void *context,
    const vp_mavlink_command_long_t *command);

typedef struct {
    vp_altitude_mode_runtime_t *runtime;
    vp_actuator_output_t *actuator_output;
    const vp_flight_readiness_t *readiness;
    const vp_failsafe_action_event_t *failsafe_event;
    const vp_mavlink_flight_mode_map_entry_t *mode_map;
    uint8_t mode_map_count;
    float current_altitude_m;
    vp_mavlink_disarm_authorize_fn authorize_disarm;
    void *authorization_context;
} vp_mavlink_flight_command_binding_t;

/*
 * Command-protocol execute callback for configured DO_SET_MODE and
 * COMPONENT_ARM_DISARM. Custom mode IDs and disarm authorization are explicit
 * caller policy. Disarm confirms safe actuator output before changing state.
 */
vp_mavlink_command_result_t vp_mavlink_flight_command_execute(
    void *context,
    const vp_mavlink_command_long_t *command);

#endif
