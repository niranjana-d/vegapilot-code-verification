#ifndef VEGAPILOT_MAVLINK_APPLICATION_DISPATCHER_H
#define VEGAPILOT_MAVLINK_APPLICATION_DISPATCHER_H

#include "mavlink_command_protocol.h"
#include "mavlink_parameter_protocol.h"
#include "../../mission/mavlink_mission_upload.h"

/* Routes messages after the MAVLink router has authenticated their source. */
typedef struct {
    vp_mavlink_mission_upload_t *mission_upload;
    vp_mavlink_command_protocol_t *commands;
    vp_mavlink_parameter_protocol_t *parameters;
    uint64_t now_us;
    bool time_valid;
    uint32_t mission_messages;
    uint32_t command_messages;
    uint32_t parameter_messages;
    uint32_t unsupported_messages;
} vp_mavlink_application_dispatcher_t;

vp_result_t vp_mavlink_application_dispatcher_initialize(
    vp_mavlink_application_dispatcher_t *dispatcher,
    vp_mavlink_mission_upload_t *mission_upload,
    vp_mavlink_command_protocol_t *commands,
    vp_mavlink_parameter_protocol_t *parameters);

/* Set with the same monotonic timestamp used for the runtime pump before RX. */
vp_result_t vp_mavlink_application_dispatcher_set_time(
    vp_mavlink_application_dispatcher_t *dispatcher,
    uint64_t now_us);

/* Install as vp_mavlink_router_config_t.handle_message. */
vp_result_t vp_mavlink_application_dispatcher_handle(
    void *context,
    const vp_mavlink_message_t *message);

#endif /* VEGAPILOT_MAVLINK_APPLICATION_DISPATCHER_H */
