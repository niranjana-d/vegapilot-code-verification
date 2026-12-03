#include "mavlink_application_dispatcher.h"

#include <string.h>

static bool is_mission_message(uint32_t message_id)
{
    switch (message_id) {
    case VP_MAVLINK_MSG_ID_MISSION_CLEAR_ALL:
    case VP_MAVLINK_MSG_ID_MISSION_ACK:
    case VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT:
    case VP_MAVLINK_MSG_ID_MISSION_ITEM:
    case VP_MAVLINK_MSG_ID_MISSION_REQUEST:
    case VP_MAVLINK_MSG_ID_MISSION_COUNT:
    case VP_MAVLINK_MSG_ID_MISSION_REQUEST_LIST:
    case VP_MAVLINK_MSG_ID_MISSION_ITEM_INT:
        return true;
    default:
        return false;
    }
}

vp_result_t vp_mavlink_application_dispatcher_initialize(
    vp_mavlink_application_dispatcher_t *dispatcher,
    vp_mavlink_mission_upload_t *mission_upload,
    vp_mavlink_command_protocol_t *commands,
    vp_mavlink_parameter_protocol_t *parameters)
{
    if (dispatcher == NULL || mission_upload == NULL || commands == NULL ||
        parameters == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    memset(dispatcher, 0, sizeof(*dispatcher));
    dispatcher->mission_upload = mission_upload;
    dispatcher->commands = commands;
    dispatcher->parameters = parameters;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_application_dispatcher_set_time(
    vp_mavlink_application_dispatcher_t *dispatcher,
    uint64_t now_us)
{
    if (dispatcher == NULL || dispatcher->mission_upload == NULL ||
        dispatcher->commands == NULL || dispatcher->parameters == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (dispatcher->time_valid && now_us < dispatcher->now_us) {
        return VP_RESULT_DATA_INVALID;
    }

    dispatcher->now_us = now_us;
    dispatcher->time_valid = true;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_application_dispatcher_handle(
    void *context,
    const vp_mavlink_message_t *message)
{
    vp_mavlink_application_dispatcher_t *dispatcher =
        (vp_mavlink_application_dispatcher_t *)context;

    if (dispatcher == NULL || message == NULL ||
        dispatcher->mission_upload == NULL || dispatcher->commands == NULL ||
        dispatcher->parameters == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    if (is_mission_message(message->message_id)) {
        if (!dispatcher->time_valid) {
            return VP_RESULT_NOT_READY;
        }
        dispatcher->mission_messages++;
        return vp_mavlink_mission_upload_handle(dispatcher->mission_upload,
                                                message,
                                                dispatcher->now_us);
    }

    if (message->message_id == VP_MAVLINK_MSG_ID_COMMAND_LONG ||
        message->message_id == VP_MAVLINK_MSG_ID_COMMAND_INT) {
        dispatcher->command_messages++;
        return vp_mavlink_command_protocol_handle(dispatcher->commands,
                                                  message);
    }

    if (message->message_id == VP_MAVLINK_MSG_ID_PARAM_REQUEST_READ ||
        message->message_id == VP_MAVLINK_MSG_ID_PARAM_REQUEST_LIST ||
        message->message_id == VP_MAVLINK_MSG_ID_PARAM_SET) {
        dispatcher->parameter_messages++;
        return vp_mavlink_parameter_protocol_handle(dispatcher->parameters,
                                                    message);
    }

    dispatcher->unsupported_messages++;
    return VP_RESULT_UNSUPPORTED;
}
