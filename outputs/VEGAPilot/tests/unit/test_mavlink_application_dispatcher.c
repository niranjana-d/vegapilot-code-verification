#include <assert.h>
#include <string.h>

#include "../../firmware/communication/mavlink/mavlink_application_dispatcher.h"

static vp_mavlink_mission_upload_t mission;
static vp_mavlink_command_protocol_t commands;
static vp_mavlink_parameter_protocol_t parameters;
static uint64_t mission_time;
static uint32_t last_handled_id;

vp_result_t vp_mavlink_mission_upload_handle(
    vp_mavlink_mission_upload_t *upload,
    const vp_mavlink_message_t *message,
    uint64_t now_us)
{
    assert(upload == &mission);
    mission_time = now_us;
    last_handled_id = message->message_id;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_command_protocol_handle(
    vp_mavlink_command_protocol_t *protocol,
    const vp_mavlink_message_t *message)
{
    assert(protocol == &commands);
    last_handled_id = message->message_id;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_parameter_protocol_handle(
    vp_mavlink_parameter_protocol_t *protocol,
    const vp_mavlink_message_t *message)
{
    assert(protocol == &parameters);
    last_handled_id = message->message_id;
    return VP_RESULT_OK;
}

static void test_routes_authenticated_service_families(void)
{
    vp_mavlink_application_dispatcher_t dispatcher;
    vp_mavlink_message_t message;
    memset(&dispatcher, 0, sizeof(dispatcher));
    memset(&message, 0, sizeof(message));

    assert(vp_mavlink_application_dispatcher_initialize(
               &dispatcher, &mission, &commands, &parameters) == VP_RESULT_OK);
    assert(vp_mavlink_application_dispatcher_set_time(&dispatcher, 987654U) ==
           VP_RESULT_OK);
    assert(vp_mavlink_application_dispatcher_set_time(&dispatcher, 987653U) ==
           VP_RESULT_DATA_INVALID);

    message.message_id = VP_MAVLINK_MSG_ID_MISSION_COUNT;
    assert(vp_mavlink_application_dispatcher_handle(&dispatcher, &message) ==
           VP_RESULT_OK);
    assert(mission_time == 987654U);
    assert(dispatcher.mission_messages == 1U);

    message.message_id = VP_MAVLINK_MSG_ID_COMMAND_LONG;
    assert(vp_mavlink_application_dispatcher_handle(&dispatcher, &message) ==
           VP_RESULT_OK);
    assert(last_handled_id == VP_MAVLINK_MSG_ID_COMMAND_LONG);
    assert(dispatcher.command_messages == 1U);

    message.message_id = VP_MAVLINK_MSG_ID_PARAM_SET;
    assert(vp_mavlink_application_dispatcher_handle(&dispatcher, &message) ==
           VP_RESULT_OK);
    assert(last_handled_id == VP_MAVLINK_MSG_ID_PARAM_SET);
    assert(dispatcher.parameter_messages == 1U);

    message.message_id = 250U;
    assert(vp_mavlink_application_dispatcher_handle(&dispatcher, &message) ==
           VP_RESULT_UNSUPPORTED);
    assert(dispatcher.unsupported_messages == 1U);
}

static void test_mission_requires_runtime_timestamp(void)
{
    vp_mavlink_application_dispatcher_t dispatcher;
    vp_mavlink_message_t message;
    memset(&dispatcher, 0, sizeof(dispatcher));
    memset(&message, 0, sizeof(message));
    assert(vp_mavlink_application_dispatcher_initialize(
               &dispatcher, &mission, &commands, &parameters) == VP_RESULT_OK);
    message.message_id = VP_MAVLINK_MSG_ID_MISSION_REQUEST_LIST;
    assert(vp_mavlink_application_dispatcher_handle(&dispatcher, &message) ==
           VP_RESULT_NOT_READY);
    assert(dispatcher.mission_messages == 0U);
}

int main(void)
{
    test_routes_authenticated_service_families();
    test_mission_requires_runtime_timestamp();
    return 0;
}
