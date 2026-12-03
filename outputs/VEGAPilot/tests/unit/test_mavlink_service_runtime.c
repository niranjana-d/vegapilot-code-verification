#include <assert.h>
#include <string.h>

#include "../../firmware/communication/mavlink/mavlink_service_runtime.h"

static uint32_t call_order;
static uint64_t observed_now_us;
static vp_mavlink_runtime_t runtime_instance;
static vp_mavlink_application_dispatcher_t dispatcher_instance;
static vp_mavlink_service_runtime_report_t observed_report;
static vp_result_t mission_poll_result = VP_RESULT_OK;
static vp_result_t parameter_poll_result = VP_RESULT_OK;
static vp_result_t progress_result = VP_RESULT_NOT_READY;
static vp_mavlink_transport_t transport_instance;
static vp_mavlink_identity_t identity_instance = {1U, 1U, 255U, 190U, 2U};
static vp_mavlink_telemetry_scheduler_t telemetry_scheduler;
static vp_mavlink_telemetry_publisher_t telemetry_publisher;
static vp_result_t telemetry_poll_result = VP_RESULT_OK;
static vp_mission_t mission_state;

static vp_result_t failsafe_status_crc(void *context, uint32_t message_id,
                                       uint8_t *out_crc_extra)
{
    (void)context;
    if (out_crc_extra == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (message_id != VP_MAVLINK_MSG_ID_STATUSTEXT) return VP_RESULT_UNSUPPORTED;
    *out_crc_extra = 83U;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_mission_upload_handle(
    vp_mavlink_mission_upload_t *upload,
    const vp_mavlink_message_t *message,
    uint64_t now_us)
{
    (void)upload;
    (void)message;
    (void)now_us;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_command_protocol_handle(
    vp_mavlink_command_protocol_t *protocol,
    const vp_mavlink_message_t *message)
{
    (void)protocol;
    (void)message;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_parameter_protocol_handle(
    vp_mavlink_parameter_protocol_t *protocol,
    const vp_mavlink_message_t *message)
{
    (void)protocol;
    (void)message;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_mission_upload_poll(
    vp_mavlink_mission_upload_t *upload,
    uint64_t now_us)
{
    assert(upload == dispatcher_instance.mission_upload);
    assert(dispatcher_instance.time_valid);
    assert(dispatcher_instance.now_us == now_us);
    assert(call_order == 0U);
    observed_now_us = now_us;
    call_order = 1U;
    return mission_poll_result;
}

vp_result_t vp_mavlink_parameter_protocol_poll(
    vp_mavlink_parameter_protocol_t *protocol)
{
    assert(protocol == dispatcher_instance.parameters);
    assert(call_order == 1U);
    assert(dispatcher_instance.time_valid);
    assert(dispatcher_instance.now_us == observed_now_us);
    call_order = 2U;
    return parameter_poll_result;
}

vp_result_t vp_mission_progress_outbox_publish_one(
    vp_mission_progress_outbox_t *outbox,
    vp_mavlink_mission_upload_t *upload)
{
    assert(outbox != NULL);
    assert(upload == dispatcher_instance.mission_upload);
    assert(call_order == 2U);
    call_order = 3U;
    return progress_result;
}

vp_result_t vp_mavlink_runtime_pump(
    vp_mavlink_runtime_t *runtime,
    vp_time_us_t now_us,
    uint8_t receive_budget_bytes,
    vp_mavlink_runtime_pump_report_t *report)
{
    assert(runtime == &runtime_instance);
    assert(now_us == observed_now_us);
    assert(receive_budget_bytes == 12U);
    assert(call_order == 5U);
    memset(report, 0, sizeof(*report));
    report->authorized_messages = 2U;
    call_order = 6U;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_telemetry_publisher_poll(
    vp_mavlink_telemetry_publisher_t *publisher,
    vp_time_us_t now_us,
    vp_mavlink_telemetry_publish_report_t *report)
{
    assert(publisher == &telemetry_publisher);
    assert(now_us == observed_now_us);
    assert(call_order == 4U);
    report->stream_id = 7U;
    report->result = telemetry_poll_result;
    call_order = 5U;
    return telemetry_poll_result;
}

vp_result_t vp_mavlink_mission_upload_publish_current(
    vp_mavlink_mission_upload_t *upload,
    uint16_t current_sequence)
{
    assert(upload == dispatcher_instance.mission_upload);
    assert(current_sequence == mission_state.current_sequence);
    assert(call_order == 3U);
    call_order = 4U;
    return VP_RESULT_OK;
}

static vp_result_t dummy_crc(void *context, uint32_t message_id,
                             uint8_t *out_crc_extra)
{
    (void)context;
    (void)message_id;
    (void)out_crc_extra;
    return VP_RESULT_OK;
}

static vp_result_t dummy_builder(void *context, uint16_t stream_id,
                                 vp_mavlink_message_t *out_message)
{
    (void)context;
    (void)stream_id;
    (void)out_message;
    return VP_RESULT_OK;
}

static void test_tick_services_before_runtime_pump(void)
{
    vp_mavlink_service_runtime_t service;
    vp_mavlink_tx_queue_t shared_queue;
    vp_mavlink_mission_upload_t mission;
    vp_mavlink_command_protocol_t commands;
    vp_mavlink_parameter_protocol_t parameters;
    vp_mission_progress_outbox_t progress;
    vp_mavlink_failsafe_status_t failsafe_status;
    vp_failsafe_decision_t failsafe_decision;
    memset(&service, 0, sizeof(service));
    memset(&runtime_instance, 0, sizeof(runtime_instance));
    memset(&dispatcher_instance, 0, sizeof(dispatcher_instance));
    memset(&shared_queue, 0, sizeof(shared_queue));
    memset(&mission, 0, sizeof(mission));
    memset(&commands, 0, sizeof(commands));
    memset(&parameters, 0, sizeof(parameters));
    memset(&progress, 0, sizeof(progress));
    memset(&failsafe_status, 0, sizeof(failsafe_status));
    memset(&failsafe_decision, 0, sizeof(failsafe_decision));
    memset(&mission_state, 0, sizeof(mission_state));
    mission_state.committed_count = 3U;
    mission_state.current_sequence = 2U;
    memset(&observed_report, 0, sizeof(observed_report));
    memset(&transport_instance, 0, sizeof(transport_instance));
    memset(&telemetry_scheduler, 0, sizeof(telemetry_scheduler));
    memset(&telemetry_publisher, 0, sizeof(telemetry_publisher));

    mission.tx_queue = &shared_queue;
    mission.identity = &identity_instance;
    mission.mission = &mission_state;
    commands.tx_queue = &shared_queue;
    commands.identity = &identity_instance;
    parameters.tx_queue = &shared_queue;
    parameters.identity = &identity_instance;
    dispatcher_instance.mission_upload = &mission;
    dispatcher_instance.commands = &commands;
    dispatcher_instance.parameters = &parameters;
    runtime_instance.tx_queue = &shared_queue;
    runtime_instance.transport = &transport_instance;
    runtime_instance.router.config.identity = &identity_instance;
    runtime_instance.router.config.handle_message =
        vp_mavlink_application_dispatcher_handle;
    runtime_instance.router.config.context = &dispatcher_instance;
    telemetry_publisher.scheduler = &telemetry_scheduler;
    telemetry_publisher.tx_queue = &shared_queue;
    telemetry_publisher.get_crc_extra = dummy_crc;
    telemetry_publisher.build_message = dummy_builder;
    telemetry_publisher.identity = &identity_instance;

    assert(vp_mavlink_service_runtime_initialize(
               &service, &runtime_instance, &dispatcher_instance, &progress,
               &telemetry_publisher) ==
           VP_RESULT_OK);
    assert(vp_mavlink_failsafe_status_initialize(&failsafe_status,
        &shared_queue, &identity_instance, failsafe_status_crc, NULL) == VP_RESULT_OK);
    assert(vp_mavlink_service_runtime_attach_failsafe_status(
        &service, &failsafe_status) == VP_RESULT_OK);
    failsafe_decision.action = VP_FAILSAFE_ACTION_REPORT_WARNING;
    failsafe_decision.selected_reason = VP_FAILSAFE_REASON_COMMUNICATION;
    failsafe_decision.active_reasons = VP_FAILSAFE_REASON_COMMUNICATION;
    assert(vp_mavlink_failsafe_status_observe(&failsafe_status,
        &failsafe_decision) == VP_RESULT_OK);
    assert(!service.mission_current_enabled);
    assert(vp_mavlink_service_runtime_schedule_mission_current(
               &service, 1000U, 4000U) == VP_RESULT_OK);
    call_order = 0U;
    assert(vp_mavlink_service_runtime_tick(&service, 4321U, 12U,
                                           &observed_report) == VP_RESULT_OK);
    assert(call_order == 6U);
    assert(observed_report.mission_retry_result == mission_poll_result);
    assert(observed_report.parameter_poll_result == parameter_poll_result);
    assert(observed_report.mission_progress_result == progress_result);
    assert(observed_report.failsafe_status_result == VP_RESULT_OK);
    assert(failsafe_status.count == 0U && shared_queue.count == 1U);
    assert(observed_report.mission_current_result == VP_RESULT_OK);
    assert(observed_report.mission_current_skipped_releases == 0U);
    assert(observed_report.telemetry_result == telemetry_poll_result);
    assert(observed_report.telemetry.stream_id == 7U);
    assert(observed_report.pump.authorized_messages == 2U);

    call_order = 0U;
    assert(vp_mavlink_service_runtime_tick(&service, 6500U, 12U,
                                           &observed_report) == VP_RESULT_OK);
    assert(call_order == 6U);
    assert(observed_report.mission_current_skipped_releases == 1U);

    runtime_instance.last_pump_time_valid = true;
    runtime_instance.last_pump_time_us = 6501U;
    call_order = 0U;
    assert(vp_mavlink_service_runtime_tick(&service, 6500U, 12U,
                                           &observed_report) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert(call_order == 0U);
}

static void test_initialize_requires_shared_tx_queue_and_dispatcher(void)
{
    vp_mavlink_service_runtime_t service;
    vp_mavlink_tx_queue_t queue_a;
    vp_mavlink_tx_queue_t queue_b;
    vp_mavlink_mission_upload_t mission;
    vp_mavlink_command_protocol_t commands;
    vp_mavlink_parameter_protocol_t parameters;
    vp_mavlink_runtime_t runtime;
    vp_mavlink_application_dispatcher_t dispatcher;
    memset(&queue_a, 0, sizeof(queue_a));
    memset(&queue_b, 0, sizeof(queue_b));
    memset(&mission, 0, sizeof(mission));
    memset(&commands, 0, sizeof(commands));
    memset(&parameters, 0, sizeof(parameters));
    memset(&runtime, 0, sizeof(runtime));
    memset(&dispatcher, 0, sizeof(dispatcher));
    memset(&transport_instance, 0, sizeof(transport_instance));
    memset(&mission_state, 0, sizeof(mission_state));
    mission_state.committed_count = 1U;
    runtime.tx_queue = &queue_a;
    runtime.transport = &transport_instance;
    runtime.router.config.identity = &identity_instance;
    mission.tx_queue = &queue_a;
    mission.identity = &identity_instance;
    mission.mission = &mission_state;
    commands.tx_queue = &queue_b;
    commands.identity = &identity_instance;
    parameters.tx_queue = &queue_a;
    parameters.identity = &identity_instance;
    dispatcher.mission_upload = &mission;
    dispatcher.commands = &commands;
    dispatcher.parameters = &parameters;
    runtime.router.config.handle_message =
        vp_mavlink_application_dispatcher_handle;
    runtime.router.config.context = &dispatcher;
    assert(vp_mavlink_service_runtime_initialize(&service, &runtime,
                                                &dispatcher, NULL, NULL) ==
           VP_RESULT_INVALID_ARGUMENT);
}

int main(void)
{
    test_tick_services_before_runtime_pump();
    test_initialize_requires_shared_tx_queue_and_dispatcher();
    return 0;
}
