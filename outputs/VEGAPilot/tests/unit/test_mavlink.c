#include <assert.h>
#include <string.h>

#include "mavlink.h"
#include "mavlink_signing.h"
#include "mavlink_telemetry_scheduler.h"
#include "mavlink_mock_transport.h"
#include "mavlink_runtime.h"
#include "mavlink_telemetry_publisher.h"
#include "mavlink_transport.h"
#include "mavlink_tx_queue.h"

typedef struct {
    bool authorize;
    unsigned int handled;
    bool setup_authorize;
    unsigned int setup_handled;
} fake_router_t;

static vp_result_t crc_extra(void *context, uint32_t message_id,
                             uint8_t *out_crc_extra)
{
    (void)context;
    if (message_id != 77U && message_id != VP_MAVLINK_MSG_ID_HEARTBEAT) {
        return VP_RESULT_UNSUPPORTED;
    }
    *out_crc_extra = 50U;
    return VP_RESULT_OK;
}

static vp_result_t authorize(void *context,
                             const vp_mavlink_message_t *message,
                             uint8_t local_system_id,
                             uint8_t local_component_id)
{
    fake_router_t *fake = (fake_router_t *)context;
    assert(local_system_id == 1U && local_component_id == 1U);
    assert(message->message_id == 77U);
    return fake->authorize ? VP_RESULT_OK : VP_RESULT_NOT_READY;
}

static vp_result_t handle(void *context, const vp_mavlink_message_t *message)
{
    fake_router_t *fake = (fake_router_t *)context;
    assert(message->payload_length == 3U);
    fake->handled++;
    return VP_RESULT_OK;
}

static vp_result_t handle_setup_signing(void *context,
                                        const vp_mavlink_message_t *message)
{
    fake_router_t *fake = (fake_router_t *)context;
    assert(message->message_id == VP_MAVLINK_MSG_ID_SETUP_SIGNING);
    assert(message->payload[0] == 1U && message->payload[1] == 1U);
    fake->setup_handled++;
    return fake->setup_authorize ? VP_RESULT_OK : VP_RESULT_NOT_READY;
}

static vp_result_t build_telemetry(void *context, uint16_t stream_id,
                                   vp_mavlink_message_t *out_message)
{
    (void)context;
    if (stream_id != 8U || out_message == NULL) return VP_RESULT_INVALID_ARGUMENT;
    out_message->message_id = 77U;
    out_message->payload_length = 2U;
    out_message->payload[0] = 11U;
    out_message->payload[1] = 12U;
    return VP_RESULT_OK;
}

typedef struct {
    vp_result_t result;
    uint64_t timestamp_10us;
    uint32_t calls;
} fake_signing_clock_t;

static vp_result_t signing_timestamp(void *context, vp_time_us_t now_us,
                                     uint64_t *out_timestamp_10us)
{
    fake_signing_clock_t *clock = (fake_signing_clock_t *)context;
    (void)now_us;
    if (clock == NULL || out_timestamp_10us == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    clock->calls++;
    if (clock->result != VP_RESULT_OK) return clock->result;
    *out_timestamp_10us = clock->timestamp_10us;
    return VP_RESULT_OK;
}

static void test_shared_identity_validation(void)
{
    vp_mavlink_identity_t identity = {1U, 1U, 255U, 190U, 2U};
    assert(vp_mavlink_identity_validate(&identity) == VP_RESULT_OK);
    identity.local_component_id = 0U;
    assert(vp_mavlink_identity_validate(&identity) == VP_RESULT_INVALID_ARGUMENT);
    identity.local_component_id = 1U;
    identity.wire_version = 3U;
    assert(vp_mavlink_identity_validate(&identity) == VP_RESULT_INVALID_ARGUMENT);
}

static void test_encode_parse_and_authorized_dispatch(void)
{
    vp_mavlink_message_t input = {0};
    vp_mavlink_message_t parsed;
    vp_mavlink_parser_t parser;
    vp_mavlink_router_t router;
    vp_mavlink_link_status_t status;
    fake_router_t fake = {true, 0U, false, 0U};
    const vp_mavlink_identity_t identity = {1U, 1U, 255U, 190U, 2U};
    const vp_mavlink_router_config_t router_config = {
        &identity, &fake, authorize, handle};
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length = 0U;
    bool ready = false;
    unsigned int i;

    input.version = 2U;
    input.sequence = 9U;
    input.system_id = 255U;
    input.component_id = 190U;
    input.message_id = 77U;
    input.payload_length = 3U;
    input.payload[0] = 4U;
    input.payload[1] = 5U;
    input.payload[2] = 6U;
    assert(vp_mavlink_encode(&input, crc_extra, NULL, frame, sizeof(frame),
                             &frame_length) == VP_RESULT_OK);
    assert(vp_mavlink_parser_initialize(&parser, crc_extra, NULL) == VP_RESULT_OK);
    for (i = 0U; i < frame_length; ++i) {
        const vp_result_t result = vp_mavlink_parser_feed(
            &parser, frame[i], &parsed, &ready);
        if (i + 1U < frame_length) assert(result == VP_RESULT_NOT_READY);
    }
    assert(ready);
    assert(parsed.message_id == input.message_id);
    assert(memcmp(parsed.payload, input.payload, input.payload_length) == 0);
    assert(parser.valid_frames == 1U);

    frame[frame_length - 1U] ^= 0x01U;
    vp_mavlink_parser_reset(&parser);
    ready = false;
    for (i = 0U; i < frame_length; ++i) {
        const vp_result_t result = vp_mavlink_parser_feed(
            &parser, frame[i], &parsed, &ready);
        if (i + 1U == frame_length) assert(result == VP_RESULT_DATA_INVALID);
    }
    assert(!ready && parser.invalid_frames == 1U);

    /* Re-encode the verified input for router and authorization policy checks. */
    assert(vp_mavlink_encode(&input, crc_extra, NULL, frame, sizeof(frame),
                             &frame_length) == VP_RESULT_OK);
    vp_mavlink_parser_reset(&parser);
    ready = false;
    for (i = 0U; i < frame_length; ++i) {
        (void)vp_mavlink_parser_feed(&parser, frame[i], &parsed, &ready);
    }
    assert(ready);

    assert(vp_mavlink_router_initialize(&router, &router_config) == VP_RESULT_OK);
    assert(vp_mavlink_router_set_setup_signing_handler(&router,
        handle_setup_signing) == VP_RESULT_OK);
    assert(vp_mavlink_router_dispatch(&router, &parsed, 1000U) == VP_RESULT_OK);
    assert(fake.handled == 1U);

    /* SETUP_SIGNING bypasses normal signed-only and generic dispatch only to
     * reach the dedicated callback, which applies its secure-link policy. */
    {
        vp_mavlink_message_t setup = {0};
        vp_mavlink_router_t router_without_setup;
        setup.version = 2U;
        setup.system_id = 255U;
        setup.component_id = 190U;
        setup.message_id = VP_MAVLINK_MSG_ID_SETUP_SIGNING;
        setup.payload_length = 42U;
        setup.payload[0] = 1U;
        setup.payload[1] = 1U;
        fake.setup_authorize = true;
        assert(vp_mavlink_router_set_require_signed_messages(&router, true) ==
               VP_RESULT_OK);
        assert(vp_mavlink_router_dispatch(&router, &setup, 1020U) ==
               VP_RESULT_OK);
        assert(fake.setup_handled == 1U && fake.handled == 1U);
        fake.setup_authorize = false;
        assert(vp_mavlink_router_dispatch(&router, &setup, 1030U) ==
               VP_RESULT_NOT_READY);
        assert(fake.setup_handled == 2U && fake.handled == 1U);
        assert(vp_mavlink_router_initialize(&router_without_setup,
            &router_config) == VP_RESULT_OK);
        assert(vp_mavlink_router_dispatch(&router_without_setup, &setup,
            1000U) == VP_RESULT_UNSUPPORTED);
        assert(fake.handled == 1U);
        assert(vp_mavlink_router_set_require_signed_messages(&router, false) ==
               VP_RESULT_OK);
    }
    input.system_id = 1U;
    assert(vp_mavlink_router_dispatch(&router, &input, 1050U) ==
           VP_RESULT_UNSUPPORTED);
    input.system_id = 255U;
    assert(vp_mavlink_router_get_link_status(&router, 1100U, &status) ==
           VP_RESULT_OK);
    assert(status.message_age_valid && status.message_age_us == 100U);
    fake.authorize = false;
    assert(vp_mavlink_router_dispatch(&router, &parsed, 1200U) ==
           VP_RESULT_NOT_READY);
    assert(fake.handled == 1U);
}

static void test_rejects_unknown_dialect_message(void)
{
    vp_mavlink_message_t message = {0};
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length;
    message.version = 1U;
    message.system_id = 1U;
    message.component_id = 1U;
    message.message_id = 44U;
    assert(vp_mavlink_encode(&message, crc_extra, NULL, frame, sizeof(frame),
                             &frame_length) == VP_RESULT_UNSUPPORTED);
}

static void test_bounded_priority_tx_queue(void)
{
    vp_mavlink_tx_queue_t queue;
    vp_mavlink_tx_queue_status_t status;
    uint8_t low[2] = {1U, 2U};
    uint8_t high[3] = {3U, 4U, 5U};
    uint8_t out[4];
    uint16_t out_length = 0U;
    uint8_t out_priority = 0U;
    unsigned int i;

    vp_mavlink_tx_queue_initialize(&queue);
    assert(vp_mavlink_tx_queue_dequeue(&queue, out, sizeof(out), &out_length,
                                       &out_priority) == VP_RESULT_NOT_READY);
    assert(vp_mavlink_tx_queue_enqueue(&queue, low, sizeof(low), 1U) ==
           VP_RESULT_OK);
    assert(vp_mavlink_tx_queue_enqueue(&queue, high, sizeof(high), 4U) ==
           VP_RESULT_OK);
    assert(vp_mavlink_tx_queue_dequeue(&queue, out, sizeof(out), &out_length,
                                       &out_priority) == VP_RESULT_OK);
    assert(out_priority == 4U && out_length == sizeof(high));
    assert(memcmp(out, high, sizeof(high)) == 0);
    assert(vp_mavlink_tx_queue_dequeue(&queue, out, sizeof(out), &out_length,
                                       &out_priority) == VP_RESULT_OK);
    assert(out_priority == 1U && out_length == sizeof(low));
    assert(memcmp(out, low, sizeof(low)) == 0);

    for (i = 0U; i < VP_MAVLINK_TX_QUEUE_CAPACITY; i++) {
        assert(vp_mavlink_tx_queue_enqueue(&queue, low, sizeof(low), 0U) ==
               VP_RESULT_OK);
    }
    assert(vp_mavlink_tx_queue_enqueue(&queue, low, sizeof(low), 0U) ==
           VP_RESULT_NOT_READY);
    assert(vp_mavlink_tx_queue_dequeue(&queue, out, 1U, &out_length,
                                       &out_priority) == VP_RESULT_INVALID_ARGUMENT);
    assert(queue.count == VP_MAVLINK_TX_QUEUE_CAPACITY);
    assert(vp_mavlink_tx_queue_get_status(&queue, &status) == VP_RESULT_OK);
    assert(status.queued_frames == VP_MAVLINK_TX_QUEUE_CAPACITY);
    assert(status.congestion_drops == 1U);
    assert(status.sent_frames == 2U);
}

static void test_configurable_telemetry_scheduler(void)
{
    const vp_mavlink_telemetry_stream_config_t streams[2] = {
        {10U, 100U, 2U}, {20U, 250U, 5U}};
    vp_mavlink_telemetry_scheduler_t scheduler;
    vp_mavlink_telemetry_due_t due;

    assert(vp_mavlink_telemetry_scheduler_init(&scheduler, streams, 2U, 0U) ==
           VP_RESULT_OK);
    assert(vp_mavlink_telemetry_scheduler_poll(&scheduler, 99U, &due) ==
           VP_RESULT_NOT_READY);
    assert(vp_mavlink_telemetry_scheduler_poll(&scheduler, 100U, &due) ==
           VP_RESULT_OK);
    assert(due.stream_id == 10U && due.priority == 2U);
    assert(due.scheduled_release_us == 100U && due.missed_releases == 0U);
    assert(vp_mavlink_telemetry_scheduler_poll(&scheduler, 350U, &due) ==
           VP_RESULT_OK);
    assert(due.stream_id == 20U && due.priority == 5U);
    assert(due.scheduled_release_us == 250U && due.missed_releases == 0U);
    assert(vp_mavlink_telemetry_scheduler_poll(&scheduler, 350U, &due) ==
           VP_RESULT_OK);
    assert(due.stream_id == 10U && due.missed_releases == 1U);
    assert(scheduler.streams[0].next_due_us == 400U);
    assert(vp_mavlink_telemetry_scheduler_poll(&scheduler, 349U, &due) ==
           VP_RESULT_INVALID_ARGUMENT);
}

static void test_nonblocking_mock_transport(void)
{
    vp_mavlink_mock_transport_t mock;
    vp_mavlink_transport_t transport;
    vp_mavlink_transport_status_t status;
    vp_mavlink_transport_ops_t ops;
    const uint8_t input[4] = {7U, 8U, 9U, 10U};
    uint8_t output[4] = {0U};
    uint16_t count = 0U;

    vp_mavlink_mock_transport_initialize(&mock);
    ops = vp_mavlink_mock_transport_get_ops(&mock);
    assert(vp_mavlink_transport_initialize(&transport, &ops) == VP_RESULT_OK);
    assert(vp_mavlink_transport_try_read(&transport, output, sizeof(output),
                                         &count) == VP_RESULT_NOT_READY);
    assert(vp_mavlink_transport_try_write(&transport, input, sizeof(input),
                                          &count) == VP_RESULT_OK);
    assert(count == sizeof(input));
    assert(vp_mavlink_mock_transport_drain_tx(&mock, output, sizeof(output),
                                              &count) == VP_RESULT_OK);
    assert(count == sizeof(input) && memcmp(input, output, sizeof(input)) == 0);
    assert(vp_mavlink_mock_transport_inject_rx(&mock, input, sizeof(input)) ==
           VP_RESULT_OK);
    assert(vp_mavlink_transport_try_read(&transport, output, 2U, &count) ==
           VP_RESULT_OK);
    assert(count == 2U && output[0] == 7U && output[1] == 8U);
    mock.fail_writes = true;
    assert(vp_mavlink_transport_try_write(&transport, input, sizeof(input),
                                          &count) == VP_RESULT_IO_ERROR);
    assert(vp_mavlink_transport_get_status(&transport, &status) == VP_RESULT_OK);
    assert(status.bytes_transmitted == sizeof(input));
    assert(status.bytes_received == 2U);
    assert(status.read_not_ready == 1U);
    assert(status.local_io_faults == 1U);
}

static void test_bounded_runtime_pump_and_partial_tx(void)
{
    vp_mavlink_mock_transport_t mock;
    vp_mavlink_transport_t transport;
    vp_mavlink_transport_ops_t ops;
    vp_mavlink_tx_queue_t queue;
    vp_mavlink_runtime_t runtime;
    vp_mavlink_runtime_pump_report_t report;
    vp_mavlink_message_t input = {0};
    vp_mavlink_identity_t identity = {1U, 1U, 255U, 190U, 2U};
    vp_mavlink_router_config_t router_config;
    fake_router_t fake = {true, 0U, false, 0U};
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint8_t filler[250] = {0U};
    uint8_t drained[VP_MAVLINK_MOCK_TRANSPORT_CAPACITY];
    uint16_t frame_length = 0U;
    uint16_t count = 0U;

    vp_mavlink_mock_transport_initialize(&mock);
    ops = vp_mavlink_mock_transport_get_ops(&mock);
    assert(vp_mavlink_transport_initialize(&transport, &ops) == VP_RESULT_OK);
    vp_mavlink_tx_queue_initialize(&queue);
    router_config.identity = &identity;
    router_config.context = &fake;
    router_config.validate_and_authorize = authorize;
    router_config.handle_message = handle;
    assert(vp_mavlink_runtime_initialize(&runtime, &transport, &queue,
                                         crc_extra, NULL, &router_config) ==
           VP_RESULT_OK);
    assert(vp_mavlink_runtime_configure_setup_signing(&runtime,
        handle_setup_signing) == VP_RESULT_OK);

    input.version = 2U;
    input.system_id = 255U;
    input.component_id = 190U;
    input.message_id = 77U;
    input.payload_length = 3U;
    input.payload[0] = 1U;
    input.payload[1] = 2U;
    input.payload[2] = 3U;
    assert(vp_mavlink_encode(&input, crc_extra, NULL, frame, sizeof(frame),
                             &frame_length) == VP_RESULT_OK);
    assert(vp_mavlink_mock_transport_inject_rx(&mock, frame, frame_length) ==
           VP_RESULT_OK);
    assert(vp_mavlink_tx_queue_enqueue(&queue, frame, frame_length, 1U) ==
           VP_RESULT_OK);
    assert(vp_mavlink_transport_try_write(&transport, filler, sizeof(filler),
                                          &count) == VP_RESULT_OK);
    assert(count == sizeof(filler));

    assert(vp_mavlink_runtime_pump(&runtime, 100U, 64U, &report) == VP_RESULT_OK);
    assert(vp_mavlink_runtime_configure_setup_signing(&runtime,
        handle_setup_signing) == VP_RESULT_NOT_READY);
    assert(report.complete_frames == 1U && report.authorized_messages == 1U);
    assert(fake.handled == 1U && runtime.pending_tx_valid);
    assert(runtime.pending_tx_offset > 0U &&
           runtime.pending_tx_offset < runtime.pending_tx_length);
    assert(vp_mavlink_mock_transport_drain_tx(&mock, drained, sizeof(drained),
                                              &count) == VP_RESULT_OK);
    assert(vp_mavlink_runtime_pump(&runtime, 101U, 64U, &report) == VP_RESULT_OK);
    assert(report.transmitted_frame_completed);
    assert(!runtime.pending_tx_valid && runtime.transmitted_frames == 1U);
}

static void test_runtime_outbound_signing(void)
{
    vp_mavlink_mock_transport_t mock;
    vp_mavlink_transport_t transport;
    vp_mavlink_transport_ops_t ops;
    vp_mavlink_tx_queue_t queue;
    vp_mavlink_runtime_t runtime;
    vp_mavlink_runtime_pump_report_t report;
    vp_mavlink_message_t outgoing = {0}, parsed;
    vp_mavlink_parser_t parser;
    vp_mavlink_signing_t signer, verifier;
    vp_mavlink_identity_t identity = {1U, 1U, 255U, 190U, 2U};
    vp_mavlink_router_config_t router_config;
    fake_router_t fake = {true, 0U, false, 0U};
    fake_signing_clock_t clock = {VP_RESULT_NOT_READY, 123456U, 0U};
    uint8_t key[VP_MAVLINK_SIGNING_KEY_LENGTH] = {0U};
    uint8_t unsigned_frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint8_t received_frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t unsigned_length = 0U, received_length = 0U;
    uint8_t priority = 0U;
    uint16_t index;
    bool ready = false;

    vp_mavlink_mock_transport_initialize(&mock);
    ops = vp_mavlink_mock_transport_get_ops(&mock);
    assert(vp_mavlink_transport_initialize(&transport, &ops) == VP_RESULT_OK);
    vp_mavlink_tx_queue_initialize(&queue);
    router_config.identity = &identity;
    router_config.context = &fake;
    router_config.validate_and_authorize = authorize;
    router_config.handle_message = handle;
    assert(vp_mavlink_runtime_initialize(&runtime, &transport, &queue,
        crc_extra, NULL, &router_config) == VP_RESULT_OK);
    assert(vp_mavlink_signing_initialize(&signer, key, 7U, 100U, true) ==
           VP_RESULT_OK);
    assert(vp_mavlink_signing_initialize(&verifier, key, 1U, 100U, true) ==
           VP_RESULT_OK);
    assert(vp_mavlink_runtime_configure_outbound_signing(
        &runtime, &signer, signing_timestamp, &clock) == VP_RESULT_OK);

    outgoing.version = 2U;
    outgoing.system_id = identity.local_system_id;
    outgoing.component_id = identity.local_component_id;
    outgoing.message_id = 77U;
    outgoing.payload_length = 2U;
    outgoing.payload[0] = 0xA5U;
    outgoing.payload[1] = 0x5AU;
    assert(vp_mavlink_encode(&outgoing, crc_extra, NULL, unsigned_frame,
        sizeof(unsigned_frame), &unsigned_length) == VP_RESULT_OK);
    unsigned_frame[unsigned_length - 1U] ^= 0x01U;
    assert(vp_mavlink_sign_encoded_frame(unsigned_frame, unsigned_length,
        crc_extra, NULL, &signer, 101U, received_frame,
        sizeof(received_frame), &received_length) == VP_RESULT_DATA_INVALID);
    assert(received_length == 0U && signer.local_timestamp_10us == 100U);
    unsigned_frame[unsigned_length - 1U] ^= 0x01U;
    assert(vp_mavlink_tx_queue_enqueue(&queue, unsigned_frame, unsigned_length,
        1U) == VP_RESULT_OK);

    assert(vp_mavlink_runtime_pump(&runtime, 10U, 64U, &report) == VP_RESULT_OK);
    assert(report.transmit_result == VP_RESULT_NOT_READY &&
           runtime.pending_tx_valid && !runtime.pending_tx_signed &&
           mock.tx_count == 0U);
    assert(vp_mavlink_runtime_configure_outbound_signing(
        &runtime, &signer, signing_timestamp, &clock) == VP_RESULT_NOT_READY);

    clock.result = VP_RESULT_OK;
    assert(vp_mavlink_runtime_pump(&runtime, 11U, 64U, &report) == VP_RESULT_OK);
    assert(report.transmitted_frame_completed &&
           clock.calls == 2U && signer.local_timestamp_10us == 123456U);
    assert(vp_mavlink_mock_transport_drain_tx(&mock, received_frame,
        sizeof(received_frame), &received_length) == VP_RESULT_OK);
    assert(received_length == (uint16_t)(unsigned_length +
        VP_MAVLINK_SIGNATURE_LENGTH));
    assert((received_frame[2] & VP_MAVLINK_INCOMPAT_FLAG_SIGNED) != 0U);
    assert(vp_mavlink_parser_initialize(&parser, crc_extra, NULL) ==
           VP_RESULT_OK);
    assert(vp_mavlink_parser_set_signature_verifier(&parser,
        vp_mavlink_signing_verify_frame, &verifier) == VP_RESULT_OK);
    for (index = 0U; index < received_length; ++index) {
        (void)vp_mavlink_parser_feed(&parser, received_frame[index],
                                     &parsed, &ready);
    }
    assert(ready && parsed.signature_verified && parsed.message_id == 77U &&
           parsed.payload[0] == 0xA5U && parsed.payload[1] == 0x5AU);
}

static void test_scheduled_telemetry_publish(void)
{
    const vp_mavlink_telemetry_stream_config_t config = {8U, 100U, 3U};
    const vp_mavlink_identity_t identity = {4U, 9U, 255U, 190U, 2U};
    vp_mavlink_telemetry_scheduler_t scheduler;
    vp_mavlink_tx_queue_t queue;
    vp_mavlink_telemetry_publisher_t publisher;
    vp_mavlink_telemetry_publish_report_t report;
    vp_mavlink_parser_t parser;
    vp_mavlink_message_t parsed;
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t queued_length = 0U;
    uint8_t priority = 0U;
    bool ready = false;
    uint16_t i;

    vp_mavlink_tx_queue_initialize(&queue);
    assert(vp_mavlink_telemetry_scheduler_init(&scheduler, &config, 1U, 0U) ==
           VP_RESULT_OK);
    assert(vp_mavlink_telemetry_publisher_initialize(
               &publisher, &scheduler, &queue, crc_extra, NULL, &identity,
               build_telemetry, NULL) == VP_RESULT_OK);
    assert(vp_mavlink_telemetry_publisher_poll(&publisher, 99U, &report) ==
           VP_RESULT_NOT_READY);
    assert(vp_mavlink_telemetry_publisher_poll(&publisher, 100U, &report) ==
           VP_RESULT_OK);
    assert(report.stream_id == 8U && report.priority == 3U && report.sequence == 0U);
    assert(vp_mavlink_tx_queue_dequeue(&queue, frame, sizeof(frame),
                                       &queued_length, &priority) == VP_RESULT_OK);
    assert(priority == 3U);
    assert(vp_mavlink_parser_initialize(&parser, crc_extra, NULL) == VP_RESULT_OK);
    for (i = 0U; i < queued_length; i++) {
        (void)vp_mavlink_parser_feed(&parser, frame[i], &parsed, &ready);
    }
    assert(ready && parsed.system_id == 4U && parsed.component_id == 9U);
    assert(parsed.sequence == 0U && parsed.message_id == 77U);
    assert(parsed.payload[0] == 11U && parsed.payload[1] == 12U);
    assert(publisher.queued_frames == 1U && publisher.encode_failures == 0U);
}

int main(void)
{
    test_shared_identity_validation();
    test_encode_parse_and_authorized_dispatch();
    test_rejects_unknown_dialect_message();
    test_bounded_priority_tx_queue();
    test_configurable_telemetry_scheduler();
    test_nonblocking_mock_transport();
    test_bounded_runtime_pump_and_partial_tx();
    test_runtime_outbound_signing();
    test_scheduled_telemetry_publish();
    return 0;
}
