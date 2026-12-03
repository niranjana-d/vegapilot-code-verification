#include <assert.h>
#include <string.h>

#include "mavlink_mission_upload.h"
#include "mission_progress_outbox.h"

static vp_result_t test_crc(void *context, uint32_t message_id,
                            uint8_t *out_crc)
{
    (void)context;
    if ((message_id != VP_MAVLINK_MSG_ID_MISSION_ACK &&
         message_id != VP_MAVLINK_MSG_ID_MISSION_CURRENT &&
         message_id != VP_MAVLINK_MSG_ID_MISSION_ITEM_REACHED &&
         message_id != VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT &&
         message_id != VP_MAVLINK_MSG_ID_MISSION_COUNT &&
         message_id != VP_MAVLINK_MSG_ID_MISSION_ITEM_INT) ||
        out_crc == NULL) {
        return VP_RESULT_UNSUPPORTED;
    }
    *out_crc = 1U;
    return VP_RESULT_OK;
}

static vp_result_t allow_when_disarmed(void *context,
                                       const vp_mavlink_message_t *message,
                                       bool clearing)
{
    const bool armed = *(const bool *)context;
    (void)message;
    (void)clearing;
    return armed ? VP_RESULT_NOT_READY : VP_RESULT_OK;
}

typedef struct {
    uint8_t bytes[VP_MISSION_STORE_MAX_RECORD_SIZE];
    uint16_t length;
    bool fail_read;
    bool fail_write;
} mission_store_fixture_t;

static vp_result_t mission_store_read(void *context, uint8_t *out_record,
                                      uint16_t capacity, uint16_t *out_length)
{
    mission_store_fixture_t *fixture = context;
    if (fixture->fail_read) return VP_RESULT_IO_ERROR;
    if (fixture->length == 0U) return VP_RESULT_NOT_READY;
    if (fixture->length > capacity) return VP_RESULT_DATA_INVALID;
    memcpy(out_record, fixture->bytes, fixture->length);
    *out_length = fixture->length;
    return VP_RESULT_OK;
}

static vp_result_t mission_store_write(void *context, const uint8_t *record,
                                       uint16_t length)
{
    mission_store_fixture_t *fixture = context;
    if (fixture->fail_write) return VP_RESULT_IO_ERROR;
    if (length > sizeof(fixture->bytes)) return VP_RESULT_INVALID_ARGUMENT;
    memcpy(fixture->bytes, record, length);
    fixture->length = length;
    return VP_RESULT_OK;
}

static vp_mavlink_message_t make_count(uint16_t count)
{
    vp_mavlink_message_t message = {0};
    message.message_id = VP_MAVLINK_MSG_ID_MISSION_COUNT;
    message.system_id = 255U;
    message.component_id = 190U;
    message.payload_length = 5U;
    message.payload[0] = (uint8_t)count;
    message.payload[1] = (uint8_t)(count >> 8);
    message.payload[2] = 1U;
    message.payload[3] = 1U;
    return message;
}

static void put_u32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static vp_mavlink_message_t make_waypoint_item(uint8_t frame,
                                              uint16_t sequence)
{
    vp_mavlink_message_t message = {0};
    const int32_t latitude_e7 = 123456789;
    const int32_t longitude_e7 = -456789012;
    const float radius_m = 8.0f;
    const float altitude_m = 42.0f;
    uint32_t bits;
    message.message_id = VP_MAVLINK_MSG_ID_MISSION_ITEM_INT;
    message.system_id = 255U;
    message.component_id = 190U;
    message.payload_length = 38U;
    memcpy(&bits, &radius_m, sizeof(bits));
    put_u32(&message.payload[4], bits);
    memcpy(&bits, &latitude_e7, sizeof(bits));
    put_u32(&message.payload[16], bits);
    memcpy(&bits, &longitude_e7, sizeof(bits));
    put_u32(&message.payload[20], bits);
    memcpy(&bits, &altitude_m, sizeof(bits));
    put_u32(&message.payload[24], bits);
    message.payload[28] = (uint8_t)sequence;
    message.payload[29] = (uint8_t)(sequence >> 8);
    message.payload[30] = 16U; /* MAV_CMD_NAV_WAYPOINT */
    message.payload[31] = 0U;
    message.payload[32] = 1U;
    message.payload[33] = 1U;
    message.payload[34] = frame;
    message.payload[35] = 0U;
    message.payload[36] = 1U;
    message.payload[37] = 0U;
    return message;
}

static void take_frame(vp_mavlink_tx_queue_t *queue,
                       uint8_t expected_message_id,
                       uint8_t *out_payload,
                       uint8_t payload_length)
{
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length;
    uint8_t priority;
    assert(vp_mavlink_tx_queue_dequeue(queue, frame, sizeof(frame),
        &frame_length, &priority) == VP_RESULT_OK);
    assert(frame[0] == 0xFDU);
    assert(frame[7] == expected_message_id);
    assert(frame[1] >= payload_length);
    if (out_payload != NULL) {
        memcpy(out_payload, &frame[10], payload_length);
    }
    (void)frame_length;
}

static void test_upload_commit_abort_and_disarmed_clear(void)
{
    const vp_mission_config_t mission_config = {5U, 2000000U};
    const vp_mavlink_identity_t identity = {1U, 1U, 255U, 190U, 2U};
    const vp_mavlink_mission_upload_config_t config = {
        5.0f, 3.0f, 4.0f, 1000000U, 100000U, 5U
    };
    vp_mission_t mission;
    vp_mavlink_tx_queue_t queue;
    vp_mavlink_mission_upload_t upload;
    vp_mavlink_message_t message;
    vp_mission_waypoint_t waypoint;
    uint8_t response[5];
    bool armed = false;

    assert(vp_mission_initialize(&mission, &mission_config) == VP_RESULT_OK);
    vp_mavlink_tx_queue_initialize(&queue);
    assert(vp_mavlink_mission_upload_initialize(&upload, &mission, &queue,
        &identity, test_crc, NULL, &config, allow_when_disarmed, &armed) ==
        VP_RESULT_OK);

    message = make_count(2U);
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 100U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT, response, 4U);
    assert(response[0] == 0U && response[1] == 0U);
    assert(response[2] == 255U && response[3] == 190U);

    assert(vp_mavlink_mission_upload_poll(&upload, 100099U) ==
           VP_RESULT_NOT_READY);
    assert(vp_mavlink_mission_upload_poll(&upload, 100100U) == VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT, response, 4U);
    assert(response[0] == 0U && response[1] == 0U);

    message = make_waypoint_item(3U, 1U); /* Recoverable out-of-order item. */
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 200U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT, response, 4U);
    assert(response[0] == 0U && response[1] == 0U);

    message = make_waypoint_item(3U, 0U);
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 300U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT, response, 4U);
    assert(response[0] == 1U && response[1] == 0U);

    message = make_waypoint_item(3U, 1U);
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 400U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_ACK, response, 3U);
    assert(response[2] == 0U); /* MAV_MISSION_ACCEPTED */
    assert(vp_mission_readback(&mission, 0U, &waypoint) == VP_RESULT_OK);
    assert(waypoint.position.latitude_deg > 12.34567 &&
           waypoint.position.latitude_deg < 12.34569);
    assert(waypoint.position.longitude_deg < -45.67889 &&
           waypoint.position.longitude_deg > -45.67900);
    assert(waypoint.position.altitude_reference ==
           VP_ALTITUDE_REFERENCE_HOME_RELATIVE);
    assert(waypoint.acceptance_radius_m == 8.0f);
    assert(waypoint.vertical_acceptance_radius_m == 3.0f);
    assert(waypoint.maximum_speed_m_s == 4.0f);

    assert(vp_mavlink_mission_upload_publish_current(&upload, 1U) == VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_CURRENT, response, 5U);
    assert(response[0] == 1U && response[1] == 0U);
    assert(response[2] == 2U && response[3] == 0U);
    assert(response[4] == 2U); /* MAV_MISSION_STATE_NOT_STARTED */
    {
        vp_mission_update_result_t update = {0};
        update.event = VP_MISSION_EVENT_MISSION_COMPLETE;
        update.current_sequence = 2U;
        update.completed_count = 2U;
        assert(vp_mavlink_mission_upload_publish_event(&upload, &update) == VP_RESULT_OK);
        take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_ITEM_REACHED, response, 1U);
        assert(response[0] == 1U);
        update.event = VP_MISSION_EVENT_MISSION_ABORTED;
        assert(vp_mavlink_mission_upload_publish_event(&upload, &update) == VP_RESULT_NOT_READY);
    }
    assert(vp_mavlink_mission_upload_publish_current(&upload, 3U) == VP_RESULT_DATA_INVALID);

    memset(&message, 0, sizeof(message));
    message.message_id = VP_MAVLINK_MSG_ID_MISSION_REQUEST_LIST;
    message.system_id = 255U;
    message.component_id = 190U;
    message.payload_length = 3U;
    message.payload[0] = 1U;
    message.payload[1] = 1U;
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 250U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_COUNT, response, 4U);
    assert(response[0] == 2U && response[1] == 0U);
    assert(response[2] == 255U && response[3] == 190U);

    memset(&message, 0, sizeof(message));
    message.message_id = VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT;
    message.system_id = 255U;
    message.component_id = 190U;
    message.payload_length = 5U;
    message.payload[2] = 1U;
    message.payload[3] = 1U;
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 260U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_ITEM_INT, response, 37U);
    assert(response[28] == 0U && response[29] == 0U);
    assert(response[30] == 16U);
    assert(response[34] == 3U);
    assert(response[32] == 255U && response[33] == 190U);

    memset(&message, 0, sizeof(message));
    message.message_id = VP_MAVLINK_MSG_ID_MISSION_ACK;
    message.system_id = 255U;
    message.component_id = 190U;
    message.payload_length = 4U;
    message.payload[0] = 1U;
    message.payload[1] = 1U;
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 270U) ==
           VP_RESULT_OK);

    armed = true;
    message = make_count(1U);
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 300U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_ACK, response, 3U);
    assert(response[2] == 14U); /* MAV_MISSION_DENIED */
    assert(mission.committed_count == 2U); /* Prior plan remains committed. */

    armed = false;
    message.message_id = VP_MAVLINK_MSG_ID_MISSION_CLEAR_ALL;
    message.payload_length = 3U;
    message.payload[0] = 1U;
    message.payload[1] = 1U;
    message.payload[2] = 0U;
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 400U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_ACK, response, 3U);
    assert(response[2] == 0U);
    assert(mission.committed_count == 0U);
}

static void test_persistent_upload_and_clear_are_transactional(void)
{
    const vp_mission_config_t mission_config = {5U, 2000000U};
    const vp_mavlink_identity_t identity = {1U, 1U, 255U, 190U, 2U};
    const vp_mavlink_mission_upload_config_t config = {
        5.0f, 3.0f, 4.0f, 1000000U, 100000U, 5U
    };
    vp_mission_t mission;
    vp_mission_t workspace;
    vp_mavlink_tx_queue_t queue;
    vp_mavlink_mission_upload_t upload;
    vp_mavlink_message_t message;
    vp_mission_storage_t storage;
    vp_mission_waypoint_t previous_waypoint = {
        {12.0, 77.0, 20.0f, VP_ALTITUDE_REFERENCE_HOME_RELATIVE},
        4.0f, 3.0f, 2.0f, 6000000U};
    mission_store_fixture_t fixture = {{0}, 0U, false, false};
    uint8_t prior_record[VP_MISSION_STORE_MAX_RECORD_SIZE];
    uint8_t replacement_record[VP_MISSION_STORE_MAX_RECORD_SIZE];
    uint16_t prior_record_length;
    uint16_t replacement_record_length;
    uint8_t response[5];
    bool armed = false;

    assert(vp_mission_initialize(&mission, &mission_config) == VP_RESULT_OK);
    storage.context = &fixture;
    storage.read = NULL;
    storage.write = mission_store_write;
    assert(vp_mission_upload_begin(&mission, 9U, 1U, 0U) == VP_RESULT_OK);
    assert(vp_mission_upload_item(&mission, 9U, 0U, &previous_waypoint, 1U) ==
           VP_RESULT_OK);
    assert(vp_mission_upload_commit(&mission, 9U, 2U) == VP_RESULT_OK);
    assert(vp_mission_store_save(&storage, &mission) == VP_RESULT_OK);
    prior_record_length = fixture.length;
    memcpy(prior_record, fixture.bytes, prior_record_length);

    vp_mavlink_tx_queue_initialize(&queue);
    assert(vp_mavlink_mission_upload_initialize(&upload, &mission, &queue,
        &identity, test_crc, NULL, &config, allow_when_disarmed, &armed) ==
        VP_RESULT_OK);
    assert(vp_mavlink_mission_upload_configure_storage(&upload, &storage,
        &workspace) == VP_RESULT_OK);

    message = make_count(1U);
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 100U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT, response, 4U);
    message = make_waypoint_item(6U, 0U);
    fixture.fail_write = true;
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 200U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT, response, 4U);
    assert(response[0] == 0U && response[1] == 0U);
    assert(upload.storage_failures == 1U);
    assert(upload.upload_active);
    assert(mission.committed_count == 1U);
    assert(mission.committed[0].position.latitude_deg == 12.0);
    assert(fixture.length == prior_record_length);
    assert(memcmp(fixture.bytes, prior_record, prior_record_length) == 0);

    fixture.fail_write = false;
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 300U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_ACK, response, 3U);
    assert(response[2] == 0U);
    assert(!upload.upload_active);
    assert(mission.committed_count == 1U);
    assert(mission.committed[0].position.latitude_deg != 12.0);
    assert(fixture.length > VP_MISSION_STORE_HEADER_SIZE);
    replacement_record_length = fixture.length;
    memcpy(replacement_record, fixture.bytes, replacement_record_length);

    fixture.fail_write = true;
    memset(&message, 0, sizeof(message));
    message.message_id = VP_MAVLINK_MSG_ID_MISSION_CLEAR_ALL;
    message.system_id = 255U;
    message.component_id = 190U;
    message.payload_length = 3U;
    message.payload[0] = 1U;
    message.payload[1] = 1U;
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 400U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_ACK, response, 3U);
    assert(response[2] == 1U); /* Durable clear write failed. */
    assert(mission.committed_count == 1U);
    assert(fixture.length == replacement_record_length);
    assert(memcmp(fixture.bytes, replacement_record,
                  replacement_record_length) == 0);

    fixture.fail_write = false;
    assert(vp_mavlink_mission_upload_handle(&upload, &message, 500U) ==
           VP_RESULT_OK);
    take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_ACK, response, 3U);
    assert(response[2] == 0U);
    assert(mission.committed_count == 0U);
    assert(fixture.length == VP_MISSION_STORE_HEADER_SIZE +
                             VP_MISSION_STORE_CRC_SIZE);
}

static void test_mission_startup_restore(void)
{
    const vp_mission_config_t mission_config = {5U, 2000000U};
    const vp_mavlink_identity_t identity = {1U, 1U, 255U, 190U, 2U};
    const vp_mavlink_mission_upload_config_t config = {
        5.0f, 3.0f, 4.0f, 1000000U, 100000U, 5U
    };
    const vp_mission_waypoint_t saved_waypoint = {
        {25.0, 80.0, 50.0f, VP_ALTITUDE_REFERENCE_HOME_RELATIVE},
        3.0f, 2.0f, 1.0f, 7000000U};
    const vp_mission_waypoint_t existing_waypoint = {
        {10.0, 70.0, 12.0f, VP_ALTITUDE_REFERENCE_HOME_RELATIVE},
        2.0f, 1.0f, 0.5f, 4000000U};
    vp_mission_t mission;
    vp_mission_t source;
    vp_mission_t workspace;
    vp_mavlink_tx_queue_t queue;
    vp_mavlink_mission_upload_t upload;
    vp_mission_storage_t storage;
    mission_store_fixture_t fixture = {{0}, 0U, false, false};
    bool record_present = true;
    bool armed = false;

    storage.context = &fixture;
    storage.read = mission_store_read;
    storage.write = mission_store_write;
    assert(vp_mission_initialize(&mission, &mission_config) == VP_RESULT_OK);
    vp_mavlink_tx_queue_initialize(&queue);
    assert(vp_mavlink_mission_upload_initialize(&upload, &mission, &queue,
        &identity, test_crc, NULL, &config, allow_when_disarmed, &armed) ==
        VP_RESULT_OK);
    assert(vp_mavlink_mission_upload_restore_storage(&upload, &storage,
        &workspace, &record_present) == VP_RESULT_OK);
    assert(!record_present);
    assert(upload.persistence_enabled);
    assert(mission.committed_count == 0U);

    assert(vp_mission_initialize(&source, &mission_config) == VP_RESULT_OK);
    assert(vp_mission_upload_begin(&source, 5U, 1U, 0U) == VP_RESULT_OK);
    assert(vp_mission_upload_item(&source, 5U, 0U, &saved_waypoint, 1U) ==
           VP_RESULT_OK);
    assert(vp_mission_upload_commit(&source, 5U, 2U) == VP_RESULT_OK);
    assert(vp_mission_store_save(&storage, &source) == VP_RESULT_OK);

    assert(vp_mission_initialize(&mission, &mission_config) == VP_RESULT_OK);
    assert(vp_mission_upload_begin(&mission, 6U, 1U, 0U) == VP_RESULT_OK);
    assert(vp_mission_upload_item(&mission, 6U, 0U, &existing_waypoint, 1U) ==
           VP_RESULT_OK);
    assert(vp_mission_upload_commit(&mission, 6U, 2U) == VP_RESULT_OK);
    vp_mavlink_tx_queue_initialize(&queue);
    assert(vp_mavlink_mission_upload_initialize(&upload, &mission, &queue,
        &identity, test_crc, NULL, &config, allow_when_disarmed, &armed) ==
        VP_RESULT_OK);
    fixture.bytes[10] ^= 0x80U;
    record_present = false;
    assert(vp_mavlink_mission_upload_restore_storage(&upload, &storage,
        &workspace, &record_present) == VP_RESULT_DATA_INVALID);
    assert(!record_present);
    assert(!upload.persistence_enabled);
    assert(upload.storage_restore_failed);
    assert(vp_mavlink_mission_upload_configure_storage(&upload, &storage,
        &workspace) == VP_RESULT_NOT_READY);
    assert(!upload.persistence_enabled);
    assert(mission.committed_count == 1U);
    assert(mission.committed[0].position.latitude_deg ==
           existing_waypoint.position.latitude_deg);
    {
        uint8_t response[5];
        vp_mavlink_message_t count_message = make_count(1U);
        assert(vp_mavlink_mission_upload_handle(&upload, &count_message, 3U) ==
               VP_RESULT_OK);
        take_frame(&queue, VP_MAVLINK_MSG_ID_MISSION_ACK, response, 3U);
        assert(response[2] == 1U);
        assert(!upload.upload_active);
    }

    fixture.bytes[10] ^= 0x80U;
    fixture.fail_read = true;
    assert(vp_mavlink_mission_upload_restore_storage(&upload, &storage,
        &workspace, &record_present) == VP_RESULT_IO_ERROR);
    assert(!upload.persistence_enabled);
    assert(mission.committed[0].position.latitude_deg ==
           existing_waypoint.position.latitude_deg);
    fixture.fail_read = false;
    assert(vp_mavlink_mission_upload_restore_storage(&upload, &storage,
        &workspace, &record_present) == VP_RESULT_OK);
    assert(record_present);
    assert(upload.persistence_enabled);
    assert(!upload.storage_restore_failed);
    assert(mission.committed_count == 1U);
    assert(mission.committed[0].position.latitude_deg ==
           saved_waypoint.position.latitude_deg);
}

static void test_progress_outbox_retries_congested_event(void)
{
    const vp_mavlink_identity_t identity = {1U, 1U, 255U, 190U, 2U};
    vp_mission_t mission = {0};
    vp_mavlink_tx_queue_t queue;
    vp_mavlink_mission_upload_t upload = {0};
    vp_mission_progress_outbox_t outbox;
    vp_mission_update_result_t event = {0};
    vp_mission_update_result_t next_event = {0};
    uint8_t dummy = 0xA5U;
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length;
    uint8_t priority;
    uint8_t index;

    mission.committed_count = 2U;
    vp_mavlink_tx_queue_initialize(&queue);
    upload.mission = &mission;
    upload.tx_queue = &queue;
    upload.identity = &identity;
    upload.get_crc_extra = test_crc;
    assert(vp_mission_progress_outbox_initialize(&outbox, 0U) == VP_RESULT_OK);

    event.event = VP_MISSION_EVENT_WAYPOINT_REACHED;
    event.current_sequence = 1U;
    event.completed_count = 1U;
    assert(vp_mission_progress_outbox_observe(&outbox, &event, 2U) ==
           VP_RESULT_OK);
    assert(vp_mission_progress_outbox_observe(&outbox, &event, 2U) ==
           VP_RESULT_NOT_READY);
    for (index = 0U; index < VP_MAVLINK_TX_QUEUE_CAPACITY; ++index) {
        assert(vp_mavlink_tx_queue_enqueue(&queue, &dummy, 1U, 0U) ==
               VP_RESULT_OK);
    }
    assert(vp_mission_progress_outbox_publish_one(&outbox, &upload) ==
           VP_RESULT_NOT_READY);
    assert(outbox.count == 1U);
    assert(queue.accepted_frames == VP_MAVLINK_TX_QUEUE_CAPACITY);

    assert(vp_mavlink_tx_queue_dequeue(&queue, frame, sizeof(frame),
                                       &frame_length, &priority) == VP_RESULT_OK);
    assert(vp_mission_progress_outbox_publish_one(&outbox, &upload) ==
           VP_RESULT_OK);
    assert(outbox.count == 0U);
    assert(queue.accepted_frames == VP_MAVLINK_TX_QUEUE_CAPACITY + 1U);
    assert(vp_mission_progress_outbox_publish_one(&outbox, &upload) ==
           VP_RESULT_NOT_READY);

    next_event.event = VP_MISSION_EVENT_MISSION_COMPLETE;
    next_event.current_sequence = 2U;
    next_event.completed_count = 2U;
    assert(vp_mission_progress_outbox_initialize(&outbox, 0U) == VP_RESULT_OK);
    event.event = (vp_mission_event_t)99;
    assert(vp_mission_progress_outbox_observe(&outbox, &event, 2U) ==
           VP_RESULT_DATA_INVALID);
    assert(vp_mission_progress_outbox_observe(&outbox, &next_event, 2U) ==
           VP_RESULT_DATA_INVALID);
    event.event = VP_MISSION_EVENT_WAYPOINT_REACHED;
    event.current_sequence = 1U;
    event.completed_count = 1U;
    assert(vp_mission_progress_outbox_observe(&outbox, &event, 2U) ==
           VP_RESULT_OK);
    assert(vp_mission_progress_outbox_observe(&outbox, &next_event, 2U) ==
           VP_RESULT_OK);
    {
        vp_mission_progress_outbox_t corrupted = outbox;
        corrupted.read_index = VP_MISSION_MAX_WAYPOINTS;
        assert(vp_mission_progress_outbox_publish_one(&corrupted, &upload) ==
               VP_RESULT_DATA_INVALID);
        assert(corrupted.count == outbox.count);
    }
}

int main(void)
{
    test_upload_commit_abort_and_disarmed_clear();
    test_persistent_upload_and_clear_are_transactional();
    test_mission_startup_restore();
    test_progress_outbox_retries_congested_event();
    return 0;
}
