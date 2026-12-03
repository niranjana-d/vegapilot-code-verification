#include "mavlink_mission_upload.h"

#include <float.h>
#include <math.h>
#include <string.h>

#define VP_MAV_MISSION_TYPE_MISSION 0U
#define VP_MAV_MISSION_ACCEPTED 0U
#define VP_MAV_MISSION_ERROR 1U
#define VP_MAV_MISSION_UNSUPPORTED_FRAME 2U
#define VP_MAV_MISSION_UNSUPPORTED 3U
#define VP_MAV_MISSION_NO_SPACE 4U
#define VP_MAV_MISSION_INVALID 5U
#define VP_MAV_MISSION_INVALID_SEQUENCE 13U
#define VP_MAV_MISSION_DENIED 14U
#define VP_MAV_MISSION_OPERATION_CANCELLED 15U
#define VP_MAV_CMD_NAV_WAYPOINT 16U
#define VP_MAV_FRAME_GLOBAL 0U
#define VP_MAV_FRAME_GLOBAL_RELATIVE_ALT 3U
#define VP_MAV_FRAME_GLOBAL_INT 5U
#define VP_MAV_FRAME_GLOBAL_RELATIVE_ALT_INT 6U
#define VP_MISSION_REQUEST_PRIORITY 5U
#define VP_MISSION_ACK_PRIORITY 6U
#define VP_MISSION_PROGRESS_PRIORITY 4U
#define VP_MAV_MISSION_STATE_NOT_STARTED 2U
#define VP_MAV_MISSION_STATE_ACTIVE 3U
#define VP_MAV_MISSION_STATE_COMPLETE 5U

static uint16_t vp_mission_read_u16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static uint32_t vp_mission_read_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static int32_t vp_mission_read_i32(const uint8_t *data)
{
    const uint32_t bits = vp_mission_read_u32(data);
    int32_t value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static float vp_mission_read_float(const uint8_t *data)
{
    const uint32_t bits = vp_mission_read_u32(data);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void vp_mission_write_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void vp_mission_write_u32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static void vp_mission_write_i32(uint8_t *data, int32_t value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    vp_mission_write_u32(data, bits);
}

static void vp_mission_write_float(uint8_t *data, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    vp_mission_write_u32(data, bits);
}

static vp_result_t vp_mission_enqueue_message(
    vp_mavlink_mission_upload_t *upload,
    vp_mavlink_message_t *message,
    uint8_t priority)
{
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length = 0U;
    vp_result_t result;
    message->version = upload->identity->wire_version;
    message->sequence = upload->next_tx_sequence++;
    message->system_id = upload->identity->local_system_id;
    message->component_id = upload->identity->local_component_id;
    result = vp_mavlink_encode(message, upload->get_crc_extra,
                               upload->dialect_context, frame, sizeof(frame),
                               &frame_length);
    if (result != VP_RESULT_OK) {
        return result;
    }
    return vp_mavlink_tx_queue_enqueue(upload->tx_queue, frame,
                                       frame_length, priority);
}

static vp_result_t vp_mission_send_ack(
    vp_mavlink_mission_upload_t *upload,
    const vp_mavlink_message_t *request,
    uint8_t result_code)
{
    vp_mavlink_message_t response;
    memset(&response, 0, sizeof(response));
    response.message_id = VP_MAVLINK_MSG_ID_MISSION_ACK;
    response.payload_length = upload->identity->wire_version == 1U ? 3U : 4U;
    response.payload[0] = request->system_id;
    response.payload[1] = request->component_id;
    response.payload[2] = result_code;
    if (response.payload_length >= 4U) {
        response.payload[3] = VP_MAV_MISSION_TYPE_MISSION;
    }
    return vp_mission_enqueue_message(upload, &response,
                                      VP_MISSION_ACK_PRIORITY);
}

static vp_result_t vp_mission_send_count(
    vp_mavlink_mission_upload_t *upload,
    const vp_mavlink_message_t *request,
    uint16_t count)
{
    vp_mavlink_message_t response;
    memset(&response, 0, sizeof(response));
    response.message_id = VP_MAVLINK_MSG_ID_MISSION_COUNT;
    response.payload_length = upload->identity->wire_version == 1U ? 4U : 9U;
    vp_mission_write_u16(&response.payload[0], count);
    response.payload[2] = request->system_id;
    response.payload[3] = request->component_id;
    if (response.payload_length >= 5U) {
        response.payload[4] = VP_MAV_MISSION_TYPE_MISSION;
    }
    /* opaque_id remains zero, meaning that plan IDs are not provided. */
    return vp_mission_enqueue_message(upload, &response,
                                      VP_MISSION_REQUEST_PRIORITY);
}

static vp_result_t vp_mission_send_item(
    vp_mavlink_mission_upload_t *upload,
    uint16_t sequence,
    uint8_t target_system,
    uint8_t target_component)
{
    vp_mission_waypoint_t waypoint;
    vp_mavlink_message_t response;
    uint8_t altitude_frame;
    int32_t latitude_e7;
    int32_t longitude_e7;
    float altitude_m;
    vp_result_t result;

    if (sequence >= upload->download_count ||
        upload->mission->committed_count != upload->download_count) {
        return VP_RESULT_NOT_READY;
    }
    result = vp_mission_readback(upload->mission, sequence, &waypoint);
    if (result != VP_RESULT_OK) {
        return result;
    }
    if (waypoint.position.altitude_reference == VP_ALTITUDE_REFERENCE_MSL) {
        altitude_frame = VP_MAV_FRAME_GLOBAL;
    } else if (waypoint.position.altitude_reference ==
               VP_ALTITUDE_REFERENCE_HOME_RELATIVE) {
        altitude_frame = VP_MAV_FRAME_GLOBAL_RELATIVE_ALT;
    } else {
        return VP_RESULT_UNSUPPORTED;
    }
    /* These policy values are not part of MAV_CMD_NAV_WAYPOINT. Refuse a
     * lossy readback when the plan does not use this adapter's defaults. */
    if (waypoint.vertical_acceptance_radius_m !=
            upload->config.vertical_acceptance_m ||
        waypoint.maximum_speed_m_s != upload->config.maximum_arrival_speed_m_s ||
        waypoint.timeout_us != upload->config.waypoint_timeout_us ||
        !isfinite(waypoint.position.latitude_deg) ||
        !isfinite(waypoint.position.longitude_deg) ||
        !isfinite(waypoint.position.altitude_m) ||
        !isfinite(waypoint.acceptance_radius_m) ||
        waypoint.position.latitude_deg < -90.0 ||
        waypoint.position.latitude_deg > 90.0 ||
        waypoint.position.longitude_deg < -180.0 ||
        waypoint.position.longitude_deg > 180.0 ||
        fabs((double)waypoint.position.altitude_m) > (double)FLT_MAX) {
        return VP_RESULT_UNSUPPORTED;
    }
    latitude_e7 = (int32_t)llround(waypoint.position.latitude_deg * 1.0e7);
    longitude_e7 = (int32_t)llround(waypoint.position.longitude_deg * 1.0e7);
    altitude_m = (float)waypoint.position.altitude_m;
    if (!isfinite(altitude_m)) {
        return VP_RESULT_UNSUPPORTED;
    }

    memset(&response, 0, sizeof(response));
    response.message_id = VP_MAVLINK_MSG_ID_MISSION_ITEM_INT;
    response.payload_length = upload->identity->wire_version == 1U ? 37U : 38U;
    vp_mission_write_float(&response.payload[4],
                           waypoint.acceptance_radius_m);
    vp_mission_write_float(&response.payload[12], NAN);
    vp_mission_write_i32(&response.payload[16], latitude_e7);
    vp_mission_write_i32(&response.payload[20], longitude_e7);
    vp_mission_write_float(&response.payload[24], altitude_m);
    vp_mission_write_u16(&response.payload[28], sequence);
    vp_mission_write_u16(&response.payload[30], VP_MAV_CMD_NAV_WAYPOINT);
    response.payload[32] = target_system;
    response.payload[33] = target_component;
    response.payload[34] = altitude_frame;
    response.payload[35] = upload->mission->current_sequence == sequence ? 1U : 0U;
    response.payload[36] = 1U;
    if (response.payload_length >= 38U) {
        response.payload[37] = VP_MAV_MISSION_TYPE_MISSION;
    }
    return vp_mission_enqueue_message(upload, &response,
                                      VP_MISSION_REQUEST_PRIORITY);
}

static vp_result_t vp_mission_send_request(
    vp_mavlink_mission_upload_t *upload,
    uint8_t target_system,
    uint8_t target_component,
    uint64_t now_us)
{
    vp_mavlink_message_t request;
    vp_result_t result;
    memset(&request, 0, sizeof(request));
    request.message_id = VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT;
    request.payload_length = upload->identity->wire_version == 1U ? 4U : 5U;
    vp_mission_write_u16(&request.payload[0], upload->expected_sequence);
    request.payload[2] = target_system;
    request.payload[3] = target_component;
    if (request.payload_length >= 5U) {
        request.payload[4] = VP_MAV_MISSION_TYPE_MISSION;
    }
    result = vp_mission_enqueue_message(upload, &request,
                                        VP_MISSION_REQUEST_PRIORITY);
    if (result == VP_RESULT_OK) {
        upload->last_request_us = now_us;
        upload->request_time_valid = true;
        upload->retries++;
    }
    return result;
}

static bool vp_mission_target_matches(
    const vp_mavlink_mission_upload_t *upload,
    const vp_mavlink_message_t *message,
    uint8_t target_system,
    uint8_t target_component,
    uint8_t mission_type)
{
    return target_system == upload->identity->local_system_id &&
           (target_component == 0U || target_component ==
                                          upload->identity->local_component_id) &&
           mission_type == VP_MAV_MISSION_TYPE_MISSION &&
           message->system_id == upload->identity->gcs_system_id &&
           message->component_id == upload->identity->gcs_component_id;
}

static vp_result_t vp_mission_decode_item(
    const vp_mavlink_mission_upload_t *upload,
    const vp_mavlink_message_t *message,
    vp_mission_waypoint_t *out_waypoint,
    uint16_t *out_sequence,
    uint8_t *out_error)
{
    uint8_t frame;
    uint8_t mission_type = VP_MAV_MISSION_TYPE_MISSION;
    uint16_t command;
    double latitude;
    double longitude;
    float hold_time;
    float acceptance_radius;
    float pass_radius;
    float yaw;
    float altitude;
    bool integer_coordinates;

    if (message->payload_length < 37U) {
        *out_error = VP_MAV_MISSION_INVALID;
        return VP_RESULT_DATA_INVALID;
    }
    command = vp_mission_read_u16(&message->payload[30]);
    frame = message->payload[34];
    if (message->payload_length >= 38U) {
        mission_type = message->payload[37];
    }
    if (mission_type != VP_MAV_MISSION_TYPE_MISSION) {
        *out_error = VP_MAV_MISSION_UNSUPPORTED;
        return VP_RESULT_UNSUPPORTED;
    }
    if (command != VP_MAV_CMD_NAV_WAYPOINT) {
        *out_error = VP_MAV_MISSION_UNSUPPORTED;
        return VP_RESULT_UNSUPPORTED;
    }
    if (message->payload[35] > 1U || message->payload[36] == 0U) {
        *out_error = VP_MAV_MISSION_UNSUPPORTED;
        return VP_RESULT_UNSUPPORTED;
    }
    integer_coordinates = message->message_id ==
                          VP_MAVLINK_MSG_ID_MISSION_ITEM_INT;
    if (integer_coordinates) {
        latitude = (double)vp_mission_read_i32(&message->payload[16]) / 1.0e7;
        longitude = (double)vp_mission_read_i32(&message->payload[20]) / 1.0e7;
    } else {
        latitude = (double)vp_mission_read_float(&message->payload[16]);
        longitude = (double)vp_mission_read_float(&message->payload[20]);
    }
    altitude = vp_mission_read_float(&message->payload[24]);
    hold_time = vp_mission_read_float(&message->payload[0]);
    acceptance_radius = vp_mission_read_float(&message->payload[4]);
    pass_radius = vp_mission_read_float(&message->payload[8]);
    yaw = vp_mission_read_float(&message->payload[12]);
    if (!isfinite(hold_time) || hold_time != 0.0f ||
        !isfinite(pass_radius) || pass_radius != 0.0f ||
        (!isnan(yaw) && (!isfinite(yaw) || yaw != 0.0f))) {
        *out_error = VP_MAV_MISSION_UNSUPPORTED;
        return VP_RESULT_UNSUPPORTED;
    }
    if (!isfinite(acceptance_radius) || acceptance_radius < 0.0f ||
        !isfinite(altitude)) {
        *out_error = VP_MAV_MISSION_INVALID;
        return VP_RESULT_DATA_INVALID;
    }
    if (acceptance_radius == 0.0f) {
        acceptance_radius = upload->config.default_horizontal_acceptance_m;
    }
    memset(out_waypoint, 0, sizeof(*out_waypoint));
    out_waypoint->position.latitude_deg = latitude;
    out_waypoint->position.longitude_deg = longitude;
    out_waypoint->position.altitude_m = altitude;
    if (frame == VP_MAV_FRAME_GLOBAL || frame == VP_MAV_FRAME_GLOBAL_INT) {
        out_waypoint->position.altitude_reference = VP_ALTITUDE_REFERENCE_MSL;
    } else if (frame == VP_MAV_FRAME_GLOBAL_RELATIVE_ALT ||
               frame == VP_MAV_FRAME_GLOBAL_RELATIVE_ALT_INT) {
        out_waypoint->position.altitude_reference =
            VP_ALTITUDE_REFERENCE_HOME_RELATIVE;
    } else {
        *out_error = VP_MAV_MISSION_UNSUPPORTED_FRAME;
        return VP_RESULT_UNSUPPORTED;
    }
    out_waypoint->acceptance_radius_m = acceptance_radius;
    out_waypoint->vertical_acceptance_radius_m =
        upload->config.vertical_acceptance_m;
    out_waypoint->maximum_speed_m_s = upload->config.maximum_arrival_speed_m_s;
    out_waypoint->timeout_us = upload->config.waypoint_timeout_us;
    *out_sequence = vp_mission_read_u16(&message->payload[28]);
    *out_error = VP_MAV_MISSION_ACCEPTED;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_mission_upload_initialize(
    vp_mavlink_mission_upload_t *upload,
    vp_mission_t *mission,
    vp_mavlink_tx_queue_t *tx_queue,
    const vp_mavlink_identity_t *identity,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    const vp_mavlink_mission_upload_config_t *config,
    vp_mavlink_mission_change_policy_fn authorize_change,
    void *policy_context)
{
    if (upload == NULL || mission == NULL || mission->config.maximum_waypoints == 0U ||
        tx_queue == NULL || get_crc_extra == NULL || config == NULL ||
        authorize_change == NULL ||
        vp_mavlink_identity_validate(identity) != VP_RESULT_OK ||
        !isfinite(config->default_horizontal_acceptance_m) ||
        config->default_horizontal_acceptance_m <= 0.0f ||
        !isfinite(config->vertical_acceptance_m) ||
        config->vertical_acceptance_m <= 0.0f ||
        !isfinite(config->maximum_arrival_speed_m_s) ||
        config->maximum_arrival_speed_m_s <= 0.0f ||
        config->waypoint_timeout_us == 0U ||
        config->request_retry_interval_us == 0U ||
        config->maximum_request_retries == 0U ||
        config->request_retry_interval_us >= mission->config.upload_timeout_us ||
        config->request_retry_interval_us >
            mission->config.upload_timeout_us / config->maximum_request_retries) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(upload, 0, sizeof(*upload));
    upload->mission = mission;
    upload->tx_queue = tx_queue;
    upload->identity = identity;
    upload->get_crc_extra = get_crc_extra;
    upload->dialect_context = dialect_context;
    upload->authorize_change = authorize_change;
    upload->policy_context = policy_context;
    upload->config = *config;
    upload->next_upload_id = 1U;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_mission_upload_configure_storage(
    vp_mavlink_mission_upload_t *upload,
    const vp_mission_storage_t *storage,
    vp_mission_t *workspace)
{
    if (upload == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (upload->storage_restore_failed) return VP_RESULT_NOT_READY;
    if (storage == NULL || storage->write == NULL ||
        workspace == NULL || upload->mission == NULL ||
        workspace == upload->mission || upload->upload_active ||
        upload->download_active ||
        upload->mission->state == VP_MISSION_STATE_ACTIVE ||
        upload->mission->state == VP_MISSION_STATE_UPLOADING ||
        upload->mission->upload_active)
        return VP_RESULT_INVALID_ARGUMENT;
    upload->mission_storage = *storage;
    upload->storage_workspace = workspace;
    upload->persistence_enabled = true;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_mission_upload_restore_storage(
    vp_mavlink_mission_upload_t *upload,
    const vp_mission_storage_t *storage,
    vp_mission_t *workspace,
    bool *out_record_present)
{
    vp_result_t result;
    bool record_present;
    if (upload == NULL || storage == NULL || storage->read == NULL ||
        storage->write == NULL || workspace == NULL ||
        out_record_present == NULL || upload->mission == NULL ||
        workspace == upload->mission || upload->upload_active ||
        upload->download_active || upload->persistence_enabled ||
        upload->mission->state == VP_MISSION_STATE_ACTIVE ||
        upload->mission->state == VP_MISSION_STATE_UPLOADING ||
        upload->mission->upload_active)
        return VP_RESULT_INVALID_ARGUMENT;
    result = vp_mission_store_load(storage, &upload->mission->config,
                                   upload->mission);
    if (result == VP_RESULT_NOT_READY) {
        record_present = false;
    } else if (result != VP_RESULT_OK) {
        upload->storage_restore_failed = true;
        return result;
    } else {
        record_present = true;
    }
    upload->mission_storage = *storage;
    upload->storage_workspace = workspace;
    upload->persistence_enabled = true;
    upload->storage_restore_failed = false;
    *out_record_present = record_present;
    return VP_RESULT_OK;
}

static vp_result_t vp_mission_upload_commit_plan(
    vp_mavlink_mission_upload_t *upload,
    const vp_mavlink_message_t *message, uint16_t sequence, uint64_t now_us)
{
    vp_result_t result;
    if (upload->persistence_enabled) {
        result = vp_mission_store_commit_upload(&upload->mission_storage,
            upload->storage_workspace, upload->mission,
            upload->mission->upload_id, now_us);
    } else {
        result = vp_mission_upload_commit(upload->mission,
            upload->mission->upload_id, now_us);
    }
    if (result != VP_RESULT_OK) {
        if (upload->persistence_enabled && upload->mission->upload_active &&
            (result == VP_RESULT_IO_ERROR || result == VP_RESULT_NOT_READY)) {
            /* Retain the complete candidate and ask for its final item again;
             * this drives a protocol-level retry without a terminal ACK. */
            upload->storage_failures++;
            upload->expected_sequence = sequence;
            upload->request_time_valid = false;
            return vp_mission_send_request(upload, message->system_id,
                                           message->component_id, now_us);
        }
        upload->rejected_uploads++;
        if (upload->mission->upload_active)
            vp_mission_upload_cancel(upload->mission);
        upload->upload_active = false;
        return vp_mission_send_ack(upload, message, VP_MAV_MISSION_INVALID);
    }
    upload->upload_active = false;
    upload->completed_item_sequence = sequence;
    upload->completed_item_valid = true;
    upload->accepted_uploads++;
    return vp_mission_send_ack(upload, message, VP_MAV_MISSION_ACCEPTED);
}

static vp_result_t vp_mission_upload_clear_plan(
    vp_mavlink_mission_upload_t *upload)
{
    if (upload->persistence_enabled) {
        return vp_mission_store_clear(&upload->mission_storage,
            upload->storage_workspace, upload->mission, true);
    }
    return vp_mission_clear(upload->mission, true);
}

static uint8_t vp_mission_clear_ack_result(
    const vp_mavlink_mission_upload_t *upload, vp_result_t result)
{
    if (!upload->persistence_enabled || result == VP_RESULT_NOT_READY ||
        result == VP_RESULT_INVALID_ARGUMENT)
        return VP_MAV_MISSION_DENIED;
    return VP_MAV_MISSION_ERROR;
}

static vp_result_t vp_mission_start_upload(
    vp_mavlink_mission_upload_t *upload,
    const vp_mavlink_message_t *message,
    uint16_t count,
    uint64_t now_us)
{
    vp_result_t result;
    uint8_t mission_type = message->payload_length >= 5U
        ? message->payload[4] : VP_MAV_MISSION_TYPE_MISSION;
    if (mission_type != VP_MAV_MISSION_TYPE_MISSION) {
        upload->rejected_uploads++;
        return vp_mission_send_ack(upload, message,
                                   VP_MAV_MISSION_UNSUPPORTED);
    }
    if (!vp_mission_target_matches(upload, message, message->payload[2],
                                   message->payload[3], mission_type)) {
        upload->rejected_uploads++;
        return vp_mission_send_ack(upload, message, VP_MAV_MISSION_DENIED);
    }
    result = upload->authorize_change(upload->policy_context, message,
                                      count == 0U);
    if (result != VP_RESULT_OK) {
        upload->rejected_uploads++;
        return vp_mission_send_ack(upload, message, VP_MAV_MISSION_DENIED);
    }
    if (upload->storage_restore_failed) {
        upload->rejected_uploads++;
        return vp_mission_send_ack(upload, message, VP_MAV_MISSION_ERROR);
    }
    upload->download_active = false;
    if (upload->upload_active) {
        vp_mission_upload_cancel(upload->mission);
        upload->upload_active = false;
        upload->request_time_valid = false;
    }
    if (count == 0U) {
        result = vp_mission_upload_clear_plan(upload);
        if (result != VP_RESULT_OK) {
            upload->rejected_uploads++;
            return vp_mission_send_ack(upload, message,
                vp_mission_clear_ack_result(upload, result));
        }
        upload->upload_active = false;
        upload->completed_item_valid = false;
        upload->accepted_uploads++;
        return vp_mission_send_ack(upload, message, VP_MAV_MISSION_ACCEPTED);
    }
    if (count > upload->mission->config.maximum_waypoints) {
        upload->rejected_uploads++;
        return vp_mission_send_ack(upload, message, VP_MAV_MISSION_NO_SPACE);
    }
    upload->next_upload_id++;
    if (upload->next_upload_id == 0U) {
        upload->next_upload_id = 1U;
    }
    result = vp_mission_upload_begin(upload->mission, upload->next_upload_id,
                                     count, now_us);
    if (result != VP_RESULT_OK) {
        upload->rejected_uploads++;
        return vp_mission_send_ack(upload, message, VP_MAV_MISSION_DENIED);
    }
    upload->expected_count = count;
    upload->expected_sequence = 0U;
    upload->retries = 0U;
    upload->request_time_valid = false;
    upload->upload_active = true;
    upload->completed_item_valid = false;
    return vp_mission_send_request(upload, message->system_id,
                                   message->component_id, now_us);
}

vp_result_t vp_mavlink_mission_upload_handle(
    vp_mavlink_mission_upload_t *upload,
    const vp_mavlink_message_t *message,
    uint64_t now_us)
{
    if (upload == NULL || message == NULL || upload->mission == NULL ||
        upload->tx_queue == NULL || upload->identity == NULL ||
        upload->get_crc_extra == NULL || upload->authorize_change == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (message->message_id == VP_MAVLINK_MSG_ID_MISSION_REQUEST_LIST) {
        uint8_t mission_type;
        if (message->payload_length < 2U) {
            return VP_RESULT_DATA_INVALID;
        }
        mission_type = message->payload_length >= 3U
            ? message->payload[2] : VP_MAV_MISSION_TYPE_MISSION;
        if (mission_type != VP_MAV_MISSION_TYPE_MISSION) {
            return vp_mission_send_ack(upload, message,
                                       VP_MAV_MISSION_UNSUPPORTED);
        }
        if (!vp_mission_target_matches(upload, message, message->payload[0],
                                       message->payload[1], mission_type)) {
            upload->rejected_uploads++;
            return vp_mission_send_ack(upload, message,
                                       VP_MAV_MISSION_DENIED);
        }
        upload->download_count = upload->mission->committed_count;
        upload->download_active = upload->download_count > 0U;
        return vp_mission_send_count(upload, message, upload->download_count);
    }
    if (message->message_id == VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT ||
        message->message_id == VP_MAVLINK_MSG_ID_MISSION_REQUEST) {
        uint16_t sequence;
        uint8_t target_system;
        uint8_t target_component;
        uint8_t mission_type;
        vp_result_t result;
        if (message->message_id == VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT) {
            if (message->payload_length < 4U) {
                return VP_RESULT_DATA_INVALID;
            }
            sequence = vp_mission_read_u16(&message->payload[0]);
            target_system = message->payload[2];
            target_component = message->payload[3];
            mission_type = message->payload_length >= 5U
                ? message->payload[4] : VP_MAV_MISSION_TYPE_MISSION;
        } else {
            if (message->payload_length < 3U) {
                return VP_RESULT_DATA_INVALID;
            }
            target_system = message->payload[0];
            target_component = message->payload[1];
            sequence = vp_mission_read_u16(&message->payload[2]);
            mission_type = message->payload_length >= 4U
                ? message->payload[3] : VP_MAV_MISSION_TYPE_MISSION;
        }
        if (mission_type != VP_MAV_MISSION_TYPE_MISSION) {
            return vp_mission_send_ack(upload, message,
                                       VP_MAV_MISSION_UNSUPPORTED);
        }
        if (!upload->download_active ||
            !vp_mission_target_matches(upload, message, target_system,
                                       target_component, mission_type)) {
            return vp_mission_send_ack(upload, message, VP_MAV_MISSION_DENIED);
        }
        result = vp_mission_send_item(upload, sequence, message->system_id,
                                      message->component_id);
        if (result == VP_RESULT_UNSUPPORTED) {
            upload->download_active = false;
            return vp_mission_send_ack(upload, message,
                                       VP_MAV_MISSION_UNSUPPORTED);
        }
        if (result == VP_RESULT_NOT_READY) {
            upload->download_active = false;
            return vp_mission_send_ack(upload, message,
                                       VP_MAV_MISSION_INVALID_SEQUENCE);
        }
        return result;
    }
    if (message->message_id == VP_MAVLINK_MSG_ID_MISSION_ACK &&
        upload->download_active) {
        uint8_t mission_type;
        if (message->payload_length < 3U) {
            return VP_RESULT_DATA_INVALID;
        }
        mission_type = message->payload_length >= 4U
            ? message->payload[3] : VP_MAV_MISSION_TYPE_MISSION;
        if (!vp_mission_target_matches(upload, message, message->payload[0],
                                       message->payload[1], mission_type)) {
            return VP_RESULT_DATA_INVALID;
        }
        upload->download_active = false;
        return VP_RESULT_OK;
    }
    if (message->message_id == VP_MAVLINK_MSG_ID_MISSION_COUNT) {
        uint8_t mission_type;
        uint16_t count;
        if (message->payload_length < 4U) {
            return VP_RESULT_DATA_INVALID;
        }
        count = vp_mission_read_u16(&message->payload[0]);
        mission_type = message->payload_length >= 5U
            ? message->payload[4] : VP_MAV_MISSION_TYPE_MISSION;
        if (upload->upload_active && count == upload->expected_count &&
            vp_mission_target_matches(upload, message, message->payload[2],
                                      message->payload[3], mission_type)) {
            vp_result_t policy_result = upload->authorize_change(
                upload->policy_context, message, false);
            if (policy_result != VP_RESULT_OK) {
                vp_mission_upload_cancel(upload->mission);
                upload->upload_active = false;
                upload->rejected_uploads++;
                return vp_mission_send_ack(upload, message,
                                           VP_MAV_MISSION_DENIED);
            }
            upload->request_time_valid = false;
            return vp_mission_send_request(upload, message->system_id,
                                           message->component_id, now_us);
        }
        return vp_mission_start_upload(upload, message, count, now_us);
    }
    if (message->message_id == VP_MAVLINK_MSG_ID_MISSION_CLEAR_ALL) {
        uint8_t mission_type = message->payload_length >= 3U
            ? message->payload[2] : VP_MAV_MISSION_TYPE_MISSION;
        vp_result_t result;
        if (message->payload_length < 2U) {
            upload->rejected_uploads++;
            return VP_RESULT_DATA_INVALID;
        }
        if (mission_type != VP_MAV_MISSION_TYPE_MISSION) {
            upload->rejected_uploads++;
            return vp_mission_send_ack(upload, message,
                                       VP_MAV_MISSION_UNSUPPORTED);
        }
        if (!vp_mission_target_matches(upload, message, message->payload[0],
                                       message->payload[1], mission_type)) {
            upload->rejected_uploads++;
            return vp_mission_send_ack(upload, message, VP_MAV_MISSION_DENIED);
        }
        result = upload->authorize_change(upload->policy_context, message, true);
        if (result == VP_RESULT_OK) {
            if (upload->storage_restore_failed) {
                upload->rejected_uploads++;
                return vp_mission_send_ack(upload, message,
                                           VP_MAV_MISSION_ERROR);
            }
            if (upload->upload_active) {
                vp_mission_upload_cancel(upload->mission);
                upload->upload_active = false;
                upload->request_time_valid = false;
            }
            result = vp_mission_upload_clear_plan(upload);
        }
        if (result != VP_RESULT_OK) {
            upload->rejected_uploads++;
            return vp_mission_send_ack(upload, message,
                vp_mission_clear_ack_result(upload, result));
        }
        upload->upload_active = false;
        upload->download_active = false;
        upload->completed_item_valid = false;
        upload->accepted_uploads++;
        return vp_mission_send_ack(upload, message, VP_MAV_MISSION_ACCEPTED);
    }
    if (message->message_id == VP_MAVLINK_MSG_ID_MISSION_ITEM_INT ||
        message->message_id == VP_MAVLINK_MSG_ID_MISSION_ITEM) {
        vp_mission_waypoint_t waypoint;
        uint16_t sequence;
        uint8_t mission_type = message->payload_length >= 38U
            ? message->payload[37] : VP_MAV_MISSION_TYPE_MISSION;
        uint8_t error_code;
        vp_result_t result;
        if (!upload->upload_active && upload->completed_item_valid &&
            message->payload_length >= 37U &&
            vp_mission_read_u16(&message->payload[28]) ==
                upload->completed_item_sequence &&
            vp_mission_target_matches(upload, message, message->payload[32],
                message->payload[33], mission_type)) {
            return vp_mission_send_ack(upload, message,
                                       VP_MAV_MISSION_ACCEPTED);
        }
        if (!upload->upload_active || message->payload_length < 37U ||
            !vp_mission_target_matches(upload, message,
                message->payload[32], message->payload[33], mission_type)) {
            upload->rejected_uploads++;
            return upload->upload_active
                ? vp_mission_send_ack(upload, message, VP_MAV_MISSION_DENIED)
                : VP_RESULT_NOT_READY;
        }
        result = upload->authorize_change(upload->policy_context, message,
                                          false);
        if (result != VP_RESULT_OK) {
            vp_mission_upload_cancel(upload->mission);
            upload->upload_active = false;
            upload->rejected_uploads++;
            return vp_mission_send_ack(upload, message, VP_MAV_MISSION_DENIED);
        }
        result = vp_mission_decode_item(upload, message, &waypoint,
                                        &sequence, &error_code);
        if (result != VP_RESULT_OK) {
            vp_mission_upload_cancel(upload->mission);
            upload->upload_active = false;
            upload->rejected_uploads++;
            return vp_mission_send_ack(upload, message, error_code);
        }
        if (sequence == upload->expected_sequence) {
            result = vp_mission_upload_item(upload->mission,
                upload->mission->upload_id, sequence, &waypoint, now_us);
            if (result != VP_RESULT_OK) {
                vp_mission_upload_cancel(upload->mission);
                upload->upload_active = false;
                upload->rejected_uploads++;
                return vp_mission_send_ack(upload, message,
                                           VP_MAV_MISSION_INVALID);
            }
            upload->expected_sequence++;
            upload->retries = 0U;
            upload->request_time_valid = false;
            if (upload->expected_sequence == upload->expected_count) {
                return vp_mission_upload_commit_plan(upload, message, sequence,
                                                     now_us);
            }
        } else if (sequence + 1U == upload->expected_sequence &&
                   upload->mission->previous_upload_item_valid) {
            result = vp_mission_upload_item(upload->mission,
                upload->mission->upload_id, sequence, &waypoint, now_us);
            if (result != VP_RESULT_OK) {
                vp_mission_upload_cancel(upload->mission);
                upload->upload_active = false;
                upload->rejected_uploads++;
                return vp_mission_send_ack(upload, message,
                                           VP_MAV_MISSION_INVALID);
            }
            if (upload->expected_sequence == upload->expected_count) {
                return vp_mission_upload_commit_plan(upload, message, sequence,
                                                     now_us);
            }
        } else {
            /* Out-of-sequence packet: keep the transaction and ask again. */
            upload->request_time_valid = false;
        }
        return vp_mission_send_request(upload, message->system_id,
                                       message->component_id, now_us);
    }
    return VP_RESULT_UNSUPPORTED;
}

vp_result_t vp_mavlink_mission_upload_poll(
    vp_mavlink_mission_upload_t *upload,
    uint64_t now_us)
{
    uint64_t elapsed;
    if (upload == NULL || upload->mission == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!upload->upload_active) {
        return VP_RESULT_NOT_READY;
    }
    if (!upload->request_time_valid) {
        /* The poll has no peer address; caller supplies the configured GCS. */
        return vp_mission_send_request(upload,
            upload->identity->gcs_system_id,
            upload->identity->gcs_component_id, now_us);
    }
    if (now_us < upload->last_request_us) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    elapsed = now_us - upload->last_request_us;
    if (elapsed < upload->config.request_retry_interval_us) {
        return VP_RESULT_NOT_READY;
    }
    if (upload->retries >= upload->config.maximum_request_retries) {
        vp_mavlink_message_t timed_out_request = {0};
        vp_mission_upload_cancel(upload->mission);
        upload->upload_active = false;
        upload->rejected_uploads++;
        timed_out_request.system_id = upload->identity->gcs_system_id;
        timed_out_request.component_id = upload->identity->gcs_component_id;
        return vp_mission_send_ack(upload, &timed_out_request,
                                   VP_MAV_MISSION_OPERATION_CANCELLED);
    }
    return vp_mission_send_request(upload, upload->identity->gcs_system_id,
        upload->identity->gcs_component_id, now_us);
}

vp_result_t vp_mavlink_mission_upload_publish_current(
    vp_mavlink_mission_upload_t *upload,
    uint16_t current_sequence)
{
    vp_mavlink_message_t message;
    uint8_t mission_state = 0U;
    if (upload == NULL || upload->mission == NULL || upload->identity == NULL ||
        upload->tx_queue == NULL || upload->get_crc_extra == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (upload->mission->committed_count == 0U) {
        return VP_RESULT_NOT_READY;
    }
    if (current_sequence > upload->mission->committed_count) {
        return VP_RESULT_DATA_INVALID;
    }
    if (upload->mission->state == VP_MISSION_STATE_READY) {
        mission_state = VP_MAV_MISSION_STATE_NOT_STARTED;
    } else if (upload->mission->state == VP_MISSION_STATE_ACTIVE) {
        mission_state = VP_MAV_MISSION_STATE_ACTIVE;
    } else if (upload->mission->state == VP_MISSION_STATE_COMPLETE) {
        mission_state = VP_MAV_MISSION_STATE_COMPLETE;
    }
    memset(&message, 0, sizeof(message));
    message.message_id = VP_MAVLINK_MSG_ID_MISSION_CURRENT;
    message.payload_length = upload->identity->wire_version == 1U ? 2U : 6U;
    vp_mission_write_u16(&message.payload[0], current_sequence);
    if (message.payload_length >= 6U) {
        vp_mission_write_u16(&message.payload[2], upload->mission->committed_count);
        message.payload[4] = mission_state;
        message.payload[5] = 0U; /* mission_mode unknown until flight-mode binding */
    }
    return vp_mission_enqueue_message(upload, &message,
                                      VP_MISSION_PROGRESS_PRIORITY);
}

vp_result_t vp_mavlink_mission_upload_publish_event(
    vp_mavlink_mission_upload_t *upload,
    const vp_mission_update_result_t *update_result)
{
    vp_mavlink_message_t message;
    uint16_t reached_sequence;
    if (upload == NULL || update_result == NULL || upload->mission == NULL ||
        upload->identity == NULL || upload->tx_queue == NULL ||
        upload->get_crc_extra == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (update_result->event != VP_MISSION_EVENT_WAYPOINT_REACHED &&
        update_result->event != VP_MISSION_EVENT_MISSION_COMPLETE) {
        return VP_RESULT_NOT_READY;
    }
    if (update_result->completed_count == 0U ||
        update_result->completed_count > upload->mission->committed_count) {
        return VP_RESULT_DATA_INVALID;
    }
    reached_sequence = (uint16_t)(update_result->completed_count - 1U);
    memset(&message, 0, sizeof(message));
    message.message_id = VP_MAVLINK_MSG_ID_MISSION_ITEM_REACHED;
    message.payload_length = 2U;
    vp_mission_write_u16(&message.payload[0], reached_sequence);
    return vp_mission_enqueue_message(upload, &message,
                                      VP_MISSION_PROGRESS_PRIORITY);
}
