#include "mavlink_command_protocol.h"

#include <string.h>

#define VP_COMMAND_MIN_PAYLOAD_LENGTH 32U
#define VP_COMMAND_ACK_V1_LENGTH 3U
#define VP_COMMAND_ACK_V2_LENGTH 10U
#define VP_COMMAND_ACK_PRIORITY 6U

static uint16_t vp_command_read_u16_le(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static uint32_t vp_command_read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static int32_t vp_command_read_i32_le(const uint8_t *data)
{
    const uint32_t bits = vp_command_read_u32_le(data);
    int32_t value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static uint8_t vp_command_payload_byte(const vp_mavlink_message_t *message,
                                       uint8_t offset)
{
    return offset < message->payload_length ? message->payload[offset] : 0U;
}

static void vp_command_write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void vp_command_write_u32_le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static bool vp_command_result_valid(vp_mavlink_command_result_t result)
{
    return result >= VP_MAV_RESULT_ACCEPTED &&
           result <= VP_MAV_RESULT_CANCELLED;
}

static vp_result_t vp_command_queue_ack(
    vp_mavlink_command_protocol_t *protocol,
    uint16_t command,
    vp_mavlink_command_result_t command_result,
    uint8_t progress_percent,
    uint8_t target_system,
    uint8_t target_component)
{
    vp_mavlink_message_t message;
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length = 0U;
    vp_result_t result;

    memset(&message, 0, sizeof(message));
    message.version = protocol->identity->wire_version;
    message.sequence = protocol->next_sequence++;
    message.system_id = protocol->identity->local_system_id;
    message.component_id = protocol->identity->local_component_id;
    message.message_id = VP_MAVLINK_MSG_ID_COMMAND_ACK;
    message.payload_length = message.version == 1U
        ? VP_COMMAND_ACK_V1_LENGTH : VP_COMMAND_ACK_V2_LENGTH;
    vp_command_write_u16_le(&message.payload[0], command);
    message.payload[2] = (uint8_t)command_result;
    if (message.version == 2U) {
        message.payload[3] = progress_percent;
        vp_command_write_u32_le(&message.payload[4], 0U);
        message.payload[8] = target_system;
        message.payload[9] = target_component;
    }
    result = vp_mavlink_encode(&message, protocol->get_crc_extra,
                               protocol->dialect_context, frame, sizeof(frame),
                               &frame_length);
    if (result != VP_RESULT_OK) {
        return result;
    }
    result = vp_mavlink_tx_queue_enqueue(protocol->tx_queue, frame,
                                         frame_length, VP_COMMAND_ACK_PRIORITY);
    if (result == VP_RESULT_OK) {
        protocol->acknowledgements_queued++;
    }
    return result;
}

vp_result_t vp_mavlink_command_protocol_report(
    vp_mavlink_command_protocol_t *protocol,
    uint16_t command,
    vp_mavlink_command_result_t result,
    uint8_t progress_percent,
    uint8_t target_system,
    uint8_t target_component)
{
    if (protocol == NULL || protocol->identity == NULL ||
        protocol->tx_queue == NULL || protocol->get_crc_extra == NULL ||
        !vp_command_result_valid(result) ||
        (progress_percent > 100U && progress_percent != UINT8_MAX) ||
        target_system != protocol->identity->gcs_system_id ||
        target_component != protocol->identity->gcs_component_id) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    return vp_command_queue_ack(protocol, command, result, progress_percent,
                                target_system, target_component);
}

vp_result_t vp_mavlink_command_protocol_initialize(
    vp_mavlink_command_protocol_t *protocol,
    vp_mavlink_tx_queue_t *tx_queue,
    const vp_mavlink_identity_t *identity,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    vp_mavlink_command_execute_fn execute,
    void *execute_context)
{
    if (protocol == NULL || tx_queue == NULL || get_crc_extra == NULL ||
        execute == NULL ||
        vp_mavlink_identity_validate(identity) != VP_RESULT_OK) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(protocol, 0, sizeof(*protocol));
    protocol->tx_queue = tx_queue;
    protocol->identity = identity;
    protocol->get_crc_extra = get_crc_extra;
    protocol->dialect_context = dialect_context;
    protocol->execute = execute;
    protocol->execute_context = execute_context;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_command_protocol_handle(
    vp_mavlink_command_protocol_t *protocol,
    const vp_mavlink_message_t *message)
{
    vp_mavlink_command_long_t command;
    vp_mavlink_command_result_t command_result;
    uint8_t target_system;
    uint8_t target_component;
    uint8_t parameter_index;
    if (protocol == NULL || message == NULL || protocol->tx_queue == NULL ||
        protocol->identity == NULL || protocol->get_crc_extra == NULL ||
        protocol->execute == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (message->message_id != VP_MAVLINK_MSG_ID_COMMAND_LONG &&
        message->message_id != VP_MAVLINK_MSG_ID_COMMAND_INT) {
        return VP_RESULT_UNSUPPORTED;
    }
    /* MAVLink 2 may omit zero-valued trailing fields. The target component is
     * the final required byte; later command fields default to zero. */
    if (message->payload_length < VP_COMMAND_MIN_PAYLOAD_LENGTH) {
        protocol->commands_rejected++;
        return VP_RESULT_DATA_INVALID;
    }
    target_system = message->payload[30];
    target_component = message->payload[31];
    if (target_system != protocol->identity->local_system_id ||
        (target_component != 0U && target_component !=
                                      protocol->identity->local_component_id)) {
        protocol->commands_rejected++;
        return VP_RESULT_DATA_INVALID;
    }

    memset(&command, 0, sizeof(command));
    command.integer_frame = message->message_id == VP_MAVLINK_MSG_ID_COMMAND_INT;
    command.command = vp_command_read_u16_le(&message->payload[28]);
    if (command.integer_frame) {
        command.x = vp_command_read_i32_le(&message->payload[16]);
        command.y = vp_command_read_i32_le(&message->payload[20]);
        {
            const uint32_t bits = vp_command_read_u32_le(&message->payload[24]);
            memcpy(&command.z, &bits, sizeof(bits));
        }
        command.frame = vp_command_payload_byte(message, 32U);
        command.current = vp_command_payload_byte(message, 33U);
        command.autocontinue = vp_command_payload_byte(message, 34U);
        for (parameter_index = 0U; parameter_index < 4U; parameter_index++) {
            const uint32_t bits = vp_command_read_u32_le(
                &message->payload[(uint16_t)parameter_index * 4U]);
            memcpy(&command.parameters[parameter_index], &bits, sizeof(bits));
        }
    } else {
        command.confirmation = vp_command_payload_byte(message, 32U);
        for (parameter_index = 0U; parameter_index < 7U; parameter_index++) {
            const uint32_t bits = vp_command_read_u32_le(
                &message->payload[(uint16_t)parameter_index * 4U]);
            memcpy(&command.parameters[parameter_index], &bits, sizeof(bits));
        }
    }

    protocol->commands_received++;
    command_result = protocol->execute(protocol->execute_context, &command);
    if (!vp_command_result_valid(command_result)) {
        command_result = VP_MAV_RESULT_FAILED;
        protocol->commands_rejected++;
    } else if (command_result != VP_MAV_RESULT_ACCEPTED &&
               command_result != VP_MAV_RESULT_IN_PROGRESS) {
        protocol->commands_rejected++;
    }
    return vp_command_queue_ack(protocol, command.command, command_result,
                                UINT8_MAX,
                                message->system_id, message->component_id);
}
