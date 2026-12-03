#include "mavlink_command_protocol.h"

#include <assert.h>
#include <string.h>

static vp_mavlink_command_long_t seen_command;
static vp_mavlink_command_result_t execute_result = VP_MAV_RESULT_ACCEPTED;

static vp_result_t crc_extra(void *context, uint32_t message_id,
                             uint8_t *out_extra)
{
    (void)context;
    (void)message_id;
    *out_extra = 0U;
    return VP_RESULT_OK;
}

static vp_mavlink_command_result_t execute_command(
    void *context,
    const vp_mavlink_command_long_t *command)
{
    (void)context;
    seen_command = *command;
    return execute_result;
}

static void put_u32_le(uint8_t *destination, uint32_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8);
    destination[2] = (uint8_t)(value >> 16);
    destination[3] = (uint8_t)(value >> 24);
}

static void put_float_le(uint8_t *destination, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    put_u32_le(destination, bits);
}

static void check_and_remove_ack(vp_mavlink_tx_queue_t *queue,
                                 uint16_t expected_command,
                                 uint8_t expected_result)
{
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length = 0U;
    uint8_t priority = 0U;

    assert(vp_mavlink_tx_queue_dequeue(queue, frame, sizeof(frame),
                                       &frame_length, &priority) ==
           VP_RESULT_OK);
    assert(frame_length >= 20U);
    assert(frame[0] == 0xFDU);
    assert(frame[1] == 10U);
    assert(frame[7] == VP_MAVLINK_MSG_ID_COMMAND_ACK);
    assert(frame[8] == 0U && frame[9] == 0U);
    assert((uint16_t)(frame[10] | ((uint16_t)frame[11] << 8)) ==
           expected_command);
    assert(frame[12] == expected_result);
    assert(frame[18] == 255U && frame[19] == 190U);
    assert(priority == 6U);
}

int main(void)
{
    const vp_mavlink_identity_t identity = {1U, 1U, 255U, 190U, 2U};
    vp_mavlink_tx_queue_t queue;
    vp_mavlink_command_protocol_t protocol;
    vp_mavlink_message_t message = {0};

    vp_mavlink_tx_queue_initialize(&queue);
    assert(vp_mavlink_command_protocol_initialize(
               &protocol, &queue, &identity, crc_extra, NULL,
               execute_command, NULL) == VP_RESULT_OK);

    message.version = 2U;
    message.message_id = VP_MAVLINK_MSG_ID_COMMAND_INT;
    message.payload_length = 35U;
    message.system_id = 255U;
    message.component_id = 190U;
    put_float_le(&message.payload[0], 1.5f);
    put_u32_le(&message.payload[16], 123456789U);
    put_u32_le(&message.payload[20], 987654321U);
    put_float_le(&message.payload[24], 42.0f);
    message.payload[28] = 0x34U;
    message.payload[29] = 0x12U;
    message.payload[30] = 1U;
    message.payload[31] = 1U;
    message.payload[32] = 6U;
    message.payload[33] = 1U;
    message.payload[34] = 1U;

    assert(vp_mavlink_command_protocol_handle(&protocol, &message) ==
           VP_RESULT_OK);
    assert(seen_command.integer_frame);
    assert(seen_command.command == 0x1234U);
    assert(seen_command.parameters[0] == 1.5f);
    assert(seen_command.frame == 6U);
    assert(seen_command.x == 123456789);
    assert(seen_command.y == 987654321);
    assert(seen_command.z == 42.0f);
    check_and_remove_ack(&queue, 0x1234U, VP_MAV_RESULT_ACCEPTED);

    /* MAVLink 2 may omit zero trailing COMMAND_INT fields. */
    message.payload_length = 32U;
    assert(vp_mavlink_command_protocol_handle(&protocol, &message) ==
           VP_RESULT_OK);
    assert(seen_command.integer_frame);
    assert(seen_command.frame == 0U);
    assert(seen_command.current == 0U);
    assert(seen_command.autocontinue == 0U);
    check_and_remove_ack(&queue, 0x1234U, VP_MAV_RESULT_ACCEPTED);

    message.payload_length = 31U;
    assert(vp_mavlink_command_protocol_handle(&protocol, &message) ==
           VP_RESULT_DATA_INVALID);
    assert(protocol.commands_rejected == 1U);
    assert(queue.count == 0U);

    /* Unsupported application commands must be explicitly ACKed and counted. */
    message.payload_length = 35U;
    execute_result = VP_MAV_RESULT_UNSUPPORTED;
    assert(vp_mavlink_command_protocol_handle(&protocol, &message) ==
           VP_RESULT_OK);
    assert(protocol.commands_rejected == 2U);
    assert(protocol.acknowledgements_queued == 3U);
    check_and_remove_ack(&queue, 0x1234U, VP_MAV_RESULT_UNSUPPORTED);
    assert(queue.count == 0U);
    return 0;
}
