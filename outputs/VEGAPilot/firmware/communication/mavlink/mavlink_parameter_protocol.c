#include "mavlink_parameter_protocol.h"

#include <math.h>
#include <string.h>

#define VP_PARAM_VALUE_PAYLOAD_LENGTH 25U
#define VP_PARAM_LIST_PRIORITY 3U

static uint16_t vp_read_u16_le(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static uint32_t vp_read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static void vp_write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void vp_write_u32_le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static bool vp_parameter_name_valid(const char *name)
{
    size_t length;
    size_t index;
    if (name == NULL) {
        return false;
    }
    length = strlen(name);
    if (length == 0U || length > 16U) {
        return false;
    }
    for (index = 0U; index < length; index++) {
        const unsigned char byte = (unsigned char)name[index];
        if (byte < 0x20U || byte > 0x7EU) {
            return false;
        }
    }
    return true;
}

static uint8_t vp_mav_parameter_type(vp_parameter_type_t type)
{
    switch (type) {
    case VP_PARAMETER_TYPE_FLOAT32: return 9U; /* MAV_PARAM_TYPE_REAL32 */
    case VP_PARAMETER_TYPE_INT32: return 6U;   /* MAV_PARAM_TYPE_INT32 */
    case VP_PARAMETER_TYPE_UINT32: return 7U;  /* MAV_PARAM_TYPE_UINT32 */
    case VP_PARAMETER_TYPE_BOOL: return 1U;    /* MAV_PARAM_TYPE_UINT8 */
    default: return 0U;
    }
}

static vp_result_t vp_parameter_value_bits(
    const vp_parameter_typed_value_t *value,
    uint32_t *out_bits)
{
    if (value == NULL || out_bits == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    switch (value->type) {
    case VP_PARAMETER_TYPE_FLOAT32:
        if (!isfinite(value->value.float32)) {
            return VP_RESULT_DATA_INVALID;
        }
        memcpy(out_bits, &value->value.float32, sizeof(*out_bits));
        return VP_RESULT_OK;
    case VP_PARAMETER_TYPE_INT32:
        memcpy(out_bits, &value->value.int32, sizeof(*out_bits));
        return VP_RESULT_OK;
    case VP_PARAMETER_TYPE_UINT32:
        *out_bits = value->value.uint32;
        return VP_RESULT_OK;
    case VP_PARAMETER_TYPE_BOOL:
        *out_bits = value->value.boolean ? 1U : 0U;
        return VP_RESULT_OK;
    default:
        return VP_RESULT_UNSUPPORTED;
    }
}

static vp_result_t vp_parameter_find_index_by_name(
    const vp_parameters_t *parameters,
    const uint8_t param_id[16],
    uint16_t *out_index)
{
    uint16_t index;
    if (parameters == NULL || param_id == NULL || out_index == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    for (index = 0U; index < parameters->count; index++) {
        const char *name = parameters->definitions[index].name;
        size_t length;
        if (!vp_parameter_name_valid(name)) {
            continue;
        }
        length = strlen(name);
        if (memcmp(param_id, name, length) == 0 &&
            (length == 16U || param_id[length] == 0U)) {
            size_t tail;
            for (tail = length; tail < 16U; tail++) {
                if (param_id[tail] != 0U) {
                    break;
                }
            }
            if (tail != 16U) {
                continue;
            }
            *out_index = index;
            return VP_RESULT_OK;
        }
    }
    return VP_RESULT_UNSUPPORTED;
}

static vp_result_t vp_parameter_queue_value(
    vp_mavlink_parameter_protocol_t *protocol,
    uint16_t index)
{
    const vp_parameter_definition_t *definition;
    vp_parameter_typed_value_t value;
    vp_mavlink_message_t message;
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length = 0U;
    uint32_t value_bits;
    size_t name_length;
    vp_result_t result;

    if (index >= protocol->parameters->count ||
        protocol->parameters->count > UINT16_MAX) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_parameters_get(protocol->parameters,
                               protocol->parameters->definitions[index].id,
                               &value);
    if (result != VP_RESULT_OK) {
        return result;
    }
    definition = &protocol->parameters->definitions[index];
    if (!vp_parameter_name_valid(definition->name) ||
        vp_mav_parameter_type(value.type) == 0U) {
        return VP_RESULT_UNSUPPORTED;
    }
    result = vp_parameter_value_bits(&value, &value_bits);
    if (result != VP_RESULT_OK) {
        return result;
    }

    memset(&message, 0, sizeof(message));
    message.version = protocol->identity->wire_version;
    message.sequence = protocol->next_sequence++;
    message.system_id = protocol->identity->local_system_id;
    message.component_id = protocol->identity->local_component_id;
    message.message_id = VP_MAVLINK_MSG_ID_PARAM_VALUE;
    message.payload_length = VP_PARAM_VALUE_PAYLOAD_LENGTH;
    vp_write_u32_le(&message.payload[0], value_bits);
    vp_write_u16_le(&message.payload[4], protocol->parameters->count);
    vp_write_u16_le(&message.payload[6], index);
    name_length = strlen(definition->name);
    memcpy(&message.payload[8], definition->name, name_length);
    message.payload[24] = vp_mav_parameter_type(value.type);

    result = vp_mavlink_encode(&message, protocol->get_crc_extra,
                               protocol->dialect_context, frame, sizeof(frame),
                               &frame_length);
    if (result != VP_RESULT_OK) {
        return result;
    }
    result = vp_mavlink_tx_queue_enqueue(protocol->tx_queue, frame,
                                         frame_length, VP_PARAM_LIST_PRIORITY);
    if (result == VP_RESULT_OK) {
        protocol->queued_values++;
    }
    return result;
}

static bool vp_parameter_target_matches(
    const vp_mavlink_parameter_protocol_t *protocol,
    const vp_mavlink_message_t *message,
    uint8_t system_offset,
    uint8_t component_offset)
{
    const uint8_t target_system = message->payload[system_offset];
    const uint8_t target_component = message->payload[component_offset];
    return (target_system == 0U ||
            target_system == protocol->identity->local_system_id) &&
           (target_component == 0U ||
            target_component == protocol->identity->local_component_id);
}

vp_result_t vp_mavlink_parameter_protocol_initialize(
    vp_mavlink_parameter_protocol_t *protocol,
    vp_parameters_t *parameters,
    vp_mavlink_tx_queue_t *tx_queue,
    const vp_mavlink_identity_t *identity,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    vp_mavlink_parameter_armed_fn is_armed,
    void *armed_context,
    vp_mavlink_parameter_write_policy_fn authorize_write,
    void *write_policy_context)
{
    uint16_t index;
    if (protocol == NULL || parameters == NULL || !parameters->initialized ||
        tx_queue == NULL || get_crc_extra == NULL || is_armed == NULL ||
        authorize_write == NULL ||
        vp_mavlink_identity_validate(identity) != VP_RESULT_OK ||
        parameters->count > UINT16_MAX) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    for (index = 0U; index < parameters->count; index++) {
        if (!vp_parameter_name_valid(parameters->definitions[index].name)) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
    }
    memset(protocol, 0, sizeof(*protocol));
    protocol->parameters = parameters;
    protocol->tx_queue = tx_queue;
    protocol->identity = identity;
    protocol->get_crc_extra = get_crc_extra;
    protocol->dialect_context = dialect_context;
    protocol->is_armed = is_armed;
    protocol->armed_context = armed_context;
    protocol->authorize_write = authorize_write;
    protocol->write_policy_context = write_policy_context;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_parameter_protocol_handle(
    vp_mavlink_parameter_protocol_t *protocol,
    const vp_mavlink_message_t *message)
{
    vp_result_t result;
    uint16_t index;
    if (protocol == NULL || message == NULL || protocol->parameters == NULL ||
        protocol->tx_queue == NULL || protocol->identity == NULL ||
        protocol->get_crc_extra == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (message->message_id == VP_MAVLINK_MSG_ID_PARAM_REQUEST_LIST) {
        if (message->payload_length < 2U ||
            !vp_parameter_target_matches(protocol, message, 0U, 1U)) {
            protocol->rejected_requests++;
            return VP_RESULT_DATA_INVALID;
        }
        protocol->list_cursor = 0U;
        protocol->list_active = protocol->parameters->count > 0U;
        protocol->requests_handled++;
        return VP_RESULT_OK;
    }
    if (message->message_id == VP_MAVLINK_MSG_ID_PARAM_REQUEST_READ) {
        int16_t requested_index;
        if (message->payload_length < 20U ||
            !vp_parameter_target_matches(protocol, message, 2U, 3U)) {
            protocol->rejected_requests++;
            return VP_RESULT_DATA_INVALID;
        }
        requested_index = (int16_t)vp_read_u16_le(message->payload);
        if (requested_index >= 0) {
            if ((uint16_t)requested_index >= protocol->parameters->count) {
                protocol->rejected_requests++;
                return VP_RESULT_UNSUPPORTED;
            }
            index = (uint16_t)requested_index;
        } else {
            if (requested_index != -1) {
                protocol->rejected_requests++;
                return VP_RESULT_DATA_INVALID;
            }
            result = vp_parameter_find_index_by_name(protocol->parameters,
                                                     &message->payload[4], &index);
            if (result != VP_RESULT_OK) {
                protocol->rejected_requests++;
                return result;
            }
        }
        protocol->requests_handled++;
        return vp_parameter_queue_value(protocol, index);
    }
    if (message->message_id == VP_MAVLINK_MSG_ID_PARAM_SET) {
        vp_parameter_typed_value_t value;
        uint32_t bits;
        uint8_t mav_type;
        if (message->payload_length < 23U ||
            !vp_parameter_target_matches(protocol, message, 4U, 5U)) {
            protocol->rejected_requests++;
            return VP_RESULT_DATA_INVALID;
        }
        result = vp_parameter_find_index_by_name(protocol->parameters,
                                                 &message->payload[6], &index);
        if (result != VP_RESULT_OK) {
            protocol->rejected_requests++;
            return result;
        }
        result = vp_parameters_get(protocol->parameters,
                                   protocol->parameters->definitions[index].id,
                                   &value);
        if (result != VP_RESULT_OK) {
            return result;
        }
        mav_type = message->payload[22];
        bits = vp_read_u32_le(message->payload);
        if (mav_type != vp_mav_parameter_type(value.type)) {
            result = VP_RESULT_DATA_INVALID;
        } else if (value.type == VP_PARAMETER_TYPE_FLOAT32) {
            memcpy(&value.value.float32, &bits, sizeof(bits));
            if (!isfinite(value.value.float32)) {
                result = VP_RESULT_DATA_INVALID;
            } else {
                result = VP_RESULT_OK;
            }
        } else if (value.type == VP_PARAMETER_TYPE_INT32) {
            memcpy(&value.value.int32, &bits, sizeof(bits));
            result = VP_RESULT_OK;
        } else if (value.type == VP_PARAMETER_TYPE_UINT32) {
            value.value.uint32 = bits;
            result = VP_RESULT_OK;
        } else {
            if (bits > 1U) {
                result = VP_RESULT_DATA_INVALID;
            } else {
                value.value.boolean = bits != 0U;
                result = VP_RESULT_OK;
            }
        }
        if (result == VP_RESULT_OK) {
            const bool vehicle_armed = protocol->is_armed(
                protocol->armed_context);
            result = protocol->authorize_write(protocol->write_policy_context,
                &protocol->parameters->definitions[index], &value,
                vehicle_armed);
            if (result == VP_RESULT_OK) {
                result = vp_parameters_set(protocol->parameters,
                    protocol->parameters->definitions[index].id, &value,
                    vehicle_armed);
            }
        }
        if (result != VP_RESULT_OK) {
            protocol->set_failures++;
        }
        protocol->requests_handled++;
        /* PARAM_VALUE acknowledges a set with the current accepted value. */
        return vp_parameter_queue_value(protocol, index);
    }
    return VP_RESULT_UNSUPPORTED;
}

vp_result_t vp_mavlink_parameter_protocol_poll(
    vp_mavlink_parameter_protocol_t *protocol)
{
    vp_result_t result;
    if (protocol == NULL || protocol->parameters == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!protocol->list_active) {
        return VP_RESULT_NOT_READY;
    }
    result = vp_parameter_queue_value(protocol, protocol->list_cursor);
    if (result == VP_RESULT_OK) {
        protocol->list_cursor++;
        if (protocol->list_cursor >= protocol->parameters->count) {
            protocol->list_active = false;
        }
    }
    return result;
}
