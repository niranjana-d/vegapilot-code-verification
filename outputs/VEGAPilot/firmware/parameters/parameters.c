#include "parameters.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VP_PARAMETER_STORAGE_HEADER_SIZE 10U
#define VP_PARAMETER_STORAGE_CRC_SIZE 4U
#define VP_PARAMETER_STORAGE_MAGIC_0 ((uint8_t)'V')
#define VP_PARAMETER_STORAGE_MAGIC_1 ((uint8_t)'P')
#define VP_PARAMETER_STORAGE_MAGIC_2 ((uint8_t)'A')
#define VP_PARAMETER_STORAGE_MAGIC_3 ((uint8_t)'R')

static uint32_t vp_parameters_crc32(const uint8_t *data, uint16_t length)
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint16_t index;

    for (index = 0U; index < length; index++) {
        uint8_t bit;
        crc ^= data[index];
        for (bit = 0U; bit < 8U; bit++) {
            crc = (crc & 1U) != 0U ? (crc >> 1) ^ 0xEDB88320UL : crc >> 1;
        }
    }
    return ~crc;
}

static uint16_t vp_parameters_read_u16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static void vp_parameters_write_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)(value >> 8);
}

static uint32_t vp_parameters_read_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static void vp_parameters_write_u32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8) & 0xFFU);
    data[2] = (uint8_t)((value >> 16) & 0xFFU);
    data[3] = (uint8_t)(value >> 24);
}

static uint8_t vp_parameter_value_length(vp_parameter_type_t type)
{
    return type == VP_PARAMETER_TYPE_BOOL ? 1U : 4U;
}

static bool vp_parameter_value_valid(const vp_parameter_definition_t *definition,
                                     const vp_parameter_value_t *value)
{
    bool in_bounds = true;

    if (definition == NULL || value == NULL) {
        return false;
    }
    switch (definition->type) {
    case VP_PARAMETER_TYPE_FLOAT32:
        if (!isfinite(value->float32)) {
            return false;
        }
        if (definition->bounds_enabled) {
            in_bounds = isfinite(definition->minimum.float32) &&
                isfinite(definition->maximum.float32) &&
                definition->minimum.float32 <= value->float32 &&
                value->float32 <= definition->maximum.float32;
        }
        break;
    case VP_PARAMETER_TYPE_INT32:
        if (definition->bounds_enabled) {
            in_bounds = definition->minimum.int32 <= value->int32 &&
                value->int32 <= definition->maximum.int32;
        }
        break;
    case VP_PARAMETER_TYPE_UINT32:
        if (definition->bounds_enabled) {
            in_bounds = definition->minimum.uint32 <= value->uint32 &&
                value->uint32 <= definition->maximum.uint32;
        }
        break;
    case VP_PARAMETER_TYPE_BOOL:
        break;
    default:
        return false;
    }
    if (!in_bounds) {
        return false;
    }
    return definition->validate == NULL ||
           definition->validate(value, definition->validate_context) == VP_RESULT_OK;
}

static bool vp_parameter_value_equal(vp_parameter_type_t type,
                                     const vp_parameter_value_t *left,
                                     const vp_parameter_value_t *right)
{
    switch (type) {
    case VP_PARAMETER_TYPE_FLOAT32: return left->float32 == right->float32;
    case VP_PARAMETER_TYPE_INT32: return left->int32 == right->int32;
    case VP_PARAMETER_TYPE_UINT32: return left->uint32 == right->uint32;
    case VP_PARAMETER_TYPE_BOOL: return left->boolean == right->boolean;
    default: return false;
    }
}

static int vp_parameters_find_index(const vp_parameters_t *parameters, uint16_t id)
{
    uint16_t index;
    for (index = 0U; index < parameters->count; index++) {
        if (parameters->definitions[index].id == id) {
            return (int)index;
        }
    }
    return -1;
}

static uint16_t vp_parameters_persistent_count(const vp_parameters_t *parameters)
{
    uint16_t count = 0U;
    uint16_t index;
    for (index = 0U; index < parameters->count; index++) {
        if (parameters->definitions[index].persistent) {
            count++;
        }
    }
    return count;
}

static void vp_parameters_value_to_bytes(vp_parameter_type_t type,
                                         const vp_parameter_value_t *value,
                                         uint8_t *out)
{
    uint32_t bits;
    switch (type) {
    case VP_PARAMETER_TYPE_FLOAT32:
        memcpy(&bits, &value->float32, sizeof(bits));
        vp_parameters_write_u32(out, bits);
        break;
    case VP_PARAMETER_TYPE_INT32:
        memcpy(&bits, &value->int32, sizeof(bits));
        vp_parameters_write_u32(out, bits);
        break;
    case VP_PARAMETER_TYPE_UINT32:
        vp_parameters_write_u32(out, value->uint32);
        break;
    case VP_PARAMETER_TYPE_BOOL:
        out[0] = value->boolean ? 1U : 0U;
        break;
    default:
        break;
    }
}

static bool vp_parameters_value_from_bytes(vp_parameter_type_t type,
                                           const uint8_t *data,
                                           uint8_t length,
                                           vp_parameter_value_t *out)
{
    uint32_t bits;
    if (length != vp_parameter_value_length(type)) {
        return false;
    }
    switch (type) {
    case VP_PARAMETER_TYPE_FLOAT32:
        bits = vp_parameters_read_u32(data);
        memcpy(&out->float32, &bits, sizeof(bits));
        return true;
    case VP_PARAMETER_TYPE_INT32:
        bits = vp_parameters_read_u32(data);
        memcpy(&out->int32, &bits, sizeof(bits));
        return true;
    case VP_PARAMETER_TYPE_UINT32:
        out->uint32 = vp_parameters_read_u32(data);
        return true;
    case VP_PARAMETER_TYPE_BOOL:
        if (data[0] > 1U) {
            return false;
        }
        out->boolean = data[0] != 0U;
        return true;
    default:
        return false;
    }
}

vp_result_t vp_parameters_initialize(
    vp_parameters_t *parameters,
    const vp_parameter_definition_t *definitions,
    uint16_t count,
    const vp_parameters_config_t *config,
    const vp_parameter_storage_t *storage)
{
    uint16_t index;

    if (parameters == NULL || definitions == NULL || config == NULL || count == 0U ||
        count > VP_PARAMETERS_MAX_COUNT || config->schema_version == 0U ||
        config->minimum_persist_interval_us == 0U ||
        (storage != NULL && ((storage->read == NULL) != (storage->write == NULL)))) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (sizeof(float) != sizeof(uint32_t) || FLT_RADIX != 2 ||
        FLT_MANT_DIG != 24 || FLT_MAX_EXP != 128) {
        return VP_RESULT_UNSUPPORTED;
    }
    memset(parameters, 0, sizeof(*parameters));
    parameters->definitions = definitions;
    parameters->count = count;
    parameters->config = *config;
    if (storage != NULL) {
        parameters->storage = *storage;
    }

    for (index = 0U; index < count; index++) {
        const vp_parameter_definition_t *definition = &definitions[index];
        uint16_t other;
        if (definition->id == 0U || definition->name == NULL ||
            definition->name[0] == '\0' ||
            (definition->runtime_policy != VP_PARAMETER_RUNTIME_SAFE_WHILE_ARMED &&
             definition->runtime_policy != VP_PARAMETER_RUNTIME_DISARMED_ONLY &&
             definition->runtime_policy != VP_PARAMETER_RUNTIME_READ_ONLY) ||
            (definition->safety_critical &&
             definition->runtime_policy == VP_PARAMETER_RUNTIME_SAFE_WHILE_ARMED) ||
            !vp_parameter_value_valid(definition, &definition->default_value)) {
            return VP_RESULT_DATA_INVALID;
        }
        if (definition->bounds_enabled && definition->type == VP_PARAMETER_TYPE_FLOAT32 &&
            definition->minimum.float32 > definition->maximum.float32) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
        if (definition->bounds_enabled && definition->type == VP_PARAMETER_TYPE_INT32 &&
            definition->minimum.int32 > definition->maximum.int32) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
        if (definition->bounds_enabled && definition->type == VP_PARAMETER_TYPE_UINT32 &&
            definition->minimum.uint32 > definition->maximum.uint32) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
        for (other = 0U; other < index; other++) {
            if (definitions[other].id == definition->id ||
                strcmp(definitions[other].name, definition->name) == 0) {
                return VP_RESULT_INVALID_ARGUMENT;
            }
        }
        parameters->values[index] = definition->default_value;
    }
    if (vp_parameters_persistent_count(parameters) > 0U &&
        (parameters->storage.read == NULL || parameters->storage.write == NULL)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    parameters->initialized = true;
    return VP_RESULT_OK;
}

vp_result_t vp_parameters_load(vp_parameters_t *parameters)
{
    uint8_t buffer[VP_PARAMETERS_MAX_STORAGE_SIZE];
    vp_parameter_value_t candidate[VP_PARAMETERS_MAX_COUNT];
    bool seen[VP_PARAMETERS_MAX_COUNT] = {false};
    uint16_t length = 0U;
    uint16_t stored_count;
    uint16_t offset;
    uint16_t end;
    uint16_t index;
    uint16_t loaded_count = 0U;
    uint16_t expected_count;
    uint32_t stored_crc;
    vp_result_t result;

    if (parameters == NULL || !parameters->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (parameters->load_attempted || parameters->storage_dirty) {
        return VP_RESULT_NOT_READY;
    }
    parameters->load_attempted = true;
    for (index = 0U; index < parameters->count; index++) {
        candidate[index] = parameters->definitions[index].default_value;
    }
    if (parameters->storage.read == NULL) {
        return vp_parameters_persistent_count(parameters) == 0U
            ? VP_RESULT_OK : VP_RESULT_UNSUPPORTED;
    }
    result = parameters->storage.read(parameters->storage.context, buffer,
                                      sizeof(buffer), &length);
    if (result == VP_RESULT_NOT_READY) {
        return VP_RESULT_OK; /* Empty storage: defaults are the initial values. */
    }
    if (result != VP_RESULT_OK) {
        parameters->storage_fault = true;
        parameters->storage_dirty = parameters->storage.write != NULL;
        return result;
    }
    if (length < VP_PARAMETER_STORAGE_HEADER_SIZE + VP_PARAMETER_STORAGE_CRC_SIZE ||
        length > sizeof(buffer) || buffer[0] != VP_PARAMETER_STORAGE_MAGIC_0 ||
        buffer[1] != VP_PARAMETER_STORAGE_MAGIC_1 ||
        buffer[2] != VP_PARAMETER_STORAGE_MAGIC_2 ||
        buffer[3] != VP_PARAMETER_STORAGE_MAGIC_3 ||
        vp_parameters_read_u16(&buffer[4]) != VP_PARAMETERS_STORAGE_FORMAT_VERSION ||
        vp_parameters_read_u16(&buffer[6]) != parameters->config.schema_version) {
        parameters->storage_fault = true;
        parameters->storage_dirty = parameters->storage.write != NULL;
        return VP_RESULT_DATA_INVALID;
    }

    stored_count = vp_parameters_read_u16(&buffer[8]);
    expected_count = vp_parameters_persistent_count(parameters);
    stored_crc = vp_parameters_read_u32(&buffer[length - VP_PARAMETER_STORAGE_CRC_SIZE]);
    if (stored_count != expected_count ||
        stored_crc != vp_parameters_crc32(buffer,
            (uint16_t)(length - VP_PARAMETER_STORAGE_CRC_SIZE))) {
        parameters->storage_fault = true;
        parameters->storage_dirty = parameters->storage.write != NULL;
        return VP_RESULT_DATA_INVALID;
    }

    offset = VP_PARAMETER_STORAGE_HEADER_SIZE;
    end = (uint16_t)(length - VP_PARAMETER_STORAGE_CRC_SIZE);
    while (offset < end) {
        uint16_t id;
        uint8_t type;
        uint8_t value_length;
        int parameter_index;
        vp_parameter_value_t value = {0};
        if ((uint16_t)(end - offset) < 4U) {
            parameters->storage_fault = true;
            parameters->storage_dirty = parameters->storage.write != NULL;
            return VP_RESULT_DATA_INVALID;
        }
        id = vp_parameters_read_u16(&buffer[offset]);
        type = buffer[offset + 2U];
        value_length = buffer[offset + 3U];
        offset = (uint16_t)(offset + 4U);
        if (value_length > end - offset) {
            parameters->storage_fault = true;
            parameters->storage_dirty = parameters->storage.write != NULL;
            return VP_RESULT_DATA_INVALID;
        }
        parameter_index = vp_parameters_find_index(parameters, id);
        if (parameter_index < 0 || seen[parameter_index] ||
            !parameters->definitions[parameter_index].persistent ||
            type != (uint8_t)parameters->definitions[parameter_index].type ||
            !vp_parameters_value_from_bytes((vp_parameter_type_t)type,
                &buffer[offset], value_length, &value) ||
            !vp_parameter_value_valid(&parameters->definitions[parameter_index], &value)) {
            parameters->storage_fault = true;
            parameters->storage_dirty = parameters->storage.write != NULL;
            return VP_RESULT_DATA_INVALID;
        }
        candidate[parameter_index] = value;
        seen[parameter_index] = true;
        loaded_count++;
        offset = (uint16_t)(offset + value_length);
    }
    if (offset != end || loaded_count != expected_count) {
        parameters->storage_fault = true;
        parameters->storage_dirty = parameters->storage.write != NULL;
        return VP_RESULT_DATA_INVALID;
    }
    for (index = 0U; index < parameters->count; index++) {
        if (parameters->definitions[index].persistent && !seen[index]) {
            parameters->storage_fault = true;
            parameters->storage_dirty = parameters->storage.write != NULL;
            return VP_RESULT_DATA_INVALID;
        }
    }
    memcpy(parameters->values, candidate,
           (size_t)parameters->count * sizeof(parameters->values[0]));
    parameters->loaded_from_storage = true;
    return VP_RESULT_OK;
}

vp_result_t vp_parameters_get(const vp_parameters_t *parameters,
                              uint16_t id,
                              vp_parameter_typed_value_t *out_value)
{
    int index;
    if (parameters == NULL || out_value == NULL || !parameters->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    index = vp_parameters_find_index(parameters, id);
    if (index < 0) {
        return VP_RESULT_UNSUPPORTED;
    }
    out_value->type = parameters->definitions[index].type;
    out_value->value = parameters->values[index];
    return VP_RESULT_OK;
}

vp_result_t vp_parameters_get_definition(const vp_parameters_t *parameters,
                                         uint16_t id,
                                         const vp_parameter_definition_t **out_definition)
{
    int index;
    if (parameters == NULL || out_definition == NULL || !parameters->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    index = vp_parameters_find_index(parameters, id);
    if (index < 0) {
        return VP_RESULT_UNSUPPORTED;
    }
    *out_definition = &parameters->definitions[index];
    return VP_RESULT_OK;
}

vp_result_t vp_parameters_set(vp_parameters_t *parameters,
                              uint16_t id,
                              const vp_parameter_typed_value_t *value,
                              bool vehicle_armed)
{
    int index;
    const vp_parameter_definition_t *definition;

    if (parameters == NULL || value == NULL || !parameters->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    index = vp_parameters_find_index(parameters, id);
    if (index < 0) {
        return VP_RESULT_UNSUPPORTED;
    }
    definition = &parameters->definitions[index];
    if (value->type != definition->type) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (definition->runtime_policy == VP_PARAMETER_RUNTIME_READ_ONLY ||
        (vehicle_armed && definition->runtime_policy ==
                              VP_PARAMETER_RUNTIME_DISARMED_ONLY)) {
        return VP_RESULT_NOT_READY;
    }
    if (!vp_parameter_value_valid(definition, &value->value)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!vp_parameter_value_equal(definition->type, &parameters->values[index],
                                  &value->value)) {
        parameters->values[index] = value->value;
        if (definition->persistent) {
            parameters->storage_dirty = true;
        }
    }
    return VP_RESULT_OK;
}

static uint16_t vp_parameters_encode_snapshot(const vp_parameters_t *parameters,
                                              uint8_t *buffer)
{
    uint16_t offset = VP_PARAMETER_STORAGE_HEADER_SIZE;
    uint16_t index;
    uint16_t count = 0U;

    buffer[0] = VP_PARAMETER_STORAGE_MAGIC_0;
    buffer[1] = VP_PARAMETER_STORAGE_MAGIC_1;
    buffer[2] = VP_PARAMETER_STORAGE_MAGIC_2;
    buffer[3] = VP_PARAMETER_STORAGE_MAGIC_3;
    vp_parameters_write_u16(&buffer[4], VP_PARAMETERS_STORAGE_FORMAT_VERSION);
    vp_parameters_write_u16(&buffer[6], parameters->config.schema_version);
    for (index = 0U; index < parameters->count; index++) {
        const vp_parameter_definition_t *definition = &parameters->definitions[index];
        uint8_t value_length;
        if (!definition->persistent) {
            continue;
        }
        value_length = vp_parameter_value_length(definition->type);
        vp_parameters_write_u16(&buffer[offset], definition->id);
        buffer[offset + 2U] = (uint8_t)definition->type;
        buffer[offset + 3U] = value_length;
        vp_parameters_value_to_bytes(definition->type, &parameters->values[index],
                                     &buffer[offset + 4U]);
        offset = (uint16_t)(offset + 4U + value_length);
        count++;
    }
    vp_parameters_write_u16(&buffer[8], count);
    vp_parameters_write_u32(&buffer[offset], vp_parameters_crc32(buffer, offset));
    return (uint16_t)(offset + VP_PARAMETER_STORAGE_CRC_SIZE);
}

vp_result_t vp_parameters_flush(vp_parameters_t *parameters,
                                bool vehicle_disarmed,
                                uint64_t now_us)
{
    uint8_t buffer[VP_PARAMETERS_MAX_STORAGE_SIZE];
    uint16_t length;
    vp_result_t result;

    if (parameters == NULL || !parameters->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!vehicle_disarmed) {
        return VP_RESULT_NOT_READY;
    }
    if (!parameters->storage_dirty) {
        return VP_RESULT_OK;
    }
    if (parameters->storage.write == NULL) {
        return VP_RESULT_UNSUPPORTED;
    }
    if (parameters->persist_time_valid) {
        if (now_us < parameters->last_persist_us) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
        if (now_us - parameters->last_persist_us <
            parameters->config.minimum_persist_interval_us) {
            return VP_RESULT_NOT_READY;
        }
    }

    length = vp_parameters_encode_snapshot(parameters, buffer);
    result = parameters->storage.write(parameters->storage.context, buffer, length);
    if (result != VP_RESULT_OK) {
        parameters->storage_fault = true;
        return result;
    }
    parameters->storage_dirty = false;
    parameters->storage_fault = false;
    parameters->persist_time_valid = true;
    parameters->last_persist_us = now_us;
    return VP_RESULT_OK;
}

vp_result_t vp_parameters_get_status(const vp_parameters_t *parameters,
                                     vp_parameters_status_t *out_status)
{
    uint16_t index;
    bool values_valid = true;
    if (parameters == NULL || out_status == NULL || !parameters->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_status, 0, sizeof(*out_status));
    out_status->storage_fault = parameters->storage_fault;
    out_status->storage_dirty = parameters->storage_dirty;
    out_status->loaded_from_storage = parameters->loaded_from_storage;
    out_status->load_attempted = parameters->load_attempted;
    out_status->parameter_count = parameters->count;
    out_status->persistent_count = vp_parameters_persistent_count(parameters);
    for (index = 0U; index < parameters->count; index++) {
        if (!vp_parameter_value_valid(&parameters->definitions[index],
                                      &parameters->values[index])) {
            values_valid = false;
            if (parameters->definitions[index].safety_critical) {
                out_status->safety_critical_invalid = true;
            }
        }
    }
    out_status->parameters_valid = values_valid && !parameters->storage_fault &&
                                   parameters->load_attempted;
    return VP_RESULT_OK;
}
