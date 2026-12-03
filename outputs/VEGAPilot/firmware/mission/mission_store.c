#include "mission_store.h"

#include <float.h>
#include <string.h>

static bool mission_codec_supported(void)
{
    return sizeof(float) == 4U && sizeof(double) == 8U &&
           FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128 &&
           FLT_MIN_EXP == -125 && DBL_MANT_DIG == 53 &&
           DBL_MAX_EXP == 1024 && DBL_MIN_EXP == -1021;
}

static uint32_t mission_crc32(const uint8_t *bytes, uint16_t length)
{
    uint32_t crc = 0xFFFFFFFFU;
    uint16_t index;
    uint8_t bit;
    for (index = 0U; index < length; index++) {
        crc ^= bytes[index];
        for (bit = 0U; bit < 8U; bit++) {
            crc = (crc & 1U) != 0U
                ? (crc >> 1U) ^ 0xEDB88320U : crc >> 1U;
        }
    }
    return crc ^ 0xFFFFFFFFU;
}

static void put_u16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8U);
}

static void put_u32(uint8_t *out, uint32_t value)
{
    uint8_t index;
    for (index = 0U; index < 4U; index++)
        out[index] = (uint8_t)(value >> (8U * index));
}

static void put_u64(uint8_t *out, uint64_t value)
{
    uint8_t index;
    for (index = 0U; index < 8U; index++)
        out[index] = (uint8_t)(value >> (8U * index));
}

static uint16_t get_u16(const uint8_t *in)
{
    return (uint16_t)((uint16_t)in[0] | ((uint16_t)in[1] << 8U));
}

static uint32_t get_u32(const uint8_t *in)
{
    uint32_t value = 0U;
    uint8_t index;
    for (index = 0U; index < 4U; index++)
        value |= (uint32_t)in[index] << (8U * index);
    return value;
}

static uint64_t get_u64(const uint8_t *in)
{
    uint64_t value = 0U;
    uint8_t index;
    for (index = 0U; index < 8U; index++)
        value |= (uint64_t)in[index] << (8U * index);
    return value;
}

static void put_float(uint8_t *out, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    put_u32(out, bits);
}

static float get_float(const uint8_t *in)
{
    uint32_t bits = get_u32(in);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void put_double(uint8_t *out, double value)
{
    uint64_t bits;
    memcpy(&bits, &value, sizeof(bits));
    put_u64(out, bits);
}

static double get_double(const uint8_t *in)
{
    uint64_t bits = get_u64(in);
    double value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void encode_waypoint(const vp_mission_waypoint_t *waypoint,
                            uint8_t *out)
{
    put_double(out, waypoint->position.latitude_deg);
    put_double(out + 8U, waypoint->position.longitude_deg);
    put_float(out + 16U, waypoint->position.altitude_m);
    out[20] = (uint8_t)waypoint->position.altitude_reference;
    put_float(out + 21U, waypoint->acceptance_radius_m);
    put_float(out + 25U, waypoint->vertical_acceptance_radius_m);
    put_float(out + 29U, waypoint->maximum_speed_m_s);
    put_u64(out + 33U, waypoint->timeout_us);
}

static void decode_waypoint(const uint8_t *in,
                            vp_mission_waypoint_t *waypoint)
{
    waypoint->position.latitude_deg = get_double(in);
    waypoint->position.longitude_deg = get_double(in + 8U);
    waypoint->position.altitude_m = get_float(in + 16U);
    waypoint->position.altitude_reference =
        (vp_altitude_reference_t)in[20];
    waypoint->acceptance_radius_m = get_float(in + 21U);
    waypoint->vertical_acceptance_radius_m = get_float(in + 25U);
    waypoint->maximum_speed_m_s = get_float(in + 29U);
    waypoint->timeout_us = get_u64(in + 33U);
}

vp_result_t vp_mission_store_encode(
    const vp_mission_t *mission, uint8_t *out_record,
    uint16_t out_capacity, uint16_t *out_length)
{
    uint8_t index;
    uint16_t length;
    uint32_t crc;
    if (mission == NULL || out_record == NULL || out_length == NULL ||
        mission->committed_count > mission->config.maximum_waypoints ||
        mission->committed_count > VP_MISSION_MAX_WAYPOINTS)
        return VP_RESULT_INVALID_ARGUMENT;
    if (!mission_codec_supported()) return VP_RESULT_UNSUPPORTED;
    length = (uint16_t)(VP_MISSION_STORE_HEADER_SIZE +
        mission->committed_count * VP_MISSION_STORE_WAYPOINT_SIZE +
        VP_MISSION_STORE_CRC_SIZE);
    if (out_capacity < length) return VP_RESULT_INVALID_ARGUMENT;
    if (mission->config.maximum_waypoints < 5U ||
        mission->config.maximum_waypoints > VP_MISSION_MAX_WAYPOINTS ||
        mission->config.upload_timeout_us == 0U)
        return VP_RESULT_DATA_INVALID;
    for (index = 0U; index < mission->committed_count; index++)
        if (vp_mission_waypoint_validate(&mission->committed[index]) !=
            VP_RESULT_OK)
            return VP_RESULT_DATA_INVALID;

    out_record[0] = 'V'; out_record[1] = 'P';
    out_record[2] = 'M'; out_record[3] = 'I';
    put_u16(out_record + 4U, VP_MISSION_STORE_FORMAT_VERSION);
    put_u16(out_record + 6U, mission->committed_count);
    for (index = 0U; index < mission->committed_count; index++)
        encode_waypoint(&mission->committed[index], out_record + 8U +
            (uint16_t)index * VP_MISSION_STORE_WAYPOINT_SIZE);
    crc = mission_crc32(out_record, (uint16_t)(length - 4U));
    put_u32(out_record + length - 4U, crc);
    *out_length = length;
    return VP_RESULT_OK;
}

vp_result_t vp_mission_store_decode(
    const vp_mission_config_t *config, const uint8_t *record,
    uint16_t record_length, vp_mission_t *out_mission)
{
    uint16_t count;
    uint16_t expected_length;
    uint16_t index;
    if (config == NULL || record == NULL || out_mission == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    if (record_length < VP_MISSION_STORE_HEADER_SIZE +
                        VP_MISSION_STORE_CRC_SIZE ||
        record_length > VP_MISSION_STORE_MAX_RECORD_SIZE)
        return VP_RESULT_DATA_INVALID;
    if (!mission_codec_supported()) return VP_RESULT_UNSUPPORTED;
    count = get_u16(record + 6U);
    if (record[0] != 'V' || record[1] != 'P' || record[2] != 'M' ||
        record[3] != 'I' ||
        get_u16(record + 4U) != VP_MISSION_STORE_FORMAT_VERSION ||
        count > config->maximum_waypoints ||
        count > VP_MISSION_MAX_WAYPOINTS)
        return VP_RESULT_DATA_INVALID;
    if (config->maximum_waypoints < 5U ||
        config->maximum_waypoints > VP_MISSION_MAX_WAYPOINTS ||
        config->upload_timeout_us == 0U)
        return VP_RESULT_INVALID_ARGUMENT;
    expected_length = (uint16_t)(VP_MISSION_STORE_HEADER_SIZE +
        count * VP_MISSION_STORE_WAYPOINT_SIZE + VP_MISSION_STORE_CRC_SIZE);
    if (record_length != expected_length ||
        get_u32(record + record_length - 4U) !=
            mission_crc32(record, (uint16_t)(record_length - 4U)))
        return VP_RESULT_DATA_INVALID;
    for (index = 0U; index < count; index++) {
        vp_mission_waypoint_t waypoint;
        decode_waypoint(record + 8U + index * VP_MISSION_STORE_WAYPOINT_SIZE,
                        &waypoint);
        if (vp_mission_waypoint_validate(&waypoint) != VP_RESULT_OK)
            return VP_RESULT_DATA_INVALID;
    }
    memset(out_mission, 0, sizeof(*out_mission));
    out_mission->config = *config;
    out_mission->committed_count = count;
    out_mission->state = count > 0U
        ? VP_MISSION_STATE_READY : VP_MISSION_STATE_EMPTY;
    for (index = 0U; index < count; index++)
        decode_waypoint(record + 8U + index * VP_MISSION_STORE_WAYPOINT_SIZE,
                        &out_mission->committed[index]);
    return VP_RESULT_OK;
}

vp_result_t vp_mission_store_save(
    const vp_mission_storage_t *storage, const vp_mission_t *mission)
{
    uint8_t record[VP_MISSION_STORE_MAX_RECORD_SIZE];
    uint16_t length = 0U;
    vp_result_t result;
    if (storage == NULL || storage->write == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    result = vp_mission_store_encode(mission, record, sizeof(record), &length);
    if (result != VP_RESULT_OK) return result;
    return storage->write(storage->context, record, length);
}

vp_result_t vp_mission_store_commit_upload(
    const vp_mission_storage_t *storage, vp_mission_t *workspace,
    vp_mission_t *mission, uint32_t upload_id, uint64_t now_us)
{
    vp_result_t result;
    if (storage == NULL || storage->write == NULL || workspace == NULL ||
        mission == NULL || workspace == mission)
        return VP_RESULT_INVALID_ARGUMENT;
    *workspace = *mission;
    result = vp_mission_upload_commit(workspace, upload_id, now_us);
    if (result != VP_RESULT_OK) {
        if (!workspace->upload_active && mission->upload_active) {
            vp_mission_upload_cancel(mission);
            mission->last_error = workspace->last_error;
        }
        return result;
    }
    result = vp_mission_store_save(storage, workspace);
    if (result != VP_RESULT_OK) return result;
    *mission = *workspace;
    return VP_RESULT_OK;
}

vp_result_t vp_mission_store_clear(
    const vp_mission_storage_t *storage, vp_mission_t *workspace,
    vp_mission_t *mission, bool vehicle_disarmed)
{
    vp_result_t result;
    if (storage == NULL || storage->write == NULL || workspace == NULL ||
        mission == NULL || workspace == mission)
        return VP_RESULT_INVALID_ARGUMENT;
    *workspace = *mission;
    result = vp_mission_clear(workspace, vehicle_disarmed);
    if (result != VP_RESULT_OK) return result;
    result = vp_mission_store_save(storage, workspace);
    if (result != VP_RESULT_OK) return result;
    *mission = *workspace;
    return VP_RESULT_OK;
}

vp_result_t vp_mission_store_load(
    const vp_mission_storage_t *storage, const vp_mission_config_t *config,
    vp_mission_t *in_out_mission)
{
    uint8_t record[VP_MISSION_STORE_MAX_RECORD_SIZE];
    uint16_t length = 0U;
    vp_result_t result;
    if (storage == NULL || storage->read == NULL || config == NULL ||
        in_out_mission == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    if (in_out_mission->state == VP_MISSION_STATE_ACTIVE ||
        in_out_mission->state == VP_MISSION_STATE_UPLOADING ||
        in_out_mission->upload_active)
        return VP_RESULT_NOT_READY;
    result = storage->read(storage->context, record, sizeof(record), &length);
    if (result != VP_RESULT_OK) return result;
    return vp_mission_store_decode(config, record, length, in_out_mission);
}
