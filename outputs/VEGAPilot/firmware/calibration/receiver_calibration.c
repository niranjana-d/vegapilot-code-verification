#include "receiver_calibration.h"

#include <string.h>

#define VP_RECEIVER_CALIBRATION_CRC_OFFSET 80U

static uint16_t read_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void write_u16_le(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void write_u32_le(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

static uint32_t crc32(const uint8_t *data, uint16_t length)
{
    uint32_t crc = 0xFFFFFFFFU;
    uint16_t i;
    uint8_t bit;
    for (i = 0U; i < length; ++i) {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
        }
    }
    return crc ^ 0xFFFFFFFFU;
}

static bool validation_is_valid(const vp_receiver_calibration_validation_t *v)
{
    return v != NULL && v->expected_receiver_instance_id != 0U &&
           v->maximum_channel_count >= 4U && v->maximum_channel_count <= 32U &&
           v->maximum_raw_value != 0U;
}

static bool axis_is_valid(const vp_receiver_axis_endpoints_t *axis, uint16_t maximum)
{
    return axis->minimum < axis->center && axis->center < axis->maximum &&
           axis->maximum <= maximum;
}

vp_result_t vp_receiver_calibration_validate(
    const vp_receiver_calibration_validation_t *validation,
    const vp_receiver_calibration_profile_t *profile)
{
    uint32_t used = 0U;
    uint8_t channels[4];
    uint8_t i;

    if (validation == NULL || profile == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (!validation_is_valid(validation)) return VP_RESULT_INVALID_ARGUMENT;
    if (profile->format_version != VP_RECEIVER_CALIBRATION_FORMAT_VERSION)
        return VP_RESULT_UNSUPPORTED;
    if (!profile->calibrated) return VP_RESULT_NOT_READY;
    if (profile->receiver_instance_id == 0U ||
        profile->receiver_instance_id != validation->expected_receiver_instance_id ||
        profile->channel_count < 4U ||
        profile->channel_count > validation->maximum_channel_count ||
        profile->auxiliary_count > VP_RECEIVER_AUX_COUNT ||
        profile->auxiliary_count > profile->channel_count - 4U)
        return VP_RESULT_DATA_INVALID;

    channels[0] = profile->roll_channel;
    channels[1] = profile->pitch_channel;
    channels[2] = profile->yaw_channel;
    channels[3] = profile->throttle_channel;
    for (i = 0U; i < 4U; ++i) {
        if (channels[i] >= profile->channel_count || (used & (1UL << channels[i])) != 0U)
            return VP_RESULT_DATA_INVALID;
        used |= 1UL << channels[i];
    }
    if (!axis_is_valid(&profile->roll, validation->maximum_raw_value) ||
        !axis_is_valid(&profile->pitch, validation->maximum_raw_value) ||
        !axis_is_valid(&profile->yaw, validation->maximum_raw_value) ||
        profile->throttle_minimum >= profile->throttle_maximum ||
        profile->throttle_maximum > validation->maximum_raw_value)
        return VP_RESULT_DATA_INVALID;

    for (i = 0U; i < VP_RECEIVER_AUX_COUNT; ++i) {
        if (i < profile->auxiliary_count) {
            uint8_t channel = profile->auxiliary_channels[i];
            if (channel >= profile->channel_count || (used & (1UL << channel)) != 0U ||
                profile->auxiliary_minimum[i] >= profile->auxiliary_maximum[i] ||
                profile->auxiliary_maximum[i] > validation->maximum_raw_value)
                return VP_RESULT_DATA_INVALID;
            used |= 1UL << channel;
        } else if (profile->auxiliary_channels[i] != 0U ||
                   profile->auxiliary_minimum[i] != 0U ||
                   profile->auxiliary_maximum[i] != 0U) {
            return VP_RESULT_DATA_INVALID;
        }
    }
    return VP_RESULT_OK;
}

vp_result_t vp_receiver_calibration_encode(
    const vp_receiver_calibration_validation_t *validation,
    const vp_receiver_calibration_profile_t *profile,
    uint8_t *out_record,
    uint16_t out_capacity,
    uint16_t *out_length)
{
    uint8_t record[VP_RECEIVER_CALIBRATION_RECORD_SIZE] = {0};
    const vp_receiver_axis_endpoints_t *axes[3];
    uint8_t i;
    uint16_t offset;
    vp_result_t result;

    if (out_record == NULL || out_length == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (out_capacity < VP_RECEIVER_CALIBRATION_RECORD_SIZE) return VP_RESULT_INVALID_ARGUMENT;
    result = vp_receiver_calibration_validate(validation, profile);
    if (result != VP_RESULT_OK) return result;

    record[0] = 0x56U; record[1] = 0x50U; record[2] = 0x52U; record[3] = 0x43U;
    write_u16_le(&record[4], profile->format_version);
    record[6] = profile->channel_count;
    record[7] = profile->auxiliary_count;
    write_u32_le(&record[8], profile->receiver_instance_id);
    record[12] = profile->roll_channel;
    record[13] = profile->pitch_channel;
    record[14] = profile->yaw_channel;
    record[15] = profile->throttle_channel;
    axes[0] = &profile->roll; axes[1] = &profile->pitch; axes[2] = &profile->yaw;
    offset = 16U;
    for (i = 0U; i < 3U; ++i) {
        write_u16_le(&record[offset], axes[i]->minimum); offset += 2U;
        write_u16_le(&record[offset], axes[i]->center); offset += 2U;
        write_u16_le(&record[offset], axes[i]->maximum); offset += 2U;
    }
    write_u16_le(&record[34], profile->throttle_minimum);
    write_u16_le(&record[36], profile->throttle_maximum);
    memcpy(&record[38], profile->auxiliary_channels, VP_RECEIVER_AUX_COUNT);
    offset = 46U;
    for (i = 0U; i < VP_RECEIVER_AUX_COUNT; ++i, offset += 2U)
        write_u16_le(&record[offset], profile->auxiliary_minimum[i]);
    offset = 62U;
    for (i = 0U; i < VP_RECEIVER_AUX_COUNT; ++i, offset += 2U)
        write_u16_le(&record[offset], profile->auxiliary_maximum[i]);
    record[78] = 1U;
    write_u32_le(&record[VP_RECEIVER_CALIBRATION_CRC_OFFSET],
                 crc32(record, VP_RECEIVER_CALIBRATION_CRC_OFFSET));
    memcpy(out_record, record, sizeof(record));
    *out_length = sizeof(record);
    return VP_RESULT_OK;
}

vp_result_t vp_receiver_calibration_decode(
    const vp_receiver_calibration_validation_t *validation,
    const uint8_t *record,
    uint16_t record_length,
    vp_receiver_calibration_profile_t *out_profile)
{
    vp_receiver_calibration_profile_t candidate;
    vp_receiver_axis_endpoints_t *axes[3];
    uint16_t offset;
    uint8_t i;
    if (validation == NULL || record == NULL || out_profile == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    if (!validation_is_valid(validation)) return VP_RESULT_INVALID_ARGUMENT;
    if (record_length != VP_RECEIVER_CALIBRATION_RECORD_SIZE) return VP_RESULT_DATA_INVALID;
    if (record[0] != 0x56U || record[1] != 0x50U || record[2] != 0x52U || record[3] != 0x43U)
        return VP_RESULT_DATA_INVALID;
    if (read_u16_le(&record[4]) != VP_RECEIVER_CALIBRATION_FORMAT_VERSION)
        return VP_RESULT_UNSUPPORTED;
    if (record[78] != 1U || record[79] != 0U ||
        read_u32_le(&record[VP_RECEIVER_CALIBRATION_CRC_OFFSET]) !=
            crc32(record, VP_RECEIVER_CALIBRATION_CRC_OFFSET))
        return VP_RESULT_DATA_INVALID;

    memset(&candidate, 0, sizeof(candidate));
    candidate.format_version = read_u16_le(&record[4]);
    candidate.channel_count = record[6];
    candidate.auxiliary_count = record[7];
    candidate.receiver_instance_id = read_u32_le(&record[8]);
    candidate.calibrated = true;
    candidate.roll_channel = record[12]; candidate.pitch_channel = record[13];
    candidate.yaw_channel = record[14]; candidate.throttle_channel = record[15];
    axes[0] = &candidate.roll; axes[1] = &candidate.pitch; axes[2] = &candidate.yaw;
    offset = 16U;
    for (i = 0U; i < 3U; ++i) {
        axes[i]->minimum = read_u16_le(&record[offset]); offset += 2U;
        axes[i]->center = read_u16_le(&record[offset]); offset += 2U;
        axes[i]->maximum = read_u16_le(&record[offset]); offset += 2U;
    }
    candidate.throttle_minimum = read_u16_le(&record[34]);
    candidate.throttle_maximum = read_u16_le(&record[36]);
    memcpy(candidate.auxiliary_channels, &record[38], VP_RECEIVER_AUX_COUNT);
    offset = 46U;
    for (i = 0U; i < VP_RECEIVER_AUX_COUNT; ++i, offset += 2U)
        candidate.auxiliary_minimum[i] = read_u16_le(&record[offset]);
    offset = 62U;
    for (i = 0U; i < VP_RECEIVER_AUX_COUNT; ++i, offset += 2U)
        candidate.auxiliary_maximum[i] = read_u16_le(&record[offset]);
    {
        vp_result_t result = vp_receiver_calibration_validate(validation, &candidate);
        if (result != VP_RESULT_OK) return result;
    }
    *out_profile = candidate;
    return VP_RESULT_OK;
}
