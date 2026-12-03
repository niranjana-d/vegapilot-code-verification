#include "ubx_nav_pvt.h"

#include <limits.h>
#include <math.h>
#include <string.h>

#define UBX_SYNC_1 0xB5U
#define UBX_SYNC_2 0x62U
#define UBX_NAV_CLASS 0x01U
#define UBX_NAV_PVT_ID 0x07U
#define UBX_HEADER_SIZE 6U
#define UBX_CHECKSUM_SIZE 2U

static uint16_t read_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int32_t read_i32_le(const uint8_t *p)
{
    const uint32_t raw = read_u32_le(p);
    if (raw <= (uint32_t)INT32_MAX) {
        return (int32_t)raw;
    }
    return (int32_t)(-1 - (int32_t)(UINT32_MAX - raw));
}

static void checksum(const uint8_t *bytes, uint16_t length,
                     uint8_t *out_a, uint8_t *out_b)
{
    uint8_t a = 0U;
    uint8_t b = 0U;
    uint16_t i;
    for (i = 2U; i < length; ++i) {
        a = (uint8_t)(a + bytes[i]);
        b = (uint8_t)(b + a);
    }
    *out_a = a;
    *out_b = b;
}

void vp_ubx_nav_pvt_parser_reset(vp_ubx_nav_pvt_parser_t *parser)
{
    if (parser != NULL) {
        memset(parser, 0, sizeof(*parser));
    }
}

static void parser_clear_frame(vp_ubx_nav_pvt_parser_t *parser)
{
    parser->bytes_used = 0U;
    parser->frame_size = 0U;
}

static vp_result_t decode_nav_pvt(vp_ubx_nav_pvt_parser_t *parser,
                                  vp_time_us_t sample_time_us,
                                  vp_gnss_sample_t *out_sample)
{
    const uint8_t *p = &parser->frame[UBX_HEADER_SIZE];
    const uint8_t fix_type = p[20U];
    const uint8_t flags = p[21U];
    const bool fix_ok = (flags & 0x01U) != 0U;
    const int32_t lon_e7 = read_i32_le(&p[24U]);
    const int32_t lat_e7 = read_i32_le(&p[28U]);
    const bool position_in_range = lon_e7 >= -1800000000L &&
                                   lon_e7 <= 1800000000L &&
                                   lat_e7 >= -900000000L &&
                                   lat_e7 <= 900000000L;

    memset(out_sample, 0, sizeof(*out_sample));
    out_sample->header.sample_time_us = sample_time_us;
    out_sample->header.timestamp_valid = true;
    out_sample->valid_fields = VP_GNSS_HAS_FIX |
                               VP_GNSS_HAS_SATELLITE_COUNT;
    out_sample->satellites_used = p[23U];

    if (fix_type > 5U) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!fix_ok || fix_type == 0U || fix_type == 1U || fix_type == 5U) {
        out_sample->fix = VP_GNSS_FIX_NONE;
        return VP_RESULT_OK;
    }
    if (!position_in_range) {
        return VP_RESULT_DATA_INVALID;
    }

    out_sample->latitude_deg = (double)lat_e7 * 1.0e-7;
    out_sample->longitude_deg = (double)lon_e7 * 1.0e-7;
    out_sample->valid_fields |= VP_GNSS_HAS_POSITION;

    if (fix_type == 2U) {
        out_sample->fix = VP_GNSS_FIX_2D;
        return VP_RESULT_OK;
    }
    if (fix_type != 3U && fix_type != 4U) {
        out_sample->fix = VP_GNSS_FIX_OTHER_VALID;
        return VP_RESULT_OK;
    }

    out_sample->fix = (fix_type == 3U) ? VP_GNSS_FIX_3D :
                                         VP_GNSS_FIX_OTHER_VALID;
    out_sample->altitude_m = (float)read_i32_le(&p[36U]) * 0.001f;
    out_sample->altitude_reference = VP_ALTITUDE_REFERENCE_MSL;
    out_sample->valid_fields |= VP_GNSS_HAS_ALTITUDE;

    out_sample->velocity_ned_m_s.x = (float)read_i32_le(&p[48U]) * 0.001f;
    out_sample->velocity_ned_m_s.y = (float)read_i32_le(&p[52U]) * 0.001f;
    out_sample->velocity_ned_m_s.z = (float)read_i32_le(&p[56U]) * 0.001f;
    if (!isfinite(out_sample->velocity_ned_m_s.x) ||
        !isfinite(out_sample->velocity_ned_m_s.y) ||
        !isfinite(out_sample->velocity_ned_m_s.z)) {
        return VP_RESULT_DATA_INVALID;
    }
    out_sample->valid_fields |= VP_GNSS_HAS_VELOCITY_NED;

    out_sample->horizontal_accuracy_m =
        (float)read_u32_le(&p[40U]) * 0.001f;
    out_sample->vertical_accuracy_m =
        (float)read_u32_le(&p[44U]) * 0.001f;
    if (!isfinite(out_sample->horizontal_accuracy_m) ||
        !isfinite(out_sample->vertical_accuracy_m)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (out_sample->horizontal_accuracy_m > 0.0f &&
        out_sample->vertical_accuracy_m > 0.0f) {
        out_sample->valid_fields |= VP_GNSS_HAS_HORIZONTAL_ACCURACY |
                                    VP_GNSS_HAS_VERTICAL_ACCURACY;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_ubx_nav_pvt_parser_feed(vp_ubx_nav_pvt_parser_t *parser,
                                       uint8_t byte,
                                       vp_time_us_t sample_time_us,
                                       vp_gnss_sample_t *out_sample,
                                       bool *out_sample_ready)
{
    uint8_t ck_a;
    uint8_t ck_b;
    vp_result_t result;

    if (parser == NULL || out_sample == NULL || out_sample_ready == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_sample_ready = false;

    if (parser->bytes_used == 0U) {
        if (byte == UBX_SYNC_1) {
            parser->frame[0] = byte;
            parser->bytes_used = 1U;
        }
        return VP_RESULT_OK;
    }
    if (parser->bytes_used == 1U) {
        if (byte == UBX_SYNC_2) {
            parser->frame[1] = byte;
            parser->bytes_used = 2U;
        } else if (byte != UBX_SYNC_1) {
            parser_clear_frame(parser);
        }
        return VP_RESULT_OK;
    }
    if (parser->bytes_used >= VP_UBX_NAV_PVT_FRAME_SIZE) {
        parser_clear_frame(parser);
        ++parser->invalid_frames;
        return VP_RESULT_DATA_INVALID;
    }

    parser->frame[parser->bytes_used++] = byte;
    if (parser->bytes_used == UBX_HEADER_SIZE) {
        const uint16_t payload_length = read_u16_le(&parser->frame[4U]);
        if (payload_length > VP_UBX_NAV_PVT_PAYLOAD_SIZE) {
            parser_clear_frame(parser);
            ++parser->invalid_frames;
            return VP_RESULT_DATA_INVALID;
        }
        parser->frame_size = (uint16_t)(UBX_HEADER_SIZE + payload_length +
                                        UBX_CHECKSUM_SIZE);
    }
    if (parser->frame_size == 0U || parser->bytes_used < parser->frame_size) {
        return VP_RESULT_OK;
    }

    checksum(parser->frame, (uint16_t)(parser->frame_size - 2U),
             &ck_a, &ck_b);
    if (ck_a != parser->frame[parser->frame_size - 2U] ||
        ck_b != parser->frame[parser->frame_size - 1U]) {
        parser_clear_frame(parser);
        ++parser->invalid_frames;
        return VP_RESULT_DATA_INVALID;
    }

    if (parser->frame[2U] != UBX_NAV_CLASS ||
        parser->frame[3U] != UBX_NAV_PVT_ID) {
        ++parser->ignored_frames;
        parser_clear_frame(parser);
        return VP_RESULT_OK;
    }
    if (read_u16_le(&parser->frame[4U]) != VP_UBX_NAV_PVT_PAYLOAD_SIZE) {
        parser_clear_frame(parser);
        ++parser->invalid_frames;
        return VP_RESULT_DATA_INVALID;
    }

    result = decode_nav_pvt(parser, sample_time_us, out_sample);
    parser_clear_frame(parser);
    if (result == VP_RESULT_OK) {
        ++parser->decoded_samples;
        *out_sample_ready = true;
    } else {
        ++parser->invalid_frames;
    }
    return result;
}
