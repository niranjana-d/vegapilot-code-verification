#include "ubx_nav_pvt.h"
#include "ubx_nav_pvt_health_binding.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

static void put_u32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

static void put_i32(uint8_t *p, int32_t value)
{
    put_u32(p, (uint32_t)value);
}

static uint16_t make_nav_pvt(uint8_t *frame, uint8_t fix_type,
                             uint8_t flags)
{
    uint8_t *p;
    uint8_t a = 0U;
    uint8_t b = 0U;
    uint16_t i;
    memset(frame, 0, VP_UBX_NAV_PVT_FRAME_SIZE);
    frame[0] = 0xB5U;
    frame[1] = 0x62U;
    frame[2] = 0x01U;
    frame[3] = 0x07U;
    frame[4] = VP_UBX_NAV_PVT_PAYLOAD_SIZE;
    p = &frame[6];
    p[20] = fix_type;
    p[21] = flags;
    p[23] = 12U;
    put_i32(&p[24], -1224194000);
    put_i32(&p[28],  377749000);
    put_i32(&p[36], 15320);
    put_u32(&p[40], 850U);
    put_u32(&p[44], 1250U);
    put_i32(&p[48], 1200);
    put_i32(&p[52], -2300);
    put_i32(&p[56], 300);
    for (i = 2U; i < 98U; ++i) {
        a = (uint8_t)(a + frame[i]);
        b = (uint8_t)(b + a);
    }
    frame[98] = a;
    frame[99] = b;
    return VP_UBX_NAV_PVT_FRAME_SIZE;
}

static vp_result_t feed_frame(vp_ubx_nav_pvt_parser_t *parser,
                              const uint8_t *frame, uint16_t length,
                              vp_gnss_sample_t *sample, bool *ready)
{
    uint16_t i;
    vp_result_t result = VP_RESULT_OK;
    for (i = 0U; i < length; ++i) {
        result = vp_ubx_nav_pvt_parser_feed(parser, frame[i], 987654U,
                                            sample, ready);
    }
    return result;
}

static void test_full_fix_decode(void)
{
    vp_ubx_nav_pvt_parser_t parser;
    vp_gnss_sample_t sample;
    uint8_t frame[VP_UBX_NAV_PVT_FRAME_SIZE];
    bool ready = false;
    vp_ubx_nav_pvt_parser_reset(&parser);
    (void)make_nav_pvt(frame, 3U, 1U);
    assert(feed_frame(&parser, frame, sizeof(frame), &sample, &ready) ==
           VP_RESULT_OK);
    assert(ready);
    assert(sample.header.timestamp_valid && sample.header.sample_time_us == 987654U);
    assert(sample.fix == VP_GNSS_FIX_3D);
    assert(sample.latitude_deg > 37.7748 && sample.latitude_deg < 37.7750);
    assert(sample.longitude_deg < -122.4193 && sample.longitude_deg > -122.4195);
    assert(sample.altitude_reference == VP_ALTITUDE_REFERENCE_MSL);
    assert(fabsf(sample.altitude_m - 15.32f) < 0.001f);
    assert(fabsf(sample.velocity_ned_m_s.x - 1.2f) < 0.001f);
    assert(fabsf(sample.velocity_ned_m_s.y + 2.3f) < 0.001f);
    assert(fabsf(sample.velocity_ned_m_s.z - 0.3f) < 0.001f);
    assert(sample.satellites_used == 12U);
    assert(fabsf(sample.horizontal_accuracy_m - 0.85f) < 0.001f);
    assert(fabsf(sample.vertical_accuracy_m - 1.25f) < 0.001f);
    assert((sample.valid_fields & (VP_GNSS_HAS_POSITION |
           VP_GNSS_HAS_ALTITUDE | VP_GNSS_HAS_VELOCITY_NED |
           VP_GNSS_HAS_HORIZONTAL_ACCURACY |
           VP_GNSS_HAS_VERTICAL_ACCURACY)) ==
           (VP_GNSS_HAS_POSITION | VP_GNSS_HAS_ALTITUDE |
            VP_GNSS_HAS_VELOCITY_NED | VP_GNSS_HAS_HORIZONTAL_ACCURACY |
            VP_GNSS_HAS_VERTICAL_ACCURACY));
}

static void test_fix_gating_and_checksum_recovery(void)
{
    vp_ubx_nav_pvt_parser_t parser;
    vp_gnss_sample_t sample;
    uint8_t frame[VP_UBX_NAV_PVT_FRAME_SIZE];
    bool ready = false;
    vp_ubx_nav_pvt_parser_reset(&parser);

    (void)make_nav_pvt(frame, 2U, 1U);
    assert(feed_frame(&parser, frame, sizeof(frame), &sample, &ready) ==
           VP_RESULT_OK);
    assert(ready && sample.fix == VP_GNSS_FIX_2D);
    assert((sample.valid_fields & VP_GNSS_HAS_POSITION) != 0U);
    assert((sample.valid_fields & VP_GNSS_HAS_ALTITUDE) == 0U);

    ready = false;
    (void)make_nav_pvt(frame, 3U, 0U);
    assert(feed_frame(&parser, frame, sizeof(frame), &sample, &ready) ==
           VP_RESULT_OK);
    assert(ready && sample.fix == VP_GNSS_FIX_NONE);
    assert((sample.valid_fields & VP_GNSS_HAS_POSITION) == 0U);

    ready = false;
    (void)make_nav_pvt(frame, 3U, 1U);
    frame[35] ^= 0x01U;
    assert(feed_frame(&parser, frame, sizeof(frame), &sample, &ready) ==
           VP_RESULT_DATA_INVALID);
    assert(!ready && parser.invalid_frames == 1U);

    (void)make_nav_pvt(frame, 3U, 1U);
    assert(feed_frame(&parser, frame, sizeof(frame), &sample, &ready) ==
           VP_RESULT_OK);
    assert(ready && parser.decoded_samples == 3U);
}

static void test_unsupported_frame_and_reset(void)
{
    vp_ubx_nav_pvt_parser_t parser;
    vp_gnss_sample_t sample;
    uint8_t frame[9] = {0xB5U, 0x62U, 0x0AU, 0x04U, 1U, 0U, 0x55U, 0U, 0U};
    uint8_t a = 0U;
    uint8_t b = 0U;
    uint16_t i;
    bool ready = false;
    for (i = 2U; i < 7U; ++i) {
        a = (uint8_t)(a + frame[i]);
        b = (uint8_t)(b + a);
    }
    frame[7] = a;
    frame[8] = b;
    vp_ubx_nav_pvt_parser_reset(&parser);
    assert(feed_frame(&parser, frame, sizeof(frame), &sample, &ready) ==
           VP_RESULT_OK);
    assert(!ready && parser.ignored_frames == 1U);
    vp_ubx_nav_pvt_parser_reset(&parser);
    assert(parser.bytes_used == 0U && parser.decoded_samples == 0U);
}

static vp_result_t feed_health_frame(vp_ubx_nav_pvt_parser_t *parser,
                                     vp_sensor_health_t *health,
                                     const uint8_t *frame, uint16_t length,
                                     vp_time_us_t now_us,
                                     vp_gnss_sample_t *sample, bool *ready)
{
    uint16_t i;
    vp_result_t result = VP_RESULT_OK;
    for (i = 0U; i < length; ++i) {
        result = vp_ubx_nav_pvt_health_binding_feed(
            parser, health, frame[i], now_us, sample, ready);
    }
    return result;
}

static void test_health_binding_tracks_complete_samples_and_faults(void)
{
    const vp_sensor_health_config_t config = {
        VP_GNSS_HAS_POSITION | VP_GNSS_HAS_FIX, 1000000U, 2U
    };
    vp_ubx_nav_pvt_parser_t parser;
    vp_sensor_health_t health;
    vp_sensor_health_snapshot_t snapshot;
    vp_gnss_sample_t sample;
    uint8_t frame[VP_UBX_NAV_PVT_FRAME_SIZE];
    bool ready = false;

    vp_ubx_nav_pvt_parser_reset(&parser);
    assert(vp_sensor_health_initialize(&config, &health) == VP_RESULT_OK);

    (void)make_nav_pvt(frame, 3U, 1U);
    assert(feed_health_frame(&parser, &health, frame, sizeof(frame), 1000U,
                             &sample, &ready) == VP_RESULT_OK);
    assert(ready);
    assert(vp_sensor_health_get_snapshot(&health, 1000U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_SENSOR_HEALTH_HEALTHY);
    assert(snapshot.sample_time_us == 1000U);

    ready = true;
    assert(vp_ubx_nav_pvt_health_binding_feed(
               &parser, &health, 0xB5U, 1500U, &sample, &ready) ==
           VP_RESULT_OK);
    assert(!ready);
    assert(vp_sensor_health_get_snapshot(&health, 1500U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_SENSOR_HEALTH_HEALTHY);
    assert(snapshot.sample_time_us == 1000U);

    ready = false;
    (void)make_nav_pvt(frame, 3U, 1U);
    frame[36] ^= 1U;
    assert(feed_health_frame(&parser, &health, frame, sizeof(frame), 2000U,
                             &sample, &ready) == VP_RESULT_DATA_INVALID);
    assert(!ready);
    assert(vp_sensor_health_get_snapshot(&health, 2000U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_SENSOR_HEALTH_DEGRADED);
    assert(snapshot.consecutive_failures == 1U);

    (void)make_nav_pvt(frame, 3U, 1U);
    assert(feed_health_frame(&parser, &health, frame, sizeof(frame), 3000U,
                             &sample, &ready) == VP_RESULT_OK);
    assert(ready);
    assert(vp_sensor_health_get_snapshot(&health, 3000U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_SENSOR_HEALTH_HEALTHY);
    assert(snapshot.consecutive_failures == 0U);
}

int main(void)
{
    test_full_fix_decode();
    test_fix_gating_and_checksum_recovery();
    test_unsupported_frame_and_reset();
    test_health_binding_tracks_complete_samples_and_faults();
    return 0;
}
