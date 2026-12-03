#include <assert.h>
#include <limits.h>
#include <string.h>

#include "gnss_telemetry_binding.h"

static void test_maps_valid_gnss_sample(void)
{
    vp_gnss_sample_t sample;
    vp_mavlink_telemetry_snapshot_t snapshot;
    memset(&sample, 0, sizeof(sample));
    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.heartbeat_valid = true;
    sample.valid_fields = VP_GNSS_HAS_POSITION | VP_GNSS_HAS_VELOCITY_NED |
                          VP_GNSS_HAS_ALTITUDE | VP_GNSS_HAS_FIX |
                          VP_GNSS_HAS_SATELLITE_COUNT |
                          VP_GNSS_HAS_HORIZONTAL_ACCURACY |
                          VP_GNSS_HAS_VERTICAL_ACCURACY;
    sample.latitude_deg = 12.3456789;
    sample.longitude_deg = -98.7654321;
    sample.altitude_m = 12.34f;
    sample.altitude_reference = VP_ALTITUDE_REFERENCE_MSL;
    sample.velocity_ned_m_s = (vp_vec3f_t){3.0f, 4.0f, 0.0f};
    sample.fix = VP_GNSS_FIX_3D;
    sample.satellites_used = 12U;
    sample.horizontal_accuracy_m = 1.23f;
    sample.vertical_accuracy_m = 2.34f;

    assert(vp_gnss_telemetry_binding_map(&sample, 123456U, &snapshot) == VP_RESULT_OK);
    assert(snapshot.heartbeat_valid);
    assert(snapshot.raw_gps_valid);
    assert(snapshot.gps_time_usec == 123456U);
    assert(snapshot.gps_latitude_e7 == 123456789);
    assert(snapshot.gps_longitude_e7 == -987654321);
    assert(snapshot.gps_altitude_msl_mm == 12340);
    assert(snapshot.gps_eph_cm == 123U);
    assert(snapshot.gps_epv_cm == 234U);
    assert(snapshot.gps_speed_cms == 500U);
    assert(snapshot.gps_course_cdeg >= 5312U && snapshot.gps_course_cdeg <= 5314U);
    assert(snapshot.gps_fix_type == 3U);
    assert(snapshot.gps_satellites_visible == 12U);
}

static void test_unknown_fields_and_no_fix(void)
{
    vp_gnss_sample_t sample;
    vp_mavlink_telemetry_snapshot_t snapshot;
    memset(&sample, 0, sizeof(sample));
    memset(&snapshot, 0, sizeof(snapshot));
    sample.valid_fields = VP_GNSS_HAS_FIX;
    sample.fix = VP_GNSS_FIX_NONE;
    assert(vp_gnss_telemetry_binding_map(&sample, 7U, &snapshot) == VP_RESULT_OK);
    assert(snapshot.raw_gps_valid && snapshot.gps_fix_type == 1U);
    assert(snapshot.gps_eph_cm == UINT16_MAX);
    assert(snapshot.gps_epv_cm == UINT16_MAX);
    assert(snapshot.gps_speed_cms == UINT16_MAX);
    assert(snapshot.gps_course_cdeg == UINT16_MAX);
    assert(snapshot.gps_satellites_visible == UINT8_MAX);
}

static void test_rejects_invalid_input_transactionally(void)
{
    vp_gnss_sample_t sample;
    vp_mavlink_telemetry_snapshot_t snapshot;
    vp_mavlink_telemetry_snapshot_t before;
    memset(&sample, 0, sizeof(sample));
    memset(&snapshot, 0x5a, sizeof(snapshot));
    before = snapshot;
    sample.valid_fields = VP_GNSS_HAS_FIX | VP_GNSS_HAS_POSITION;
    sample.fix = VP_GNSS_FIX_3D;
    sample.latitude_deg = 91.0;
    sample.longitude_deg = 0.0;
    assert(vp_gnss_telemetry_binding_map(&sample, 9U, &snapshot) == VP_RESULT_DATA_INVALID);
    assert(memcmp(&snapshot, &before, sizeof(snapshot)) == 0);
}

int main(void)
{
    test_maps_valid_gnss_sample();
    test_unknown_fields_and_no_fix();
    test_rejects_invalid_input_transactionally();
    return 0;
}
