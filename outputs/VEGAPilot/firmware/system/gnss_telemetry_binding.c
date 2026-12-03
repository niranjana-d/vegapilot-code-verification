#include "gnss_telemetry_binding.h"

#include <math.h>
#include <string.h>

#define VP_GPS_UNKNOWN_U16 UINT16_MAX

static bool valid_position(const vp_gnss_sample_t *sample)
{
    return isfinite(sample->latitude_deg) && isfinite(sample->longitude_deg) &&
           sample->latitude_deg >= -90.0 && sample->latitude_deg <= 90.0 &&
           sample->longitude_deg >= -180.0 && sample->longitude_deg <= 180.0;
}

static int32_t degrees_to_e7(double degrees)
{
    return (int32_t)llround(degrees * 1.0e7);
}

static uint16_t metres_to_centimetres(float value)
{
    if (!isfinite(value) || value < 0.0f || value >= 655.34f) {
        return VP_GPS_UNKNOWN_U16;
    }
    return (uint16_t)(value * 100.0f + 0.5f);
}

static uint16_t metres_per_second_to_centimetres(float value)
{
    if (!isfinite(value) || value < 0.0f || value >= 655.34f) {
        return VP_GPS_UNKNOWN_U16;
    }
    return (uint16_t)(value * 100.0f + 0.5f);
}

static uint16_t course_cdeg(float north_m_s, float east_m_s)
{
    const float pi = 3.14159265358979323846f;
    float degrees;
    if (!isfinite(north_m_s) || !isfinite(east_m_s) ||
        (north_m_s == 0.0f && east_m_s == 0.0f)) {
        return VP_GPS_UNKNOWN_U16;
    }
    degrees = atan2f(east_m_s, north_m_s) * (180.0f / pi);
    if (degrees < 0.0f) degrees += 360.0f;
    return (uint16_t)(degrees * 100.0f + 0.5f) % 36000U;
}

vp_result_t vp_gnss_telemetry_binding_map(
    const vp_gnss_sample_t *sample,
    uint64_t gps_time_usec,
    vp_mavlink_telemetry_snapshot_t *in_out_snapshot)
{
    vp_mavlink_telemetry_snapshot_t candidate;
    const uint32_t known_fields = VP_GNSS_HAS_POSITION |
                                  VP_GNSS_HAS_VELOCITY_NED |
                                  VP_GNSS_HAS_ALTITUDE |
                                  VP_GNSS_HAS_FIX |
                                  VP_GNSS_HAS_SATELLITE_COUNT |
                                  VP_GNSS_HAS_HORIZONTAL_ACCURACY |
                                  VP_GNSS_HAS_VERTICAL_ACCURACY;

    if (sample == 0 || in_out_snapshot == 0) return VP_RESULT_INVALID_ARGUMENT;
    if ((sample->valid_fields & ~known_fields) != 0U ||
        (sample->valid_fields & VP_GNSS_HAS_FIX) == 0U ||
        (int)sample->fix < (int)VP_GNSS_FIX_UNKNOWN ||
        sample->fix > VP_GNSS_FIX_OTHER_VALID) {
        return VP_RESULT_DATA_INVALID;
    }
    if ((sample->valid_fields & VP_GNSS_HAS_POSITION) != 0U &&
        !valid_position(sample)) {
        return VP_RESULT_DATA_INVALID;
    }
    if ((sample->valid_fields & VP_GNSS_HAS_VELOCITY_NED) != 0U &&
        (!isfinite(sample->velocity_ned_m_s.x) ||
         !isfinite(sample->velocity_ned_m_s.y) ||
         !isfinite(sample->velocity_ned_m_s.z))) {
        return VP_RESULT_DATA_INVALID;
    }
    if (((sample->valid_fields & VP_GNSS_HAS_HORIZONTAL_ACCURACY) != 0U &&
         (!isfinite(sample->horizontal_accuracy_m) ||
          sample->horizontal_accuracy_m < 0.0f)) ||
        ((sample->valid_fields & VP_GNSS_HAS_VERTICAL_ACCURACY) != 0U &&
         (!isfinite(sample->vertical_accuracy_m) ||
          sample->vertical_accuracy_m < 0.0f))) {
        return VP_RESULT_DATA_INVALID;
    }
    if ((sample->valid_fields & VP_GNSS_HAS_ALTITUDE) != 0U &&
        (!isfinite(sample->altitude_m) ||
         sample->altitude_reference != VP_ALTITUDE_REFERENCE_MSL)) {
        return VP_RESULT_DATA_INVALID;
    }

    candidate = *in_out_snapshot;
    candidate.raw_gps_valid = true;
    candidate.gps_time_usec = gps_time_usec;
    candidate.gps_latitude_e7 = 0;
    candidate.gps_longitude_e7 = 0;
    candidate.gps_altitude_msl_mm = 0;
    candidate.gps_eph_cm = VP_GPS_UNKNOWN_U16;
    candidate.gps_epv_cm = VP_GPS_UNKNOWN_U16;
    candidate.gps_speed_cms = VP_GPS_UNKNOWN_U16;
    candidate.gps_course_cdeg = VP_GPS_UNKNOWN_U16;
    candidate.gps_fix_type = sample->fix == VP_GNSS_FIX_3D ||
                                     sample->fix == VP_GNSS_FIX_OTHER_VALID
                                 ? 3U
                                 : sample->fix == VP_GNSS_FIX_2D ? 2U
                                 : sample->fix == VP_GNSS_FIX_NONE ? 1U : 0U;
    candidate.gps_satellites_visible =
        (sample->valid_fields & VP_GNSS_HAS_SATELLITE_COUNT) != 0U
            ? sample->satellites_used
            : UINT8_MAX;

    if ((sample->valid_fields & VP_GNSS_HAS_POSITION) != 0U) {
        candidate.gps_latitude_e7 = degrees_to_e7(sample->latitude_deg);
        candidate.gps_longitude_e7 = degrees_to_e7(sample->longitude_deg);
    }
    if ((sample->valid_fields & VP_GNSS_HAS_ALTITUDE) != 0U) {
        const double altitude_mm = (double)sample->altitude_m * 1000.0;
        if (altitude_mm < (double)INT32_MIN || altitude_mm > (double)INT32_MAX) {
            return VP_RESULT_DATA_INVALID;
        }
        candidate.gps_altitude_msl_mm = (int32_t)altitude_mm;
    }
    if ((sample->valid_fields & VP_GNSS_HAS_HORIZONTAL_ACCURACY) != 0U) {
        candidate.gps_eph_cm = metres_to_centimetres(sample->horizontal_accuracy_m);
    }
    if ((sample->valid_fields & VP_GNSS_HAS_VERTICAL_ACCURACY) != 0U) {
        candidate.gps_epv_cm = metres_to_centimetres(sample->vertical_accuracy_m);
    }
    if ((sample->valid_fields & VP_GNSS_HAS_VELOCITY_NED) != 0U) {
        const float north = sample->velocity_ned_m_s.x;
        const float east = sample->velocity_ned_m_s.y;
        const float speed = hypotf(north, east);
        if (!isfinite(speed)) return VP_RESULT_DATA_INVALID;
        candidate.gps_speed_cms = metres_per_second_to_centimetres(speed);
        candidate.gps_course_cdeg = course_cdeg(north, east);
    }

    *in_out_snapshot = candidate;
    return VP_RESULT_OK;
}
