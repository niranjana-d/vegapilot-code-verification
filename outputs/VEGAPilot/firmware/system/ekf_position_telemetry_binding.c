#include "ekf_position_telemetry_binding.h"

#include "../math/math_utils.h"

#include <math.h>

static vp_result_t metres_to_millimetres(float metres, int32_t *out_mm)
{
    const double scaled = (double)metres * 1000.0;
    const double rounded = scaled >= 0.0 ? floor(scaled + 0.5) : ceil(scaled - 0.5);
    if (!isfinite(metres) || rounded < (double)INT32_MIN ||
        rounded > (double)INT32_MAX) {
        return VP_RESULT_DATA_INVALID;
    }
    *out_mm = (int32_t)rounded;
    return VP_RESULT_OK;
}

static vp_result_t metres_per_second_to_centimetres(float speed,
                                                     int16_t *out_cms)
{
    const double scaled = (double)speed * 100.0;
    const double rounded = scaled >= 0.0 ? floor(scaled + 0.5) : ceil(scaled - 0.5);
    if (!isfinite(speed) || rounded < (double)INT16_MIN ||
        rounded > (double)INT16_MAX) {
        return VP_RESULT_DATA_INVALID;
    }
    *out_cms = (int16_t)rounded;
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_position_telemetry_binding_map(
    const vp_ekf_output_t *estimator,
    const vp_navigation_t *navigation,
    const vp_flight_readiness_t *readiness,
    uint32_t time_boot_ms,
    vp_mavlink_telemetry_snapshot_t *in_out_snapshot)
{
    vp_mavlink_telemetry_snapshot_t candidate;
    vp_geodetic_position_t geodetic;
    vp_quatf_t attitude;
    int32_t altitude_msl_mm;
    int32_t altitude_relative_mm;
    int16_t velocity_north_cms;
    int16_t velocity_east_cms;
    int16_t velocity_down_cms;
    double yaw;
    double heading_cdeg;
    vp_result_t result;

    if (estimator == 0 || navigation == 0 || readiness == 0 ||
        in_out_snapshot == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    candidate = *in_out_snapshot;
    candidate.estimated_position_valid = false;
    if (estimator->health != VP_EKF_HEALTH_HEALTHY ||
        !readiness->estimator_valid ||
        !readiness->navigation_valid || !readiness->altitude_valid ||
        !readiness->vertical_state_valid) {
        *in_out_snapshot = candidate;
        return VP_RESULT_NOT_READY;
    }
    if (!navigation->home.valid ||
        navigation->home.position.altitude_reference !=
            VP_ALTITUDE_REFERENCE_MSL) {
        *in_out_snapshot = candidate;
        return navigation->home.valid ? VP_RESULT_DATA_INVALID
                                      : VP_RESULT_NOT_READY;
    }

    result = vp_navigation_ned_to_geodetic(
        navigation, &estimator->nominal.position_ned_m, &geodetic);
    if (result != VP_RESULT_OK) {
        *in_out_snapshot = candidate;
        return result;
    }
    result = metres_to_millimetres(geodetic.altitude_m, &altitude_msl_mm);
    if (result != VP_RESULT_OK) {
        *in_out_snapshot = candidate;
        return result;
    }
    result = metres_to_millimetres(-estimator->nominal.position_ned_m.z,
                                   &altitude_relative_mm);
    if (result != VP_RESULT_OK) {
        *in_out_snapshot = candidate;
        return result;
    }
    result = metres_per_second_to_centimetres(
        estimator->nominal.velocity_ned_m_s.x, &velocity_north_cms);
    if (result != VP_RESULT_OK) {
        *in_out_snapshot = candidate;
        return result;
    }
    result = metres_per_second_to_centimetres(
        estimator->nominal.velocity_ned_m_s.y, &velocity_east_cms);
    if (result != VP_RESULT_OK) {
        *in_out_snapshot = candidate;
        return result;
    }
    result = metres_per_second_to_centimetres(
        estimator->nominal.velocity_ned_m_s.z, &velocity_down_cms);
    if (result != VP_RESULT_OK) {
        *in_out_snapshot = candidate;
        return result;
    }
    candidate.heading_cdeg = UINT16_MAX;
    if (readiness->attitude_valid) {
        result = vp_quatf_normalize(estimator->nominal.attitude_body_to_ned,
                                    1.0e-6f, &attitude);
        if (result != VP_RESULT_OK) {
            *in_out_snapshot = candidate;
            return VP_RESULT_DATA_INVALID;
        }
        yaw = atan2(2.0 * ((double)attitude.w * attitude.z +
                           (double)attitude.x * attitude.y),
                    1.0 - 2.0 * ((double)attitude.y * attitude.y +
                                 (double)attitude.z * attitude.z));
        if (!isfinite(yaw)) {
            *in_out_snapshot = candidate;
            return VP_RESULT_DATA_INVALID;
        }
        if (yaw < 0.0) yaw += 2.0 * 3.14159265358979323846;
        heading_cdeg = floor(yaw * (18000.0 / 3.14159265358979323846) + 0.5);
        if (heading_cdeg >= 36000.0) heading_cdeg -= 36000.0;
        candidate.heading_cdeg = (uint16_t)heading_cdeg;
    }

    candidate.time_boot_ms = time_boot_ms;
    candidate.latitude_e7 = (int32_t)llround(geodetic.latitude_deg * 1.0e7);
    candidate.longitude_e7 = (int32_t)llround(geodetic.longitude_deg * 1.0e7);
    candidate.altitude_msl_mm = altitude_msl_mm;
    candidate.altitude_relative_mm = altitude_relative_mm;
    candidate.velocity_north_cms = velocity_north_cms;
    candidate.velocity_east_cms = velocity_east_cms;
    candidate.velocity_down_cms = velocity_down_cms;
    candidate.estimated_position_valid = true;
    *in_out_snapshot = candidate;
    return VP_RESULT_OK;
}
