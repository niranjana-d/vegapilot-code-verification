#include "navigation.h"

#include <math.h>
#include <stddef.h>

#define VP_WGS84_SEMI_MAJOR_M 6378137.0
#define VP_WGS84_ECCENTRICITY_SQUARED 6.6943799901413165e-3
#define VP_PI 3.14159265358979323846
#define VP_TWO_PI (2.0 * VP_PI)

static bool vp_navigation_valid_absolute_altitude_reference(
    vp_altitude_reference_t reference)
{
    return reference == VP_ALTITUDE_REFERENCE_MSL ||
           reference == VP_ALTITUDE_REFERENCE_WGS84_ELLIPSOID;
}

static bool vp_navigation_valid_geodetic(const vp_geodetic_position_t *position)
{
    return position != NULL && isfinite(position->latitude_deg) &&
           isfinite(position->longitude_deg) && isfinite(position->altitude_m) &&
           position->latitude_deg >= -90.0 && position->latitude_deg <= 90.0 &&
           position->longitude_deg >= -180.0 && position->longitude_deg <= 180.0;
}

static void vp_navigation_geodetic_to_ecef(
    const vp_geodetic_position_t *position, double out_ecef_m[3])
{
    const double latitude = position->latitude_deg * (VP_PI / 180.0);
    const double longitude = position->longitude_deg * (VP_PI / 180.0);
    const double sin_lat = sin(latitude);
    const double cos_lat = cos(latitude);
    const double sin_lon = sin(longitude);
    const double cos_lon = cos(longitude);
    const double prime_vertical = VP_WGS84_SEMI_MAJOR_M /
        sqrt(1.0 - VP_WGS84_ECCENTRICITY_SQUARED * sin_lat * sin_lat);
    const double altitude = (double)position->altitude_m;

    out_ecef_m[0] = (prime_vertical + altitude) * cos_lat * cos_lon;
    out_ecef_m[1] = (prime_vertical + altitude) * cos_lat * sin_lon;
    out_ecef_m[2] = (prime_vertical * (1.0 - VP_WGS84_ECCENTRICITY_SQUARED) +
                     altitude) * sin_lat;
}

vp_result_t vp_navigation_init(vp_navigation_t *navigation,
                               const vp_navigation_config_t *config)
{
    if (navigation == NULL || config == NULL ||
        !isfinite(config->maximum_local_radius_m) ||
        config->maximum_local_radius_m <= 0.0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    navigation->config = *config;
    navigation->home.valid = false;
    navigation->home.position = (vp_geodetic_position_t){0};
    return VP_RESULT_OK;
}

vp_result_t vp_navigation_capture_home(
    vp_navigation_t *navigation,
    const vp_geodetic_position_t *position,
    const vp_navigation_home_eligibility_t *eligibility)
{
    if (navigation == NULL || position == NULL || eligibility == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (navigation->home.valid) {
        return VP_RESULT_NOT_READY;
    }
    if (!eligibility->gnss_position_valid || !eligibility->ekf_position_valid ||
        !eligibility->estimator_initialized ||
        !eligibility->stationary_or_safe_to_set_home) {
        return VP_RESULT_NOT_READY;
    }
    if (!vp_navigation_valid_geodetic(position) ||
        !vp_navigation_valid_absolute_altitude_reference(
            position->altitude_reference)) {
        return VP_RESULT_DATA_INVALID;
    }

    navigation->home.position = *position;
    navigation->home.valid = true;
    return VP_RESULT_OK;
}

vp_result_t vp_navigation_clear_home(vp_navigation_t *navigation, bool disarmed)
{
    if (navigation == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!disarmed) {
        return VP_RESULT_NOT_READY;
    }
    navigation->home.valid = false;
    navigation->home.position = (vp_geodetic_position_t){0};
    return VP_RESULT_OK;
}

vp_result_t vp_navigation_geodetic_to_ned(
    const vp_navigation_t *navigation,
    const vp_geodetic_position_t *target,
    vp_vec3f_t *out_ned_m)
{
    double home_ecef[3];
    double target_ecef[3];
    vp_geodetic_position_t ecef_target;
    double dx;
    double dy;
    double dz;
    double latitude;
    double longitude;
    double north;
    double east;
    double down;
    double horizontal_distance;

    if (navigation == NULL || target == NULL || out_ned_m == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!navigation->home.valid) {
        return VP_RESULT_NOT_READY;
    }
    if (!vp_navigation_valid_geodetic(target)) {
        return VP_RESULT_DATA_INVALID;
    }

    if (target->altitude_reference == VP_ALTITUDE_REFERENCE_HOME_RELATIVE) {
        down = -(double)target->altitude_m;
    } else if (vp_navigation_valid_absolute_altitude_reference(
                   target->altitude_reference) &&
               target->altitude_reference ==
                   navigation->home.position.altitude_reference) {
        down = (double)navigation->home.position.altitude_m -
               (double)target->altitude_m;
    } else {
        /* No implicit conversion between MSL, ellipsoid, local or unknown datums. */
        return VP_RESULT_DATA_INVALID;
    }

    ecef_target = *target;
    ecef_target.altitude_m = 0.0f;
    {
        vp_geodetic_position_t horizontal_home = navigation->home.position;
        horizontal_home.altitude_m = 0.0f;
        vp_navigation_geodetic_to_ecef(&horizontal_home, home_ecef);
    }
    vp_navigation_geodetic_to_ecef(&ecef_target, target_ecef);
    dx = target_ecef[0] - home_ecef[0];
    dy = target_ecef[1] - home_ecef[1];
    dz = target_ecef[2] - home_ecef[2];

    latitude = navigation->home.position.latitude_deg * (VP_PI / 180.0);
    longitude = navigation->home.position.longitude_deg * (VP_PI / 180.0);
    north = -sin(latitude) * cos(longitude) * dx -
            sin(latitude) * sin(longitude) * dy + cos(latitude) * dz;
    east = -sin(longitude) * dx + cos(longitude) * dy;
    horizontal_distance = hypot(north, east);
    if (!isfinite(horizontal_distance) ||
        horizontal_distance > navigation->config.maximum_local_radius_m) {
        return VP_RESULT_DATA_INVALID;
    }

    if (!isfinite(north) || !isfinite(east) || !isfinite(down)) {
        return VP_RESULT_DATA_INVALID;
    }
    {
        const vp_vec3f_t converted = {
            .x = (float)north,
            .y = (float)east,
            .z = (float)down
        };
        if (!isfinite(converted.x) || !isfinite(converted.y) ||
            !isfinite(converted.z)) {
            return VP_RESULT_DATA_INVALID;
        }
        *out_ned_m = converted;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_navigation_ned_to_geodetic(
    const vp_navigation_t *navigation,
    const vp_vec3f_t *ned_m,
    vp_geodetic_position_t *out_position)
{
    double home_ecef[3];
    double target_ecef[3];
    double latitude;
    double longitude;
    double horizontal_distance;
    double p;
    double altitude;
    double prime_vertical;
    uint8_t iteration;
    vp_geodetic_position_t output;

    if (navigation == NULL || ned_m == NULL || out_position == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!navigation->home.valid) return VP_RESULT_NOT_READY;
    if (!vp_navigation_valid_geodetic(&navigation->home.position) ||
        !vp_navigation_valid_absolute_altitude_reference(
            navigation->home.position.altitude_reference) ||
        !isfinite(navigation->config.maximum_local_radius_m) ||
        navigation->config.maximum_local_radius_m <= 0.0 ||
        !isfinite(ned_m->x) || !isfinite(ned_m->y) || !isfinite(ned_m->z)) {
        return VP_RESULT_DATA_INVALID;
    }
    horizontal_distance = hypot((double)ned_m->x, (double)ned_m->y);
    if (!isfinite(horizontal_distance) ||
        horizontal_distance > navigation->config.maximum_local_radius_m) {
        return VP_RESULT_DATA_INVALID;
    }

    if (horizontal_distance == 0.0) {
        latitude = navigation->home.position.latitude_deg * (VP_PI / 180.0);
        longitude = navigation->home.position.longitude_deg * (VP_PI / 180.0);
    } else {
        const double home_latitude =
            navigation->home.position.latitude_deg * (VP_PI / 180.0);
        const double home_longitude =
            navigation->home.position.longitude_deg * (VP_PI / 180.0);
        const double sin_latitude = sin(home_latitude);
        const double cos_latitude = cos(home_latitude);
        const double sin_longitude = sin(home_longitude);
        const double cos_longitude = cos(home_longitude);
        const vp_geodetic_position_t horizontal_home = {
            navigation->home.position.latitude_deg,
            navigation->home.position.longitude_deg,
            0.0f,
            navigation->home.position.altitude_reference
        };

        if (fabs(cos_latitude) < 1.0e-8) return VP_RESULT_DATA_INVALID;
        vp_navigation_geodetic_to_ecef(&horizontal_home, home_ecef);
        target_ecef[0] = home_ecef[0] - sin_latitude * cos_longitude * ned_m->x -
                         sin_longitude * ned_m->y;
        target_ecef[1] = home_ecef[1] - sin_latitude * sin_longitude * ned_m->x +
                         cos_longitude * ned_m->y;
        target_ecef[2] = home_ecef[2] + cos_latitude * ned_m->x;

        p = hypot(target_ecef[0], target_ecef[1]);
        if (!isfinite(p) || p <= 0.0 || !isfinite(target_ecef[2])) {
            return VP_RESULT_DATA_INVALID;
        }
        longitude = atan2(target_ecef[1], target_ecef[0]);
        latitude = atan2(target_ecef[2], p *
                         (1.0 - VP_WGS84_ECCENTRICITY_SQUARED));
        altitude = 0.0;
        for (iteration = 0U; iteration < 12U; ++iteration) {
            const double sin_latitude_iter = sin(latitude);
            const double denominator = 1.0 -
                VP_WGS84_ECCENTRICITY_SQUARED * sin_latitude_iter *
                sin_latitude_iter;
            const double latitude_next;
            if (denominator <= 0.0 || fabs(cos(latitude)) < 1.0e-10) {
                return VP_RESULT_DATA_INVALID;
            }
            prime_vertical = VP_WGS84_SEMI_MAJOR_M / sqrt(denominator);
            altitude = p / cos(latitude) - prime_vertical;
            latitude_next = atan2(
                target_ecef[2],
                p * (1.0 - VP_WGS84_ECCENTRICITY_SQUARED *
                         prime_vertical / (prime_vertical + altitude)));
            if (!isfinite(latitude_next) || !isfinite(altitude)) {
                return VP_RESULT_DATA_INVALID;
            }
            if (fabs(latitude_next - latitude) < 1.0e-13) {
                latitude = latitude_next;
                break;
            }
            latitude = latitude_next;
        }
        if (iteration == 12U || fabs(latitude) > VP_PI * 0.5) {
            return VP_RESULT_DATA_INVALID;
        }
    }

    output.latitude_deg = latitude * (180.0 / VP_PI);
    output.longitude_deg = longitude * (180.0 / VP_PI);
    output.altitude_m = navigation->home.position.altitude_m - ned_m->z;
    output.altitude_reference = navigation->home.position.altitude_reference;
    if (!vp_navigation_valid_geodetic(&output)) return VP_RESULT_DATA_INVALID;
    *out_position = output;
    return VP_RESULT_OK;
}

vp_result_t vp_navigation_altitude_to_down(
    const vp_navigation_t *navigation,
    float altitude_m,
    vp_altitude_reference_t altitude_reference,
    float *out_down_m)
{
    float down;
    if (navigation == NULL || out_down_m == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!navigation->home.valid) {
        return VP_RESULT_NOT_READY;
    }
    if (!isfinite(altitude_m)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (altitude_reference == VP_ALTITUDE_REFERENCE_HOME_RELATIVE) {
        down = -altitude_m;
    } else if (vp_navigation_valid_absolute_altitude_reference(
                   altitude_reference) &&
               altitude_reference ==
                   navigation->home.position.altitude_reference) {
        down = navigation->home.position.altitude_m - altitude_m;
    } else {
        return VP_RESULT_DATA_INVALID;
    }
    if (!isfinite(down)) {
        return VP_RESULT_DATA_INVALID;
    }
    *out_down_m = down;
    return VP_RESULT_OK;
}

vp_result_t vp_navigation_horizontal_range_bearing(
    const vp_vec3f_t *ned_m,
    float *out_distance_m,
    float *out_bearing_rad)
{
    double distance;
    double bearing;

    if (ned_m == NULL || out_distance_m == NULL || out_bearing_rad == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!isfinite(ned_m->x) || !isfinite(ned_m->y) || !isfinite(ned_m->z)) {
        return VP_RESULT_DATA_INVALID;
    }
    distance = hypot((double)ned_m->x, (double)ned_m->y);
    bearing = distance == 0.0 ? 0.0 : atan2((double)ned_m->y, (double)ned_m->x);
    if (bearing < 0.0) {
        bearing += VP_TWO_PI;
    }
    *out_distance_m = (float)distance;
    *out_bearing_rad = (float)bearing;
    return VP_RESULT_OK;
}
