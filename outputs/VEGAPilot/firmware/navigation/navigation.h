#ifndef VEGAPILOT_NAVIGATION_H
#define VEGAPILOT_NAVIGATION_H

#include "../common/types.h"
#include "../interfaces/sensors.h"

/* Geodetic coordinates are WGS-84 latitude/longitude in degrees. */
typedef struct {
    double latitude_deg;
    double longitude_deg;
    float altitude_m;
    vp_altitude_reference_t altitude_reference;
} vp_geodetic_position_t;

/* All eligibility signals must come from validated GNSS/estimator/state logic. */
typedef struct {
    bool gnss_position_valid;
    bool ekf_position_valid;
    bool estimator_initialized;
    bool stationary_or_safe_to_set_home;
} vp_navigation_home_eligibility_t;

typedef struct {
    /* Required finite positive radius for the local tangent-plane solution. */
    double maximum_local_radius_m;
} vp_navigation_config_t;

typedef struct {
    bool valid;
    vp_geodetic_position_t position;
} vp_navigation_home_t;

typedef struct {
    vp_navigation_config_t config;
    vp_navigation_home_t home;
} vp_navigation_t;

/* NED convention: x=north, y=east, z=down; units are metres. */
vp_result_t vp_navigation_init(vp_navigation_t *navigation,
                               const vp_navigation_config_t *config);

/* Captures once; an existing home cannot be replaced by this call. */
vp_result_t vp_navigation_capture_home(
    vp_navigation_t *navigation,
    const vp_geodetic_position_t *position,
    const vp_navigation_home_eligibility_t *eligibility);

/* Clearing is permitted only when the caller confirms the vehicle is disarmed. */
vp_result_t vp_navigation_clear_home(vp_navigation_t *navigation, bool disarmed);

/* Converts an authoritative geodetic target to local NED relative to home.
 * MSL and WGS-84 ellipsoid altitudes are only comparable to the same datum.
 * HOME_RELATIVE target altitude is interpreted explicitly as metres above home.
 */
vp_result_t vp_navigation_geodetic_to_ned(
    const vp_navigation_t *navigation,
    const vp_geodetic_position_t *target,
    vp_vec3f_t *out_ned_m);

/* Inverse local conversion. Output altitude keeps the captured home's datum. */
vp_result_t vp_navigation_ned_to_geodetic(
    const vp_navigation_t *navigation,
    const vp_vec3f_t *ned_m,
    vp_geodetic_position_t *out_position);

/* Converts positive-up altitude to positive-down home-relative NED. */
vp_result_t vp_navigation_altitude_to_down(
    const vp_navigation_t *navigation,
    float altitude_m,
    vp_altitude_reference_t altitude_reference,
    float *out_down_m);

/* Horizontal distance and clockwise-from-north bearing for an NED vector. */
vp_result_t vp_navigation_horizontal_range_bearing(
    const vp_vec3f_t *ned_m,
    float *out_distance_m,
    float *out_bearing_rad);

#endif /* VEGAPILOT_NAVIGATION_H */
