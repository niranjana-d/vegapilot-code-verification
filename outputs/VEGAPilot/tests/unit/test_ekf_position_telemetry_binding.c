#include <assert.h>
#include <math.h>
#include <string.h>

#include "ekf_position_telemetry_binding.h"

static void test_maps_msl_position_velocity_and_heading(void)
{
    vp_navigation_t navigation;
    const vp_navigation_config_t nav_config = {5000.0};
    const vp_navigation_home_eligibility_t eligible = {true, true, true, true};
    const vp_geodetic_position_t home = {
        12.0, 77.0, 100.0f, VP_ALTITUDE_REFERENCE_MSL};
    vp_ekf_output_t estimator;
    vp_flight_readiness_t readiness;
    vp_mavlink_telemetry_snapshot_t snapshot;
    vp_geodetic_position_t published;
    vp_vec3f_t recovered_ned;

    assert(vp_navigation_init(&navigation, &nav_config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(&navigation, &home, &eligible) ==
           VP_RESULT_OK);
    memset(&estimator, 0, sizeof(estimator));
    memset(&readiness, 0, sizeof(readiness));
    memset(&snapshot, 0, sizeof(snapshot));
    estimator.health = VP_EKF_HEALTH_HEALTHY;
    estimator.nominal.position_ned_m = (vp_vec3f_t){10.0f, 20.0f, -5.0f};
    estimator.nominal.velocity_ned_m_s = (vp_vec3f_t){3.0f, -2.0f, 0.5f};
    estimator.nominal.attitude_body_to_ned =
        (vp_quatf_t){0.70710678f, 0.0f, 0.0f, 0.70710678f};
    readiness.estimator_valid = true;
    readiness.navigation_valid = true;
    readiness.altitude_valid = true;
    readiness.vertical_state_valid = true;
    readiness.attitude_valid = true;

    assert(vp_ekf_position_telemetry_binding_map(
               &estimator, &navigation, &readiness, 777U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.estimated_position_valid);
    assert(snapshot.time_boot_ms == 777U);
    assert(snapshot.altitude_msl_mm == 105000);
    assert(snapshot.altitude_relative_mm == 5000);
    assert(snapshot.velocity_north_cms == 300);
    assert(snapshot.velocity_east_cms == -200);
    assert(snapshot.velocity_down_cms == 50);
    assert(snapshot.heading_cdeg == 9000U);

    published = (vp_geodetic_position_t){
        (double)snapshot.latitude_e7 * 1.0e-7,
        (double)snapshot.longitude_e7 * 1.0e-7,
        (float)snapshot.altitude_msl_mm * 0.001f,
        VP_ALTITUDE_REFERENCE_MSL};
    assert(vp_navigation_geodetic_to_ned(&navigation, &published,
                                         &recovered_ned) == VP_RESULT_OK);
    assert(fabsf(recovered_ned.x - estimator.nominal.position_ned_m.x) < 0.1f);
    assert(fabsf(recovered_ned.y - estimator.nominal.position_ned_m.y) < 0.1f);
    assert(fabsf(recovered_ned.z - estimator.nominal.position_ned_m.z) < 0.001f);

    readiness.attitude_valid = false;
    assert(vp_ekf_position_telemetry_binding_map(
               &estimator, &navigation, &readiness, 778U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.estimated_position_valid);
    assert(snapshot.heading_cdeg == UINT16_MAX);
}

static void test_invalid_readiness_clears_previous_validity(void)
{
    vp_navigation_t navigation;
    const vp_navigation_config_t nav_config = {1000.0};
    vp_ekf_output_t estimator;
    vp_flight_readiness_t readiness;
    vp_mavlink_telemetry_snapshot_t snapshot;
    memset(&estimator, 0, sizeof(estimator));
    memset(&readiness, 0, sizeof(readiness));
    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.estimated_position_valid = true;
    estimator.health = VP_EKF_HEALTH_HEALTHY;
    assert(vp_navigation_init(&navigation, &nav_config) == VP_RESULT_OK);

    assert(vp_ekf_position_telemetry_binding_map(
               &estimator, &navigation, &readiness, 1U, &snapshot) ==
           VP_RESULT_NOT_READY);
    assert(!snapshot.estimated_position_valid);
}

int main(void)
{
    test_maps_msl_position_velocity_and_heading();
    test_invalid_readiness_clears_previous_validity();
    return 0;
}
