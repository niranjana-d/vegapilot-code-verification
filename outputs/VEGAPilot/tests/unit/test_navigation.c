#include <assert.h>
#include <math.h>

#include "navigation.h"

static void test_home_capture_and_local_conversion(void)
{
    vp_navigation_t navigation;
    const vp_navigation_config_t config = {5000.0};
    const vp_navigation_home_eligibility_t eligible = {true, true, true, true};
    const vp_geodetic_position_t home = {
        12.0, 77.0, 100.0f, VP_ALTITUDE_REFERENCE_MSL};
    const vp_geodetic_position_t target = {
        12.001, 77.0, 100.0f, VP_ALTITUDE_REFERENCE_MSL};
    vp_vec3f_t ned;
    float distance;
    float bearing;
    float down;

    assert(vp_navigation_init(&navigation, &config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(&navigation, &home, &eligible) ==
           VP_RESULT_OK);
    assert(vp_navigation_capture_home(&navigation, &home, &eligible) ==
           VP_RESULT_NOT_READY);
    assert(vp_navigation_geodetic_to_ned(&navigation, &target, &ned) ==
           VP_RESULT_OK);
    assert(vp_navigation_altitude_to_down(
               &navigation, 103.0f, VP_ALTITUDE_REFERENCE_MSL, &down) ==
           VP_RESULT_OK);
    assert(fabsf(down + 3.0f) < 0.0001f);
    assert(vp_navigation_altitude_to_down(
               &navigation, 4.0f, VP_ALTITUDE_REFERENCE_HOME_RELATIVE,
               &down) == VP_RESULT_OK);
    assert(fabsf(down + 4.0f) < 0.0001f);
    assert(vp_navigation_altitude_to_down(
               &navigation, 103.0f,
               VP_ALTITUDE_REFERENCE_WGS84_ELLIPSOID, &down) ==
           VP_RESULT_DATA_INVALID);
    assert(ned.x > 100.0f && ned.x < 120.0f);
    assert(fabsf(ned.y) < 0.1f && fabsf(ned.z) < 0.1f);
    assert(vp_navigation_horizontal_range_bearing(&ned, &distance, &bearing) ==
           VP_RESULT_OK);
    assert(fabsf(distance - ned.x) < 0.1f);
    assert(bearing < 0.01f || bearing > 6.27f);
    assert(vp_navigation_clear_home(&navigation, false) == VP_RESULT_NOT_READY);
    assert(vp_navigation_clear_home(&navigation, true) == VP_RESULT_OK);
}

static void test_reference_and_eligibility_guards(void)
{
    vp_navigation_t navigation;
    const vp_navigation_config_t config = {1000.0};
    vp_navigation_home_eligibility_t eligibility = {true, true, true, false};
    const vp_geodetic_position_t home = {
        0.0, 0.0, 0.0f, VP_ALTITUDE_REFERENCE_MSL};
    vp_geodetic_position_t target = {
        0.0, 0.0, 0.0f, VP_ALTITUDE_REFERENCE_WGS84_ELLIPSOID};
    vp_vec3f_t ned;
    assert(vp_navigation_init(&navigation, &config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(&navigation, &home, &eligibility) ==
           VP_RESULT_NOT_READY);
    eligibility.stationary_or_safe_to_set_home = true;
    assert(vp_navigation_capture_home(&navigation, &home, &eligibility) ==
           VP_RESULT_OK);
    assert(vp_navigation_geodetic_to_ned(&navigation, &target, &ned) ==
           VP_RESULT_DATA_INVALID);
    target.altitude_reference = VP_ALTITUDE_REFERENCE_HOME_RELATIVE;
    assert(vp_navigation_geodetic_to_ned(&navigation, &target, &ned) ==
           VP_RESULT_OK);
}

static void test_local_to_geodetic_round_trip(void)
{
    vp_navigation_t navigation;
    const vp_navigation_config_t config = {5000.0};
    const vp_navigation_home_eligibility_t eligible = {true, true, true, true};
    const vp_geodetic_position_t home = {
        12.0, 77.0, 100.0f, VP_ALTITUDE_REFERENCE_MSL};
    const vp_geodetic_position_t target = {
        12.001, 77.002, 105.0f, VP_ALTITUDE_REFERENCE_MSL};
    vp_geodetic_position_t recovered;
    vp_vec3f_t original_ned;
    vp_vec3f_t recovered_ned;

    assert(vp_navigation_init(&navigation, &config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(&navigation, &home, &eligible) ==
           VP_RESULT_OK);
    assert(vp_navigation_geodetic_to_ned(&navigation, &target, &original_ned) ==
           VP_RESULT_OK);
    assert(vp_navigation_ned_to_geodetic(&navigation, &original_ned, &recovered) ==
           VP_RESULT_OK);
    assert(fabs(recovered.latitude_deg - target.latitude_deg) < 1.0e-6);
    assert(fabs(recovered.longitude_deg - target.longitude_deg) < 1.0e-6);
    assert(fabsf(recovered.altitude_m - target.altitude_m) < 1.0e-5f);
    assert(recovered.altitude_reference == VP_ALTITUDE_REFERENCE_MSL);
    assert(vp_navigation_geodetic_to_ned(&navigation, &recovered,
                                         &recovered_ned) == VP_RESULT_OK);
    assert(fabsf(recovered_ned.x - original_ned.x) < 0.01f);
    assert(fabsf(recovered_ned.y - original_ned.y) < 0.01f);
    assert(fabsf(recovered_ned.z - original_ned.z) < 1.0e-5f);
}

static void test_local_to_geodetic_rejects_out_of_radius_without_write(void)
{
    vp_navigation_t navigation;
    const vp_navigation_config_t config = {100.0};
    const vp_navigation_home_eligibility_t eligible = {true, true, true, true};
    const vp_geodetic_position_t home = {
        12.0, 77.0, 100.0f, VP_ALTITUDE_REFERENCE_MSL};
    const vp_vec3f_t outside = {101.0f, 0.0f, 0.0f};
    vp_geodetic_position_t output = {1.0, 2.0, 3.0f,
                                     VP_ALTITUDE_REFERENCE_WGS84_ELLIPSOID};

    assert(vp_navigation_init(&navigation, &config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(&navigation, &home, &eligible) ==
           VP_RESULT_OK);
    assert(vp_navigation_ned_to_geodetic(&navigation, &outside, &output) ==
           VP_RESULT_DATA_INVALID);
    assert(output.latitude_deg == 1.0);
    assert(output.longitude_deg == 2.0);
    assert(output.altitude_m == 3.0f);
    assert(output.altitude_reference == VP_ALTITUDE_REFERENCE_WGS84_ELLIPSOID);
}

int main(void)
{
    test_home_capture_and_local_conversion();
    test_reference_and_eligibility_guards();
    test_local_to_geodetic_round_trip();
    test_local_to_geodetic_rejects_out_of_radius_without_write();
    return 0;
}
