#include <assert.h>
#include <math.h>
#include <string.h>

#include "barometer_ekf_binding.h"

static void initialize_ekf(vp_ekf_t *ekf)
{
    vp_ekf_config_t config;
    vp_ekf_nominal_state_t initial;
    float covariance[VP_EKF_ERROR_STATE_SIZE];
    uint32_t i;
    memset(&config, 0, sizeof(config));
    config.gravity_m_s2 = 9.80665f;
    config.maximum_imu_dt_us = 20000U;
    config.gyro_noise_variance = 0.001f;
    config.accel_noise_variance = 0.01f;
    config.gyro_bias_walk_variance = 0.00001f;
    config.accel_bias_walk_variance = 0.0001f;
    config.minimum_quaternion_norm = 0.001f;
    config.maximum_covariance_asymmetry = 0.01f;
    config.maximum_imu_angular_rate_rad_s = 1000000.0f;
    config.maximum_imu_specific_force_m_s2 = 1000000.0f;
    config.maximum_gnss_position_innovation_squared = 25.0f;
    config.maximum_gnss_velocity_innovation_squared = 25.0f;
    config.maximum_baro_altitude_innovation_squared = 25.0f;
    config.maximum_stationary_velocity_innovation_squared = 25.0f;
    config.maximum_compass_yaw_innovation_squared = 25.0f;
    config.maximum_position_norm_m = 1000000.0f;
    config.maximum_velocity_norm_m_s = 10000.0f;
    config.maximum_gyro_bias_norm_rad_s = 1000.0f;
    config.maximum_accel_bias_norm_m_s2 = 10000.0f;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        config.maximum_covariance_diagonal[i] = 1000.0f;
        covariance[i] = 1.0f;
    }
    memset(&initial, 0, sizeof(initial));
    initial.attitude_body_to_ned.w = 1.0f;
    assert(vp_ekf_initialize(&config, &initial, covariance, 10000U, ekf) ==
           VP_RESULT_OK);
}

static void initialize_navigation(vp_navigation_t *navigation)
{
    const vp_navigation_config_t config = {10000.0};
    const vp_geodetic_position_t home = {
        37.0, -122.0, 100.0f, VP_ALTITUDE_REFERENCE_MSL
    };
    const vp_navigation_home_eligibility_t eligible = {true, true, true, true};
    assert(vp_navigation_init(navigation, &config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(navigation, &home, &eligible) ==
           VP_RESULT_OK);
}

static vp_barometer_sample_t make_sample(void)
{
    vp_barometer_sample_t sample;
    memset(&sample, 0, sizeof(sample));
    sample.header.sample_time_us = 10000U;
    sample.header.timestamp_valid = true;
    sample.valid_fields = VP_BAROMETER_HAS_ALTITUDE;
    sample.altitude_m = 103.0f;
    sample.altitude_reference = VP_ALTITUDE_REFERENCE_MSL;
    return sample;
}

static vp_sensor_health_snapshot_t make_health(void)
{
    vp_sensor_health_snapshot_t health;
    memset(&health, 0, sizeof(health));
    health.status = VP_SENSOR_HEALTH_HEALTHY;
    health.last_result = VP_RESULT_OK;
    health.has_sample = true;
    health.sample_time_us = 10000U;
    health.sample_age_us = 100U;
    health.last_valid_fields = VP_BAROMETER_HAS_ALTITUDE;
    return health;
}

static void test_fuses_matching_datum_vertical_measurement(void)
{
    vp_navigation_t navigation;
    vp_ekf_t ekf;
    vp_barometer_ekf_binding_t binding;
    vp_barometer_ekf_binding_output_t output;
    const vp_barometer_ekf_binding_config_t config = {0.25f, 1000U, 1000.0f};
    vp_barometer_sample_t sample = make_sample();
    vp_sensor_health_snapshot_t health = make_health();
    initialize_navigation(&navigation);
    initialize_ekf(&ekf);
    assert(vp_barometer_ekf_binding_init(&binding, &config) == VP_RESULT_OK);
    assert(vp_barometer_ekf_binding_apply(&binding, &navigation, &sample,
                                         &health, &ekf, &output) ==
           VP_RESULT_OK);
    assert(output.applied);
    assert(fabsf(output.down_position_m + 3.0f) < 0.0001f);
    assert(fabsf(ekf.nominal.position_ned_m.z + 2.4f) < 0.001f);
    assert(fabsf(ekf.nominal.position_ned_m.x) < 0.0001f);
    assert(fabsf(ekf.nominal.position_ned_m.y) < 0.0001f);
}

static void test_rejects_unhealthy_mismatched_and_incompatible_samples(void)
{
    vp_navigation_t navigation;
    vp_ekf_t ekf;
    vp_barometer_ekf_binding_t binding;
    vp_barometer_ekf_binding_output_t output;
    const vp_barometer_ekf_binding_config_t config = {0.25f, 1000U, 1000.0f};
    vp_barometer_sample_t sample = make_sample();
    vp_sensor_health_snapshot_t health = make_health();
    initialize_navigation(&navigation);
    initialize_ekf(&ekf);
    assert(vp_barometer_ekf_binding_init(&binding, &config) == VP_RESULT_OK);

    health.status = VP_SENSOR_HEALTH_STALE;
    assert(vp_barometer_ekf_binding_apply(&binding, &navigation, &sample,
                                         &health, &ekf, &output) ==
           VP_RESULT_NOT_READY);
    health = make_health();
    health.sample_time_us++;
    assert(vp_barometer_ekf_binding_apply(&binding, &navigation, &sample,
                                         &health, &ekf, &output) ==
           VP_RESULT_DATA_INVALID);
    health = make_health();
    sample.altitude_reference = VP_ALTITUDE_REFERENCE_WGS84_ELLIPSOID;
    assert(vp_barometer_ekf_binding_apply(&binding, &navigation, &sample,
                                         &health, &ekf, &output) ==
           VP_RESULT_DATA_INVALID);
    assert(ekf.nominal.position_ned_m.z == 0.0f);
}

static void test_rejects_old_epoch_and_impossible_altitude(void)
{
    vp_navigation_t navigation;
    vp_ekf_t ekf;
    vp_barometer_ekf_binding_t binding;
    vp_barometer_ekf_binding_output_t output;
    const vp_barometer_ekf_binding_config_t config = {0.25f, 1000U, 1000.0f};
    vp_barometer_sample_t sample = make_sample();
    vp_sensor_health_snapshot_t health = make_health();
    initialize_navigation(&navigation);
    initialize_ekf(&ekf);
    assert(vp_barometer_ekf_binding_init(&binding, &config) == VP_RESULT_OK);
    sample.header.sample_time_us++;
    health.sample_time_us++;
    assert(vp_barometer_ekf_binding_apply(&binding, &navigation, &sample,
                                         &health, &ekf, &output) ==
           VP_RESULT_DATA_INVALID);
    sample = make_sample();
    health = make_health();
    sample.altitude_m = 1001.0f;
    assert(vp_barometer_ekf_binding_apply(&binding, &navigation, &sample,
                                         &health, &ekf, &output) ==
           VP_RESULT_DATA_INVALID);
    assert(ekf.nominal.position_ned_m.z == 0.0f);
}

static void test_recorded_current_altitude_updates_checkpoint_and_journal(void)
{
    vp_navigation_t navigation;
    vp_ekf_t ekf;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t history_entries[1];
    vp_ekf_history_entry_t staging_entry;
    vp_ekf_history_snapshot_t snapshot;
    vp_barometer_ekf_binding_t binding;
    vp_barometer_ekf_binding_output_t output;
    const vp_barometer_ekf_binding_config_t config = {0.25f, 1000U, 1000.0f};
    vp_barometer_sample_t sample = make_sample();
    vp_sensor_health_snapshot_t health = make_health();
    initialize_navigation(&navigation);
    initialize_ekf(&ekf);
    assert(vp_ekf_history_init(&history, history_entries, 1U) == VP_RESULT_OK);
    assert(vp_ekf_history_record(&history, &ekf) == VP_RESULT_OK);
    assert(vp_barometer_ekf_binding_init(&binding, &config) == VP_RESULT_OK);
    assert(vp_barometer_ekf_binding_apply_recorded(
               &binding, &navigation, &sample, &health, &history, &ekf,
               &staging_entry, &output) == VP_RESULT_OK);
    assert(output.applied);
    assert(fabsf(output.down_position_m + 3.0f) < 0.0001f);
    assert(vp_ekf_history_get(&history, sample.header.sample_time_us,
                              &snapshot) == VP_RESULT_OK);
    assert(snapshot.event_count == 1U);
    assert(snapshot.events[0].type == VP_EKF_HISTORY_EVENT_DOWN_POSITION);
    assert(snapshot.output.nominal.position_ned_m.z ==
           ekf.nominal.position_ned_m.z);
}

int main(void)
{
    test_fuses_matching_datum_vertical_measurement();
    test_rejects_unhealthy_mismatched_and_incompatible_samples();
    test_rejects_old_epoch_and_impossible_altitude();
    test_recorded_current_altitude_updates_checkpoint_and_journal();
    return 0;
}
