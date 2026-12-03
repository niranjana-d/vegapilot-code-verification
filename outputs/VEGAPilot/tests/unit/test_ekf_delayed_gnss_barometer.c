#include <assert.h>
#include <math.h>
#include <string.h>

#include "barometer_ekf_binding.h"
#include "gnss_ekf_binding.h"

static vp_ekf_config_t make_ekf_config(void)
{
    vp_ekf_config_t config;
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
    config.maximum_imu_angular_rate_rad_s = 1000.0f;
    config.maximum_imu_specific_force_m_s2 = 1000.0f;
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
    }
    return config;
}

static void initialize_fixture(
    vp_ekf_t *ekf,
    vp_ekf_history_t *history,
    vp_ekf_history_entry_t history_entries[4])
{
    vp_ekf_config_t config = make_ekf_config();
    vp_ekf_nominal_state_t initial;
    vp_imu_sample_t imu;
    vp_ekf_history_event_t prior_event = {0};
    float initial_covariance[VP_EKF_ERROR_STATE_SIZE];
    uint32_t i;
    memset(&initial, 0, sizeof(initial));
    initial.attitude_body_to_ned.w = 1.0f;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        initial_covariance[i] = 1.0f;
    }
    assert(vp_ekf_initialize(&config, &initial, initial_covariance, 0U, ekf) ==
           VP_RESULT_OK);
    memset(history_entries, 0, 4U * sizeof(history_entries[0]));
    assert(vp_ekf_history_init(history, history_entries, 4U) == VP_RESULT_OK);
    assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);

    memset(&imu, 0, sizeof(imu));
    imu.header.sample_time_us = 10000U;
    imu.header.timestamp_valid = true;
    imu.valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    imu.acceleration_body_frd_m_s2.z = -9.80665f;
    assert(vp_ekf_predict_imu(ekf, &imu) == VP_RESULT_OK);
    assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);
    assert(vp_ekf_update_down_position_ned(ekf, 10000U, 0.0f, 1.0f) ==
           VP_RESULT_OK);
    prior_event.type = VP_EKF_HISTORY_EVENT_DOWN_POSITION;
    prior_event.scalar_measurement = 0.0f;
    prior_event.scalar_variance = 1.0f;
    assert(vp_ekf_history_append_event(history, 10000U, &prior_event) ==
           VP_RESULT_OK);
    assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);

    imu.header.sample_time_us = 20000U;
    assert(vp_ekf_predict_imu(ekf, &imu) == VP_RESULT_OK);
    assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);
}

static void initialize_navigation(vp_navigation_t *navigation)
{
    const vp_navigation_config_t config = {10000.0};
    const vp_geodetic_position_t home = {
        37.0, -122.0, 100.0f, VP_ALTITUDE_REFERENCE_MSL
    };
    const vp_navigation_home_eligibility_t eligible = {
        true, true, true, true
    };
    assert(vp_navigation_init(navigation, &config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(navigation, &home, &eligible) ==
           VP_RESULT_OK);
}

static vp_sensor_health_snapshot_t make_baro_health(void)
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

static vp_sensor_health_snapshot_t make_gnss_health(uint32_t fields)
{
    vp_sensor_health_snapshot_t health;
    memset(&health, 0, sizeof(health));
    health.status = VP_SENSOR_HEALTH_HEALTHY;
    health.last_result = VP_RESULT_OK;
    health.has_sample = true;
    health.sample_time_us = 10000U;
    health.sample_age_us = 100U;
    health.last_valid_fields = fields;
    return health;
}

static void test_delayed_barometer_replays_and_rejects_atomically(void)
{
    vp_ekf_t ekf;
    vp_ekf_t scratch;
    vp_ekf_t ekf_before;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t history_entries[4];
    vp_ekf_history_entry_t history_before[4];
    vp_ekf_history_entry_t staging_entries[4];
    vp_ekf_history_snapshot_t snapshot;
    vp_navigation_t navigation;
    vp_barometer_ekf_binding_t binding;
    vp_barometer_ekf_binding_output_t output;
    vp_barometer_sample_t sample;
    vp_sensor_health_snapshot_t health = make_baro_health();
    const vp_barometer_ekf_binding_config_t config = {
        0.25f, 1000U, 1000.0f
    };

    initialize_fixture(&ekf, &history, history_entries);
    initialize_navigation(&navigation);
    assert(vp_barometer_ekf_binding_init(&binding, &config) == VP_RESULT_OK);
    memset(&sample, 0, sizeof(sample));
    sample.header.sample_time_us = 10000U;
    sample.header.timestamp_valid = true;
    sample.valid_fields = VP_BAROMETER_HAS_ALTITUDE;
    sample.altitude_m = 103.0f;
    sample.altitude_reference = VP_ALTITUDE_REFERENCE_MSL;

    assert(vp_barometer_ekf_binding_apply_delayed(
               &binding, &navigation, &sample, &health, &history, &ekf,
               &scratch, staging_entries, 4U, &output) == VP_RESULT_OK);
    assert(output.applied);
    assert(fabsf(output.down_position_m + 3.0f) < 0.0001f);
    assert(ekf.last_imu_time_us == 20000U);
    assert(vp_ekf_history_get(&history, 10000U, &snapshot) == VP_RESULT_OK);
    assert(snapshot.event_count == 2U);
    assert(snapshot.events[0].type == VP_EKF_HISTORY_EVENT_DOWN_POSITION);

    memcpy(&ekf_before, &ekf, sizeof(ekf));
    memcpy(history_before, history_entries, sizeof(history_before));
    sample.altitude_m = 500.0f;
    assert(vp_barometer_ekf_binding_apply_delayed(
               &binding, &navigation, &sample, &health, &history, &ekf,
               &scratch, staging_entries, 4U, &output) ==
           VP_RESULT_DATA_INVALID);
    assert(!output.applied);
    assert(memcmp(&ekf, &ekf_before, sizeof(ekf)) == 0);
    assert(memcmp(history_entries, history_before, sizeof(history_before)) ==
           0);
}

static vp_gnss_sample_t make_gnss_sample(void)
{
    vp_gnss_sample_t sample;
    memset(&sample, 0, sizeof(sample));
    sample.header.sample_time_us = 10000U;
    sample.header.timestamp_valid = true;
    sample.valid_fields = VP_GNSS_HAS_POSITION | VP_GNSS_HAS_ALTITUDE |
                          VP_GNSS_HAS_FIX | VP_GNSS_HAS_VELOCITY_NED;
    sample.latitude_deg = 37.00001;
    sample.longitude_deg = -122.0;
    sample.altitude_m = 101.0f;
    sample.altitude_reference = VP_ALTITUDE_REFERENCE_MSL;
    sample.fix = VP_GNSS_FIX_3D;
    sample.velocity_ned_m_s.x = 1.0f;
    sample.velocity_ned_m_s.y = -0.5f;
    sample.velocity_ned_m_s.z = 0.2f;
    return sample;
}

static void test_delayed_gnss_replays_position_and_velocity_as_one_event(void)
{
    vp_ekf_t ekf;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t history_entries[4];
    vp_ekf_history_entry_t staging_entries[4];
    vp_ekf_history_snapshot_t snapshot;
    vp_navigation_t navigation;
    vp_gnss_ekf_binding_t binding;
    vp_gnss_ekf_binding_output_t output;
    vp_gnss_sample_t sample = make_gnss_sample();
    const uint32_t health_fields = VP_GNSS_HAS_POSITION |
                                   VP_GNSS_HAS_ALTITUDE | VP_GNSS_HAS_FIX |
                                   VP_GNSS_HAS_VELOCITY_NED;
    vp_sensor_health_snapshot_t health = make_gnss_health(health_fields);
    const vp_gnss_ekf_binding_config_t config = {
        {25.0f, 25.0f, 25.0f},
        {25.0f, 25.0f, 25.0f},
        1000U,
        10.0f,
        10.0f,
        true
    };

    initialize_fixture(&ekf, &history, history_entries);
    initialize_navigation(&navigation);
    assert(vp_gnss_ekf_binding_init(&binding, &config) == VP_RESULT_OK);
    assert(vp_gnss_ekf_binding_apply_delayed(
               &binding, &navigation, &sample, &health, &history, &ekf,
               staging_entries, 4U, &output) == VP_RESULT_OK);
    assert(output.position_applied);
    assert(output.velocity_applied);
    assert(output.accuracy_fallback_used);
    assert(output.position_ned_m.x > 1.0f && output.position_ned_m.x < 1.3f);
    assert(ekf.last_imu_time_us == 20000U);
    assert(vp_ekf_history_get(&history, 10000U, &snapshot) == VP_RESULT_OK);
    assert(snapshot.event_count == 2U);
    assert(snapshot.events[0].type ==
           VP_EKF_HISTORY_EVENT_GNSS_POSITION_VELOCITY);
    assert(snapshot.events[0].has_secondary_measurement);
}

static void test_delayed_gnss_velocity_gate_failure_rolls_back_position(void)
{
    vp_ekf_t ekf;
    vp_ekf_t ekf_before;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t history_entries[4];
    vp_ekf_history_entry_t history_before[4];
    vp_ekf_history_entry_t staging_entries[4];
    vp_navigation_t navigation;
    vp_gnss_ekf_binding_t binding;
    vp_gnss_ekf_binding_output_t output;
    vp_gnss_sample_t sample = make_gnss_sample();
    const uint32_t health_fields = VP_GNSS_HAS_POSITION |
                                   VP_GNSS_HAS_ALTITUDE | VP_GNSS_HAS_FIX |
                                   VP_GNSS_HAS_VELOCITY_NED;
    vp_sensor_health_snapshot_t health = make_gnss_health(health_fields);
    const vp_gnss_ekf_binding_config_t config = {
        {25.0f, 25.0f, 25.0f},
        {0.001f, 0.001f, 0.001f},
        1000U,
        10.0f,
        10.0f,
        true
    };

    initialize_fixture(&ekf, &history, history_entries);
    initialize_navigation(&navigation);
    assert(vp_gnss_ekf_binding_init(&binding, &config) == VP_RESULT_OK);
    sample.velocity_ned_m_s.x = 100.0f;
    memcpy(&ekf_before, &ekf, sizeof(ekf));
    memcpy(history_before, history_entries, sizeof(history_before));
    assert(vp_gnss_ekf_binding_apply_delayed(
               &binding, &navigation, &sample, &health, &history, &ekf,
               staging_entries, 4U, &output) == VP_RESULT_DATA_INVALID);
    assert(!output.position_applied && !output.velocity_applied);
    assert(memcmp(&ekf, &ekf_before, sizeof(ekf)) == 0);
    assert(memcmp(history_entries, history_before, sizeof(history_before)) ==
           0);
}

int main(void)
{
    test_delayed_barometer_replays_and_rejects_atomically();
    test_delayed_gnss_replays_position_and_velocity_as_one_event();
    test_delayed_gnss_velocity_gate_failure_rolls_back_position();
    return 0;
}
