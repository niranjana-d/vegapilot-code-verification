#include <assert.h>
#include <math.h>
#include <string.h>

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
    }
    return config;
}

static void initialize_ekf(vp_ekf_t *ekf)
{
    const vp_ekf_config_t config = make_ekf_config();
    vp_ekf_nominal_state_t initial;
    float covariance[VP_EKF_ERROR_STATE_SIZE];
    uint32_t i;
    memset(&initial, 0, sizeof(initial));
    initial.attitude_body_to_ned.w = 1.0f;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        covariance[i] = 1.0f;
    }
    assert(vp_ekf_initialize(&config, &initial, covariance, 10000U, ekf) ==
           VP_RESULT_OK);
}

static void initialize_navigation(vp_navigation_t *navigation)
{
    const vp_navigation_config_t config = {10000.0};
    const vp_geodetic_position_t home = {
        37.0, -122.0, 10.0f, VP_ALTITUDE_REFERENCE_WGS84_ELLIPSOID
    };
    const vp_navigation_home_eligibility_t eligible = {true, true, true, true};
    assert(vp_navigation_init(navigation, &config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(navigation, &home, &eligible) ==
           VP_RESULT_OK);
}

static vp_gnss_sample_t make_sample(void)
{
    vp_gnss_sample_t sample;
    memset(&sample, 0, sizeof(sample));
    sample.header.sample_time_us = 10000U;
    sample.header.timestamp_valid = true;
    sample.valid_fields = VP_GNSS_HAS_POSITION | VP_GNSS_HAS_ALTITUDE |
                          VP_GNSS_HAS_FIX |
                          VP_GNSS_HAS_HORIZONTAL_ACCURACY |
                          VP_GNSS_HAS_VERTICAL_ACCURACY;
    sample.latitude_deg = 37.0;
    sample.longitude_deg = -122.0;
    sample.altitude_m = 10.0f;
    sample.altitude_reference = VP_ALTITUDE_REFERENCE_WGS84_ELLIPSOID;
    sample.fix = VP_GNSS_FIX_3D;
    sample.horizontal_accuracy_m = 0.8f;
    sample.vertical_accuracy_m = 1.2f;
    return sample;
}

static vp_sensor_health_snapshot_t make_health(
    const vp_gnss_sample_t *sample)
{
    vp_sensor_health_snapshot_t health;
    memset(&health, 0, sizeof(health));
    health.status = VP_SENSOR_HEALTH_HEALTHY;
    health.last_result = VP_RESULT_OK;
    health.has_sample = true;
    health.sample_time_us = sample->header.sample_time_us;
    health.sample_age_us = 100U;
    health.last_valid_fields = sample->valid_fields;
    return health;
}

static void test_position_and_optional_velocity_update(void)
{
    vp_navigation_t navigation;
    vp_ekf_t ekf;
    vp_gnss_ekf_binding_t binding;
    vp_gnss_ekf_binding_output_t output;
    const vp_gnss_ekf_binding_config_t config = {
        {0.25f, 0.25f, 0.25f}, {0.25f, 0.25f, 0.25f}, 50000U, 5.0f, 8.0f,
        false
    };
    vp_gnss_sample_t sample = make_sample();
    vp_sensor_health_snapshot_t health;
    initialize_navigation(&navigation);
    initialize_ekf(&ekf);
    assert(vp_gnss_ekf_binding_init(&binding, &config) == VP_RESULT_OK);
    sample.valid_fields |= VP_GNSS_HAS_VELOCITY_NED;
    sample.velocity_ned_m_s = (vp_vec3f_t){1.0f, -0.5f, 0.25f};
    health = make_health(&sample);
    health.sample_time_us++;
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_DATA_INVALID);
    health.sample_time_us = sample.header.sample_time_us;
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_OK);
    assert(output.position_applied && output.velocity_applied);
    assert(fabsf(output.position_ned_m.x) < 0.001f);
    assert(fabsf(ekf.nominal.velocity_ned_m_s.x - 0.8f) < 0.001f);

    sample = make_sample();
    health = make_health(&sample);
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_OK);
    assert(output.position_applied && !output.velocity_applied);
}

static void test_epoch_datum_and_fix_rejection_do_not_mutate_ekf(void)
{
    vp_navigation_t navigation;
    vp_ekf_t ekf;
    vp_ekf_t before;
    vp_gnss_ekf_binding_t binding;
    vp_gnss_ekf_binding_output_t output;
    const vp_gnss_ekf_binding_config_t config = {
        {0.25f, 0.25f, 0.25f}, {0.25f, 0.25f, 0.25f}, 50000U, 5.0f, 8.0f,
        false
    };
    vp_gnss_sample_t sample = make_sample();
    vp_sensor_health_snapshot_t health;
    initialize_navigation(&navigation);
    initialize_ekf(&ekf);
    assert(vp_gnss_ekf_binding_init(&binding, &config) == VP_RESULT_OK);

    before = ekf;
    sample.header.sample_time_us++;
    health = make_health(&sample);
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_DATA_INVALID);
    assert(ekf.last_imu_time_us == before.last_imu_time_us);
    assert(ekf.nominal.position_ned_m.x == before.nominal.position_ned_m.x);
    sample = make_sample();
    sample.altitude_reference = VP_ALTITUDE_REFERENCE_MSL;
    health = make_health(&sample);
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_DATA_INVALID);
    sample = make_sample();
    sample.fix = VP_GNSS_FIX_2D;
    health = make_health(&sample);
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_DATA_INVALID);
    assert(ekf.nominal.position_ned_m.x == before.nominal.position_ned_m.x);
}

static void test_velocity_rejection_rolls_back_position(void)
{
    vp_navigation_t navigation;
    vp_ekf_t ekf;
    vp_gnss_ekf_binding_t binding;
    vp_gnss_ekf_binding_output_t output;
    const vp_gnss_ekf_binding_config_t config = {
        {0.25f, 0.25f, 0.25f}, {0.0001f, 0.0001f, 0.0001f}, 50000U,
        5.0f, 8.0f, false
    };
    vp_gnss_sample_t sample = make_sample();
    vp_sensor_health_snapshot_t health;
    initialize_navigation(&navigation);
    initialize_ekf(&ekf);
    assert(vp_gnss_ekf_binding_init(&binding, &config) == VP_RESULT_OK);
    sample.valid_fields |= VP_GNSS_HAS_VELOCITY_NED;
    sample.velocity_ned_m_s.x = 100.0f;
    health = make_health(&sample);
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_DATA_INVALID);
    assert(!output.position_applied && !output.velocity_applied);
    assert(ekf.nominal.position_ned_m.x == 0.0f);
    assert(ekf.rejected_gnss_position_updates == 0U);
    assert(ekf.rejected_gnss_velocity_updates == 0U);
}

static void test_unhealthy_or_stale_gnss_is_not_fused(void)
{
    vp_navigation_t navigation;
    vp_ekf_t ekf;
    vp_gnss_ekf_binding_t binding;
    vp_gnss_ekf_binding_output_t output;
    const vp_gnss_ekf_binding_config_t config = {
        {0.25f, 0.25f, 0.25f}, {0.25f, 0.25f, 0.25f}, 1000U, 5.0f, 8.0f,
        false
    };
    vp_gnss_sample_t sample = make_sample();
    vp_sensor_health_snapshot_t health = make_health(&sample);
    initialize_navigation(&navigation);
    initialize_ekf(&ekf);
    assert(vp_gnss_ekf_binding_init(&binding, &config) == VP_RESULT_OK);

    health.status = VP_SENSOR_HEALTH_STALE;
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_NOT_READY);
    health.status = VP_SENSOR_HEALTH_HEALTHY;
    health.sample_age_us = 1001U;
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_NOT_READY);
    health.sample_age_us = 100U;
    sample.valid_fields &= ~VP_GNSS_HAS_HORIZONTAL_ACCURACY;
    health = make_health(&sample);
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_DATA_INVALID);
    sample = make_sample();
    health = make_health(&sample);
    health.last_valid_fields = VP_GNSS_HAS_POSITION | VP_GNSS_HAS_FIX;
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_DATA_INVALID);
    health = make_health(&sample);
    sample.horizontal_accuracy_m = 6.0f;
    health.last_valid_fields = sample.valid_fields;
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_NOT_READY);
    sample.horizontal_accuracy_m = 0.0f;
    health = make_health(&sample);
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_DATA_INVALID);
    sample = make_sample();
    sample.vertical_accuracy_m = 9.0f;
    health = make_health(&sample);
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_NOT_READY);
    assert(ekf.nominal.position_ned_m.x == 0.0f);
}

static void test_explicit_accuracy_fallback(void)
{
    vp_navigation_t navigation;
    vp_ekf_t ekf;
    vp_gnss_ekf_binding_t binding;
    vp_gnss_ekf_binding_output_t output;
    const vp_gnss_ekf_binding_config_t config = {
        {0.5f, 0.5f, 0.75f}, {0.25f, 0.25f, 0.25f}, 1000U, 5.0f, 8.0f,
        true
    };
    vp_gnss_sample_t sample = make_sample();
    vp_sensor_health_snapshot_t health;
    sample.valid_fields &= ~(VP_GNSS_HAS_HORIZONTAL_ACCURACY |
                             VP_GNSS_HAS_VERTICAL_ACCURACY);
    sample.horizontal_accuracy_m = 0.0f;
    sample.vertical_accuracy_m = 0.0f;
    health = make_health(&sample);
    initialize_navigation(&navigation);
    initialize_ekf(&ekf);
    assert(vp_gnss_ekf_binding_init(&binding, &config) == VP_RESULT_OK);
    assert(vp_gnss_ekf_binding_apply(&binding, &navigation, &sample, &health,
                                    &ekf, &output) == VP_RESULT_OK);
    assert(output.position_applied && output.accuracy_fallback_used);
    assert(ekf.covariance[0][0] < 1.0f);
}

static void test_recorded_current_fix_journals_paired_updates(void)
{
    vp_navigation_t navigation;
    vp_ekf_t ekf;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t history_entries[1];
    vp_ekf_history_entry_t staging_entry;
    vp_ekf_history_snapshot_t snapshot;
    vp_gnss_ekf_binding_t binding;
    vp_gnss_ekf_binding_output_t output;
    const vp_gnss_ekf_binding_config_t config = {
        {0.25f, 0.25f, 0.25f}, {0.25f, 0.25f, 0.25f}, 50000U, 5.0f, 8.0f,
        false
    };
    vp_gnss_sample_t sample = make_sample();
    vp_sensor_health_snapshot_t health;
    sample.valid_fields |= VP_GNSS_HAS_VELOCITY_NED;
    sample.velocity_ned_m_s = (vp_vec3f_t){1.0f, -0.5f, 0.25f};
    health = make_health(&sample);
    initialize_navigation(&navigation);
    initialize_ekf(&ekf);
    assert(vp_ekf_history_init(&history, history_entries, 1U) == VP_RESULT_OK);
    assert(vp_ekf_history_record(&history, &ekf) == VP_RESULT_OK);
    assert(vp_gnss_ekf_binding_init(&binding, &config) == VP_RESULT_OK);
    assert(vp_gnss_ekf_binding_apply_recorded(
               &binding, &navigation, &sample, &health, &history, &ekf,
               &staging_entry, &output) == VP_RESULT_OK);
    assert(output.position_applied && output.velocity_applied);
    assert(vp_ekf_history_get(&history, sample.header.sample_time_us,
                              &snapshot) == VP_RESULT_OK);
    assert(snapshot.event_count == 1U);
    assert(snapshot.events[0].type ==
           VP_EKF_HISTORY_EVENT_GNSS_POSITION_VELOCITY);
    assert(snapshot.events[0].has_secondary_measurement);
}

int main(void)
{
    test_position_and_optional_velocity_update();
    test_epoch_datum_and_fix_rejection_do_not_mutate_ekf();
    test_velocity_rejection_rolls_back_position();
    test_unhealthy_or_stale_gnss_is_not_fused();
    test_explicit_accuracy_fallback();
    test_recorded_current_fix_journals_paired_updates();
    return 0;
}
