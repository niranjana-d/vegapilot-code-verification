#include <assert.h>
#include <string.h>

#include "ekf_history.h"

static vp_ekf_config_t make_config(void)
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

static vp_imu_sample_t make_imu(vp_time_us_t time_us)
{
    vp_imu_sample_t sample;
    memset(&sample, 0, sizeof(sample));
    sample.header.sample_time_us = time_us;
    sample.header.timestamp_valid = true;
    sample.valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    sample.acceleration_body_frd_m_s2.z = -9.80665f;
    return sample;
}

static void prepare_history(vp_ekf_t *ekf,
                            vp_ekf_history_t *history,
                            vp_ekf_history_entry_t *entries,
                            uint32_t capacity,
                            uint32_t prediction_count)
{
    vp_ekf_config_t config = make_config();
    vp_ekf_nominal_state_t initial;
    float initial_covariance[VP_EKF_ERROR_STATE_SIZE];
    uint32_t i;
    memset(&initial, 0, sizeof(initial));
    initial.attitude_body_to_ned.w = 1.0f;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        initial_covariance[i] = 1.0f;
    }
    memset(entries, 0, (size_t)capacity * sizeof(entries[0]));
    assert(vp_ekf_initialize(&config, &initial, initial_covariance, 0U, ekf) ==
           VP_RESULT_OK);
    assert(vp_ekf_history_init(history, entries, capacity) == VP_RESULT_OK);
    assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);
    for (i = 1U; i <= prediction_count; i++) {
        vp_imu_sample_t sample = make_imu((vp_time_us_t)i * 10000U);
        assert(vp_ekf_predict_imu(ekf, &sample) == VP_RESULT_OK);
        assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);
    }
}

static vp_ekf_history_event_t make_yaw_event(float yaw_rad)
{
    vp_ekf_history_event_t event;
    memset(&event, 0, sizeof(event));
    event.type = VP_EKF_HISTORY_EVENT_COMPASS_YAW;
    event.scalar_measurement = yaw_rad;
    event.scalar_variance = 0.1f;
    return event;
}

static void assert_replay_does_not_mutate(
    vp_ekf_history_t *history,
    vp_ekf_history_entry_t *entries,
    uint32_t capacity,
    vp_ekf_t *ekf,
    vp_ekf_t *scratch,
    vp_ekf_history_entry_t *staging,
    vp_time_us_t time_us,
    vp_result_t expected_result)
{
    vp_ekf_t ekf_before;
    vp_ekf_history_entry_t entries_before[VP_EKF_HISTORY_MAX_CAPACITY];
    vp_ekf_history_event_t event = make_yaw_event(0.0f);
    memcpy(&ekf_before, ekf, sizeof(ekf_before));
    memcpy(entries_before, entries,
           (size_t)capacity * sizeof(entries_before[0]));
    assert(vp_ekf_history_replay_event(history, time_us, &event, ekf, scratch,
                                       staging, capacity) == expected_result);
    assert(memcmp(ekf, &ekf_before, sizeof(ekf_before)) == 0);
    assert(memcmp(entries, entries_before,
                  (size_t)capacity * sizeof(entries_before[0])) == 0);
}

static void test_rejects_oldest_newest_and_missing_epochs(void)
{
    vp_ekf_t ekf;
    vp_ekf_t scratch;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t staging[4];
    prepare_history(&ekf, &history, entries, 4U, 3U);
    assert_replay_does_not_mutate(&history, entries, 4U, &ekf, &scratch,
                                  staging, 0U, VP_RESULT_NOT_READY);
    assert_replay_does_not_mutate(&history, entries, 4U, &ekf, &scratch,
                                  staging, 30000U, VP_RESULT_NOT_READY);
    assert_replay_does_not_mutate(&history, entries, 4U, &ekf, &scratch,
                                  staging, 25000U, VP_RESULT_NOT_READY);
}

static void test_rejects_truncated_journal_and_missing_imu(void)
{
    vp_ekf_t ekf;
    vp_ekf_t scratch;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t staging[4];
    prepare_history(&ekf, &history, entries, 4U, 3U);
    entries[2].events_truncated = true;
    assert_replay_does_not_mutate(&history, entries, 4U, &ekf, &scratch,
                                  staging, 10000U, VP_RESULT_NOT_READY);

    entries[2].events_truncated = false;
    entries[1].has_imu_sample = false;
    assert_replay_does_not_mutate(&history, entries, 4U, &ekf, &scratch,
                                  staging, 10000U, VP_RESULT_NOT_READY);
}

static void test_rejects_live_history_mismatch_and_small_staging(void)
{
    vp_ekf_t ekf;
    vp_ekf_t scratch;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t staging[4];
    vp_ekf_t ekf_before;
    vp_ekf_history_entry_t entries_before[4];
    vp_ekf_history_event_t event = make_yaw_event(0.0f);
    prepare_history(&ekf, &history, entries, 4U, 3U);
    memcpy(&ekf_before, &ekf, sizeof(ekf_before));
    memcpy(entries_before, entries, sizeof(entries_before));
    assert(vp_ekf_history_replay_event(&history, 10000U, &event, &ekf,
                                       &scratch, staging, 3U) ==
           VP_RESULT_NOT_READY);
    assert(memcmp(&ekf, &ekf_before, sizeof(ekf_before)) == 0);
    assert(memcmp(entries, entries_before, sizeof(entries_before)) == 0);
    ekf.nominal.position_ned_m.x += 0.1f;
    assert_replay_does_not_mutate(&history, entries, 4U, &ekf, &scratch,
                                  staging, 10000U, VP_RESULT_NOT_READY);
}

static void test_replay_repackages_ring_after_wraparound(void)
{
    vp_ekf_t ekf;
    vp_ekf_t scratch;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[3];
    vp_ekf_history_entry_t staging[3];
    vp_ekf_history_event_t event = make_yaw_event(0.2f);
    vp_time_us_t oldest_time;
    vp_time_us_t newest_time;
    vp_ekf_history_snapshot_t snapshot;
    prepare_history(&ekf, &history, entries, 3U, 3U);
    assert(history.count == 3U);
    assert(vp_ekf_history_get_bounds(&history, &oldest_time, &newest_time) ==
           VP_RESULT_OK);
    assert(oldest_time == 10000U && newest_time == 30000U);

    assert(vp_ekf_history_replay_event(&history, 20000U, &event, &ekf,
                                       &scratch, staging, 3U) == VP_RESULT_OK);
    assert(ekf.last_imu_time_us == 30000U);
    assert(vp_ekf_history_get_bounds(&history, &oldest_time, &newest_time) ==
           VP_RESULT_OK);
    assert(oldest_time == 10000U && newest_time == 30000U);
    assert(vp_ekf_history_get(&history, 20000U, &snapshot) == VP_RESULT_OK);
    assert(snapshot.event_count == 1U);
    assert(snapshot.events[0].type == VP_EKF_HISTORY_EVENT_COMPASS_YAW);
}

static void test_event_overflow_marks_history_unreplayable(void)
{
    vp_ekf_t ekf;
    vp_ekf_t scratch;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t staging[4];
    vp_ekf_history_snapshot_t snapshot;
    vp_ekf_history_event_t event = make_yaw_event(0.0f);
    uint32_t i;
    prepare_history(&ekf, &history, entries, 4U, 3U);
    for (i = 0U; i < VP_EKF_HISTORY_MAX_EVENTS_PER_EPOCH; i++) {
        assert(vp_ekf_history_append_event(&history, 30000U, &event) ==
               VP_RESULT_OK);
    }
    assert(vp_ekf_history_append_event(&history, 30000U, &event) ==
           VP_RESULT_NOT_READY);
    assert(vp_ekf_history_get(&history, 30000U, &snapshot) == VP_RESULT_OK);
    assert(snapshot.events_truncated);
    assert_replay_does_not_mutate(&history, entries, 4U, &ekf, &scratch,
                                  staging, 10000U, VP_RESULT_NOT_READY);
}

static void test_history_predict_captures_accepted_imu(void)
{
    vp_ekf_t ekf;
    vp_ekf_t scratch;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t staging;
    vp_ekf_history_snapshot_t snapshot;
    vp_time_us_t oldest_time;
    vp_time_us_t newest_time;
    vp_imu_sample_t sample;
    prepare_history(&ekf, &history, entries, 4U, 0U);
    sample = make_imu(10000U);
    assert(vp_ekf_history_predict_imu(&history, &ekf, &sample, &scratch,
                                      &staging) ==
           VP_RESULT_OK);
    assert(history.count == 2U);
    assert(vp_ekf_history_get_bounds(&history, &oldest_time, &newest_time) ==
           VP_RESULT_OK);
    assert(oldest_time == 0U && newest_time == 10000U);
    assert(vp_ekf_history_get(&history, 10000U, &snapshot) == VP_RESULT_OK);
    assert(snapshot.has_imu_sample);
    assert(snapshot.accepted_imu_sample.header.sample_time_us == 10000U);
}

static void test_rejected_imu_does_not_record_and_next_acceptance_recovers(void)
{
    vp_ekf_t ekf;
    vp_ekf_t scratch;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t entries_before[4];
    vp_ekf_history_entry_t staging;
    vp_ekf_history_snapshot_t snapshot;
    vp_imu_sample_t sample;
    vp_ekf_nominal_state_t nominal_before;
    float covariance_before[VP_EKF_ERROR_STATE_SIZE]
                             [VP_EKF_ERROR_STATE_SIZE];
    prepare_history(&ekf, &history, entries, 4U, 0U);
    memcpy(entries_before, entries, sizeof(entries_before));
    nominal_before = ekf.nominal;
    memcpy(covariance_before, ekf.covariance, sizeof(covariance_before));
    sample = make_imu(10000U);
    sample.angular_rate_body_frd_rad_s.x = 1001.0f;
    assert(vp_ekf_history_predict_imu(&history, &ekf, &sample, &scratch,
                                      &staging) ==
           VP_RESULT_DATA_INVALID);
    assert(history.count == 1U);
    assert(ekf.rejected_imu_samples == 1U);
    assert(ekf.last_imu_time_us == 0U);
    assert(memcmp(&ekf.nominal, &nominal_before, sizeof(nominal_before)) == 0);
    assert(memcmp(ekf.covariance, covariance_before,
                  sizeof(covariance_before)) == 0);
    assert(ekf.health == VP_EKF_HEALTH_DEGRADED);
    assert(memcmp(entries, entries_before, sizeof(entries_before)) == 0);

    sample = make_imu(10000U);
    assert(vp_ekf_history_predict_imu(&history, &ekf, &sample, &scratch,
                                      &staging) ==
           VP_RESULT_OK);
    assert(history.count == 2U);
    assert(vp_ekf_history_get(&history, 10000U, &snapshot) == VP_RESULT_OK);
    assert(snapshot.output.rejected_imu_samples == 1U);
    assert(snapshot.output.health == VP_EKF_HEALTH_HEALTHY);
}

static void test_history_predict_rejects_unrecorded_aiding_change(void)
{
    vp_ekf_t ekf;
    vp_ekf_t scratch;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t staging;
    vp_imu_sample_t sample;
    vp_vec3f_t position = {1.0f, 0.0f, 0.0f};
    vp_vec3f_t variance = {1.0f, 1.0f, 1.0f};
    prepare_history(&ekf, &history, entries, 4U, 0U);
    assert(vp_ekf_update_position_ned(&ekf, 0U, position, variance) ==
           VP_RESULT_OK);
    sample = make_imu(10000U);
    assert(vp_ekf_history_predict_imu(&history, &ekf, &sample, &scratch,
                                      &staging) ==
           VP_RESULT_NOT_READY);
    assert(ekf.last_imu_time_us == 0U);
    assert(history.count == 1U);
}

static void test_public_history_apis_reject_corrupt_ring_metadata(void)
{
    vp_ekf_t ekf;
    vp_ekf_t scratch;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t entries_before[4];
    vp_ekf_history_entry_t staging_entry;
    vp_ekf_history_entry_t staging_entries[4];
    vp_ekf_history_snapshot_t snapshot;
    vp_ekf_history_event_t event = make_yaw_event(0.0f);
    vp_time_us_t oldest_time;
    vp_time_us_t newest_time;
    vp_imu_sample_t sample = make_imu(20000U);

    prepare_history(&ekf, &history, entries, 4U, 1U);
    memcpy(entries_before, entries, sizeof(entries_before));
    history.count = history.capacity + 1U;
    assert(vp_ekf_history_get_bounds(&history, &oldest_time, &newest_time) ==
           VP_RESULT_DATA_INVALID);
    assert(vp_ekf_history_get(&history, 10000U, &snapshot) ==
           VP_RESULT_DATA_INVALID);
    assert(vp_ekf_history_record(&history, &ekf) == VP_RESULT_DATA_INVALID);
    assert(vp_ekf_history_append_event(&history, 10000U, &event) ==
           VP_RESULT_DATA_INVALID);
    assert(vp_ekf_history_restore(&history, 10000U, &ekf, &scratch) ==
           VP_RESULT_DATA_INVALID);
    assert(vp_ekf_history_predict_imu(&history, &ekf, &sample, &scratch,
                                      &staging_entry) == VP_RESULT_DATA_INVALID);
    assert(vp_ekf_history_apply_current_event(
               &history, 10000U, &event, &ekf, &scratch, &staging_entry) ==
           VP_RESULT_DATA_INVALID);
    assert(vp_ekf_history_replay_event(
               &history, 10000U, &event, &ekf, &scratch, staging_entries, 4U) ==
           VP_RESULT_DATA_INVALID);
    assert(memcmp(entries, entries_before, sizeof(entries_before)) == 0);

    history.count = 2U;
    history.newest_index = history.capacity;
    assert(vp_ekf_history_get_bounds(&history, &oldest_time, &newest_time) ==
           VP_RESULT_DATA_INVALID);

    history.count = 0U;
    history.newest_index = 0U;
    history.capacity = 0U;
    assert(vp_ekf_history_get_bounds(&history, &oldest_time, &newest_time) ==
           VP_RESULT_DATA_INVALID);
}

static void test_corrupt_event_count_is_rejected_before_access(void)
{
    vp_ekf_t ekf;
    vp_ekf_t scratch;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t staging[4];
    vp_ekf_history_snapshot_t snapshot;
    vp_ekf_history_event_t event = make_yaw_event(0.0f);
    prepare_history(&ekf, &history, entries, 4U, 2U);
    entries[history.newest_index].event_count =
        (uint8_t)(VP_EKF_HISTORY_MAX_EVENTS_PER_EPOCH + 1U);
    assert(vp_ekf_history_get(&history, 20000U, &snapshot) ==
           VP_RESULT_DATA_INVALID);
    assert(vp_ekf_history_append_event(&history, 20000U, &event) ==
           VP_RESULT_DATA_INVALID);
    assert(vp_ekf_history_replay_event(&history, 10000U, &event, &ekf,
                                       &scratch, staging, 4U) ==
           VP_RESULT_DATA_INVALID);
}

static void test_malformed_checkpoint_is_rejected_on_read_and_restore(void)
{
    vp_ekf_t ekf;
    vp_ekf_t scratch;
    vp_ekf_t scratch_before;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_snapshot_t snapshot;
    prepare_history(&ekf, &history, entries, 4U, 1U);
    memset(&scratch, 0xA5, sizeof(scratch));
    memcpy(&scratch_before, &scratch, sizeof(scratch_before));

    entries[1].covariance_lower[0] = 0.0f;
    assert(vp_ekf_history_get(&history, 10000U, &snapshot) ==
           VP_RESULT_DATA_INVALID);
    assert(vp_ekf_history_restore(&history, 10000U, &ekf, &scratch) ==
           VP_RESULT_DATA_INVALID);
    assert(memcmp(&scratch, &scratch_before, sizeof(scratch)) == 0);

    entries[1].covariance_lower[0] = 1.0f;
    entries[1].accepted_imu_sample.header.sample_time_us = 9000U;
    assert(vp_ekf_history_get(&history, 10000U, &snapshot) ==
           VP_RESULT_DATA_INVALID);

    entries[1].accepted_imu_sample.header.sample_time_us = 10000U;
    entries[1].event_count = 1U;
    entries[1].events[0] = make_yaw_event(0.0f);
    entries[1].events[0].type = (vp_ekf_history_event_type_t)255;
    assert(vp_ekf_history_get(&history, 10000U, &snapshot) ==
           VP_RESULT_DATA_INVALID);
}

int main(void)
{
    test_rejects_oldest_newest_and_missing_epochs();
    test_rejects_truncated_journal_and_missing_imu();
    test_rejects_live_history_mismatch_and_small_staging();
    test_replay_repackages_ring_after_wraparound();
    test_event_overflow_marks_history_unreplayable();
    test_history_predict_captures_accepted_imu();
    test_rejected_imu_does_not_record_and_next_acceptance_recovers();
    test_history_predict_rejects_unrecorded_aiding_change();
    test_public_history_apis_reject_corrupt_ring_metadata();
    test_corrupt_event_count_is_rejected_before_access();
    test_malformed_checkpoint_is_rejected_on_read_and_restore();
    return 0;
}
