#include "ekf_history.h"

#include <math.h>
#include <string.h>

vp_result_t vp_ekf_history_init(vp_ekf_history_t *history,
                                vp_ekf_history_entry_t *storage,
                                uint32_t capacity)
{
    if (history == NULL || storage == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (capacity == 0U || capacity > VP_EKF_HISTORY_MAX_CAPACITY) {
        return VP_RESULT_DATA_INVALID;
    }
    memset(history, 0, sizeof(*history));
    history->entries = storage;
    history->capacity = capacity;
    history->initialized = true;
    return VP_RESULT_OK;
}

void vp_ekf_history_clear(vp_ekf_history_t *history)
{
    if (history != NULL && history->initialized) {
        history->count = 0U;
        history->newest_index = 0U;
    }
}

static bool valid_history_metadata(const vp_ekf_history_t *history)
{
    return history != NULL && history->initialized && history->entries != NULL &&
           history->capacity > 0U &&
           history->capacity <= VP_EKF_HISTORY_MAX_CAPACITY &&
           history->count <= history->capacity &&
           history->newest_index < history->capacity;
}

static uint32_t oldest_index(const vp_ekf_history_t *history)
{
    return (history->newest_index + history->capacity - history->count + 1U) %
           history->capacity;
}

static const vp_ekf_history_entry_t *find_entry(
    const vp_ekf_history_t *history,
    vp_time_us_t sample_time_us)
{
    uint32_t offset;
    uint32_t index = oldest_index(history);
    for (offset = 0U; offset < history->count; offset++) {
        if (history->entries[index].output.sample_time_us == sample_time_us) {
            return &history->entries[index];
        }
        index = (index + 1U) % history->capacity;
    }
    return NULL;
}

static bool finite_vec3(vp_vec3f_t value)
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static bool positive_vec3(vp_vec3f_t value)
{
    return finite_vec3(value) && value.x > 0.0f && value.y > 0.0f &&
           value.z > 0.0f;
}

static bool valid_event(const vp_ekf_history_event_t *event)
{
    if (event == NULL) {
        return false;
    }
    switch (event->type) {
    case VP_EKF_HISTORY_EVENT_POSITION_NED:
    case VP_EKF_HISTORY_EVENT_VELOCITY_NED:
        return finite_vec3(event->measurement) && positive_vec3(event->variance);
    case VP_EKF_HISTORY_EVENT_GNSS_POSITION_VELOCITY:
        return finite_vec3(event->measurement) && positive_vec3(event->variance) &&
               (!event->has_secondary_measurement ||
                (finite_vec3(event->secondary_measurement) &&
                 positive_vec3(event->secondary_variance)));
    case VP_EKF_HISTORY_EVENT_DOWN_POSITION:
    case VP_EKF_HISTORY_EVENT_COMPASS_YAW:
        return isfinite(event->scalar_measurement) &&
               isfinite(event->scalar_variance) &&
               event->scalar_variance > 0.0f;
    case VP_EKF_HISTORY_EVENT_ZERO_VELOCITY:
        return isfinite(event->scalar_variance) &&
               event->scalar_variance > 0.0f;
    default:
        return false;
    }
}

static bool valid_history_entry(const vp_ekf_history_entry_t *entry)
{
    const vp_ekf_nominal_state_t *nominal;
    float quaternion_norm_squared;
    uint32_t row;
    uint32_t col;
    uint32_t lower_index = 0U;
    uint8_t event_index;
    if (entry == NULL || entry->output.health != VP_EKF_HEALTH_HEALTHY ||
        entry->event_count > VP_EKF_HISTORY_MAX_EVENTS_PER_EPOCH) {
        return false;
    }
    nominal = &entry->output.nominal;
    quaternion_norm_squared =
        nominal->attitude_body_to_ned.w *
            nominal->attitude_body_to_ned.w +
        nominal->attitude_body_to_ned.x *
            nominal->attitude_body_to_ned.x +
        nominal->attitude_body_to_ned.y *
            nominal->attitude_body_to_ned.y +
        nominal->attitude_body_to_ned.z *
            nominal->attitude_body_to_ned.z;
    if (!finite_vec3(nominal->position_ned_m) ||
        !finite_vec3(nominal->velocity_ned_m_s) ||
        !finite_vec3(nominal->gyro_bias_body_rad_s) ||
        !finite_vec3(nominal->accel_bias_body_m_s2) ||
        !isfinite(nominal->attitude_body_to_ned.w) ||
        !isfinite(nominal->attitude_body_to_ned.x) ||
        !isfinite(nominal->attitude_body_to_ned.y) ||
        !isfinite(nominal->attitude_body_to_ned.z) ||
        !isfinite(quaternion_norm_squared) ||
        quaternion_norm_squared <= 0.0f) {
        return false;
    }
    if (entry->has_imu_sample &&
        (!entry->accepted_imu_sample.header.timestamp_valid ||
         entry->accepted_imu_sample.header.sample_time_us !=
             entry->output.sample_time_us ||
         (entry->accepted_imu_sample.valid_fields &
          (VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL)) !=
             (VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL) ||
         !finite_vec3(entry->accepted_imu_sample.angular_rate_body_frd_rad_s) ||
         !finite_vec3(
             entry->accepted_imu_sample.acceleration_body_frd_m_s2))) {
        return false;
    }
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col <= row; col++) {
            const float value = entry->covariance_lower[lower_index++];
            if (!isfinite(value) || (row == col && value <= 0.0f)) {
                return false;
            }
        }
        if (!isfinite(entry->output.marginal_stddev[row]) ||
            entry->output.marginal_stddev[row] < 0.0f) {
            return false;
        }
    }
    for (event_index = 0U; event_index < entry->event_count; event_index++) {
        if (!valid_event(&entry->events[event_index])) {
            return false;
        }
    }
    return true;
}

static vp_result_t validate_snapshot_source(const vp_ekf_t *ekf)
{
    uint32_t row;
    uint32_t col;
    if (ekf == NULL || !ekf->initialized) {
        return VP_RESULT_NOT_READY;
    }
    if (ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col < VP_EKF_ERROR_STATE_SIZE; col++) {
            const float value = ekf->covariance[row][col];
            if (!isfinite(value) ||
                fabsf(value - ekf->covariance[col][row]) >
                    ekf->config.maximum_covariance_asymmetry) {
                return VP_RESULT_DATA_INVALID;
            }
        }
        if (ekf->covariance[row][row] <= 0.0f ||
            ekf->covariance[row][row] >
                ekf->config.maximum_covariance_diagonal[row]) {
            return VP_RESULT_DATA_INVALID;
        }
    }
    if (ekf->has_last_accepted_imu_sample &&
        (!ekf->last_accepted_imu_sample.header.timestamp_valid ||
         ekf->last_accepted_imu_sample.header.sample_time_us !=
             ekf->last_imu_time_us ||
         (ekf->last_accepted_imu_sample.valid_fields &
          (VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL)) !=
             (VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL))) {
        return VP_RESULT_DATA_INVALID;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_history_record(vp_ekf_history_t *history,
                                 const vp_ekf_t *ekf)
{
    vp_ekf_history_entry_t *entry;
    vp_ekf_output_t output;
    vp_result_t result;
    uint32_t target_index;
    bool replacing_newest = false;
    uint32_t row;
    uint32_t col;
    uint32_t lower_index = 0U;
    if (history == NULL || !history->initialized || history->entries == NULL ||
        ekf == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!valid_history_metadata(history)) {
        return VP_RESULT_DATA_INVALID;
    }
    result = validate_snapshot_source(ekf);
    if (result != VP_RESULT_OK) {
        return result;
    }
    result = vp_ekf_get_output(ekf, &output);
    if (result != VP_RESULT_OK) {
        return result;
    }
    if (history->count > 0U) {
        if (!valid_history_entry(
                &history->entries[history->newest_index])) {
            return VP_RESULT_DATA_INVALID;
        }
        const vp_time_us_t newest_time =
            history->entries[history->newest_index].output.sample_time_us;
        if (ekf->last_imu_time_us < newest_time) {
            return VP_RESULT_DATA_INVALID;
        }
        if (ekf->last_imu_time_us == newest_time) {
            target_index = history->newest_index;
            replacing_newest = true;
        } else {
            target_index = (history->newest_index + 1U) % history->capacity;
        }
    } else {
        target_index = 0U;
    }

    entry = &history->entries[target_index];
    if (!replacing_newest) {
        memset(entry, 0, sizeof(*entry));
    }
    entry->output = output;
    entry->has_imu_sample = ekf->has_last_accepted_imu_sample;
    if (entry->has_imu_sample) {
        entry->accepted_imu_sample = ekf->last_accepted_imu_sample;
    }
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col <= row; col++) {
            entry->covariance_lower[lower_index++] = ekf->covariance[row][col];
        }
    }
    if (history->count == 0U ||
        ekf->last_imu_time_us !=
            history->entries[history->newest_index].output.sample_time_us) {
        history->newest_index = target_index;
        if (history->count < history->capacity) {
            history->count++;
        }
    }
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_history_append_event(
    vp_ekf_history_t *history,
    vp_time_us_t sample_time_us,
    const vp_ekf_history_event_t *event)
{
    vp_ekf_history_entry_t *entry;
    if (history == NULL || !history->initialized || history->entries == NULL ||
        event == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!valid_history_metadata(history)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!valid_event(event)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (history->count == 0U) {
        return VP_RESULT_NOT_READY;
    }
    entry = &history->entries[history->newest_index];
    if (!valid_history_entry(entry)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (sample_time_us != entry->output.sample_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    if (entry->event_count >= VP_EKF_HISTORY_MAX_EVENTS_PER_EPOCH) {
        entry->events_truncated = true;
        return VP_RESULT_NOT_READY;
    }
    entry->events[entry->event_count++] = *event;
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_history_get(const vp_ekf_history_t *history,
                               vp_time_us_t sample_time_us,
                               vp_ekf_history_snapshot_t *out_snapshot)
{
    uint32_t row;
    uint32_t col;
    uint32_t lower_index = 0U;
    const vp_ekf_history_entry_t *entry;
    if (history == NULL || !history->initialized || out_snapshot == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!valid_history_metadata(history)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (history->count == 0U) {
        return VP_RESULT_NOT_READY;
    }
    entry = find_entry(history, sample_time_us);
    if (entry == NULL) {
        return VP_RESULT_NOT_READY;
    }
    if (!valid_history_entry(entry)) {
        return VP_RESULT_DATA_INVALID;
    }

    memset(out_snapshot, 0, sizeof(*out_snapshot));
    out_snapshot->output = entry->output;
    out_snapshot->accepted_imu_sample = entry->accepted_imu_sample;
    out_snapshot->has_imu_sample = entry->has_imu_sample;
    out_snapshot->event_count = entry->event_count;
    out_snapshot->events_truncated = entry->events_truncated;
    memcpy(out_snapshot->events, entry->events,
           sizeof(out_snapshot->events));
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col <= row; col++) {
            const float value = entry->covariance_lower[lower_index++];
            out_snapshot->covariance[row][col] = value;
            out_snapshot->covariance[col][row] = value;
        }
    }
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_history_get_bounds(const vp_ekf_history_t *history,
                                     vp_time_us_t *out_oldest_time_us,
                                     vp_time_us_t *out_newest_time_us)
{
    if (history == NULL || !history->initialized ||
        out_oldest_time_us == NULL || out_newest_time_us == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!valid_history_metadata(history)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (history->count == 0U) {
        return VP_RESULT_NOT_READY;
    }
    if (!valid_history_entry(
            &history->entries[oldest_index(history)]) ||
        !valid_history_entry(&history->entries[history->newest_index])) {
        return VP_RESULT_DATA_INVALID;
    }
    *out_oldest_time_us =
        history->entries[oldest_index(history)].output.sample_time_us;
    *out_newest_time_us =
        history->entries[history->newest_index].output.sample_time_us;
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_history_restore(const vp_ekf_history_t *history,
                                  vp_time_us_t sample_time_us,
                                  const vp_ekf_t *workspace_template,
                                  vp_ekf_t *out_scratch_ekf)
{
    const vp_ekf_history_entry_t *entry;
    uint32_t row;
    uint32_t col;
    uint32_t lower_index = 0U;
    if (history == NULL || !history->initialized ||
        workspace_template == NULL || out_scratch_ekf == NULL ||
        workspace_template == out_scratch_ekf) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!valid_history_metadata(history)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!workspace_template->initialized) {
        return VP_RESULT_NOT_READY;
    }
    if (history->count == 0U) {
        return VP_RESULT_NOT_READY;
    }
    entry = find_entry(history, sample_time_us);
    if (entry == NULL) {
        return VP_RESULT_NOT_READY;
    }
    if (!valid_history_entry(entry)) {
        return VP_RESULT_DATA_INVALID;
    }

    *out_scratch_ekf = *workspace_template;
    out_scratch_ekf->nominal = entry->output.nominal;
    out_scratch_ekf->last_imu_time_us = entry->output.sample_time_us;
    out_scratch_ekf->health = entry->output.health;
    out_scratch_ekf->rejected_imu_samples =
        entry->output.rejected_imu_samples;
    out_scratch_ekf->rejected_gnss_position_updates =
        entry->output.rejected_gnss_position_updates;
    out_scratch_ekf->rejected_gnss_velocity_updates =
        entry->output.rejected_gnss_velocity_updates;
    out_scratch_ekf->rejected_baro_altitude_updates =
        entry->output.rejected_baro_altitude_updates;
    out_scratch_ekf->rejected_stationary_velocity_updates =
        entry->output.rejected_stationary_velocity_updates;
    out_scratch_ekf->rejected_compass_yaw_updates =
        entry->output.rejected_compass_yaw_updates;
    out_scratch_ekf->has_last_accepted_imu_sample = entry->has_imu_sample;
    out_scratch_ekf->last_accepted_imu_sample = entry->accepted_imu_sample;
    out_scratch_ekf->initialized = true;
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col <= row; col++) {
            const float value = entry->covariance_lower[lower_index++];
            out_scratch_ekf->covariance[row][col] = value;
            out_scratch_ekf->covariance[col][row] = value;
        }
    }
    return VP_RESULT_OK;
}

static bool same_nominal(const vp_ekf_nominal_state_t *a,
                         const vp_ekf_nominal_state_t *b)
{
    return a->position_ned_m.x == b->position_ned_m.x &&
           a->position_ned_m.y == b->position_ned_m.y &&
           a->position_ned_m.z == b->position_ned_m.z &&
           a->velocity_ned_m_s.x == b->velocity_ned_m_s.x &&
           a->velocity_ned_m_s.y == b->velocity_ned_m_s.y &&
           a->velocity_ned_m_s.z == b->velocity_ned_m_s.z &&
           a->attitude_body_to_ned.w == b->attitude_body_to_ned.w &&
           a->attitude_body_to_ned.x == b->attitude_body_to_ned.x &&
           a->attitude_body_to_ned.y == b->attitude_body_to_ned.y &&
           a->attitude_body_to_ned.z == b->attitude_body_to_ned.z &&
           a->gyro_bias_body_rad_s.x == b->gyro_bias_body_rad_s.x &&
           a->gyro_bias_body_rad_s.y == b->gyro_bias_body_rad_s.y &&
           a->gyro_bias_body_rad_s.z == b->gyro_bias_body_rad_s.z &&
           a->accel_bias_body_m_s2.x == b->accel_bias_body_m_s2.x &&
           a->accel_bias_body_m_s2.y == b->accel_bias_body_m_s2.y &&
           a->accel_bias_body_m_s2.z == b->accel_bias_body_m_s2.z;
}

static bool same_imu_sample(const vp_imu_sample_t *a,
                            const vp_imu_sample_t *b)
{
    return a->header.timestamp_valid == b->header.timestamp_valid &&
           a->header.sample_time_us == b->header.sample_time_us &&
           a->valid_fields == b->valid_fields &&
           a->angular_rate_body_frd_rad_s.x ==
               b->angular_rate_body_frd_rad_s.x &&
           a->angular_rate_body_frd_rad_s.y ==
               b->angular_rate_body_frd_rad_s.y &&
           a->angular_rate_body_frd_rad_s.z ==
               b->angular_rate_body_frd_rad_s.z &&
           a->acceleration_body_frd_m_s2.x ==
               b->acceleration_body_frd_m_s2.x &&
           a->acceleration_body_frd_m_s2.y ==
               b->acceleration_body_frd_m_s2.y &&
           a->acceleration_body_frd_m_s2.z ==
               b->acceleration_body_frd_m_s2.z;
}

static bool memory_ranges_overlap(const void *a, size_t a_size,
                                  const void *b, size_t b_size)
{
    const uintptr_t a_start = (uintptr_t)a;
    const uintptr_t b_start = (uintptr_t)b;
    uintptr_t a_end;
    uintptr_t b_end;
    if (a_start > UINTPTR_MAX - a_size || b_start > UINTPTR_MAX - b_size) {
        return true;
    }
    a_end = a_start + a_size;
    b_end = b_start + b_size;
    return a_start < b_end && b_start < a_end;
}

static bool live_matches_history(const vp_ekf_t *ekf,
                                 const vp_ekf_history_entry_t *entry)
{
    vp_ekf_output_t output;
    uint32_t row;
    uint32_t col;
    uint32_t lower_index = 0U;
    if (validate_snapshot_source(ekf) != VP_RESULT_OK ||
        vp_ekf_get_output(ekf, &output) != VP_RESULT_OK ||
        output.sample_time_us != entry->output.sample_time_us ||
        output.health != entry->output.health ||
        !same_nominal(&output.nominal, &entry->output.nominal) ||
        output.rejected_imu_samples != entry->output.rejected_imu_samples ||
        output.rejected_gnss_position_updates !=
            entry->output.rejected_gnss_position_updates ||
        output.rejected_gnss_velocity_updates !=
            entry->output.rejected_gnss_velocity_updates ||
        output.rejected_baro_altitude_updates !=
            entry->output.rejected_baro_altitude_updates ||
        output.rejected_stationary_velocity_updates !=
            entry->output.rejected_stationary_velocity_updates ||
        output.rejected_compass_yaw_updates !=
            entry->output.rejected_compass_yaw_updates ||
        ekf->has_last_accepted_imu_sample != entry->has_imu_sample ||
        (entry->has_imu_sample &&
         !same_imu_sample(&ekf->last_accepted_imu_sample,
                          &entry->accepted_imu_sample))) {
        return false;
    }
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col <= row; col++) {
            if (ekf->covariance[row][col] !=
                entry->covariance_lower[lower_index++]) {
                return false;
            }
        }
    }
    return true;
}

static bool prediction_state_matches_history(
    const vp_ekf_t *ekf, const vp_ekf_history_entry_t *entry)
{
    vp_ekf_output_t output;
    uint32_t row;
    uint32_t col;
    uint32_t lower_index = 0U;
    if (ekf == NULL || !ekf->initialized ||
        (ekf->health != VP_EKF_HEALTH_HEALTHY &&
         ekf->health != VP_EKF_HEALTH_DEGRADED) ||
        vp_ekf_get_output(ekf, &output) != VP_RESULT_OK ||
        output.sample_time_us != entry->output.sample_time_us ||
        !same_nominal(&output.nominal, &entry->output.nominal) ||
        ekf->has_last_accepted_imu_sample != entry->has_imu_sample ||
        (entry->has_imu_sample &&
         !same_imu_sample(&ekf->last_accepted_imu_sample,
                          &entry->accepted_imu_sample))) {
        return false;
    }
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col <= row; col++) {
            if (ekf->covariance[row][col] !=
                entry->covariance_lower[lower_index++]) {
                return false;
            }
        }
    }
    return true;
}

vp_result_t vp_ekf_history_predict_imu(vp_ekf_history_t *history,
                                      vp_ekf_t *live_ekf,
                                      const vp_imu_sample_t *imu_sample,
                                      vp_ekf_t *scratch_ekf,
                                      vp_ekf_history_entry_t *staging_entry)
{
    vp_imu_sample_t sample_copy;
    vp_result_t result;
    if (history == NULL || !history->initialized || history->entries == NULL ||
        live_ekf == NULL || imu_sample == NULL || scratch_ekf == NULL ||
        staging_entry == NULL || live_ekf == scratch_ekf) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    sample_copy = *imu_sample;
    if (!valid_history_metadata(history)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (memory_ranges_overlap(history, sizeof(*history), live_ekf,
                              sizeof(*live_ekf)) ||
        memory_ranges_overlap(history, sizeof(*history), scratch_ekf,
                              sizeof(*scratch_ekf)) ||
        memory_ranges_overlap(history, sizeof(*history), staging_entry,
                              sizeof(*staging_entry)) ||
        memory_ranges_overlap(history->entries,
                              (size_t)history->capacity *
                                  sizeof(history->entries[0]),
                              live_ekf, sizeof(*live_ekf)) ||
        memory_ranges_overlap(history->entries,
                              (size_t)history->capacity *
                                  sizeof(history->entries[0]),
                              scratch_ekf, sizeof(*scratch_ekf)) ||
        memory_ranges_overlap(history->entries,
                              (size_t)history->capacity *
                                  sizeof(history->entries[0]),
                              staging_entry, sizeof(*staging_entry)) ||
        memory_ranges_overlap(live_ekf, sizeof(*live_ekf), scratch_ekf,
                              sizeof(*scratch_ekf)) ||
        memory_ranges_overlap(live_ekf, sizeof(*live_ekf), staging_entry,
                              sizeof(*staging_entry)) ||
        memory_ranges_overlap(scratch_ekf, sizeof(*scratch_ekf), staging_entry,
                              sizeof(*staging_entry))) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (history->count > 0U) {
        if (!valid_history_entry(
                &history->entries[history->newest_index])) {
            return VP_RESULT_DATA_INVALID;
        }
        if (!prediction_state_matches_history(
                live_ekf, &history->entries[history->newest_index])) {
            return VP_RESULT_NOT_READY;
        }
    } else if (!live_ekf->initialized ||
               (live_ekf->health != VP_EKF_HEALTH_HEALTHY &&
                live_ekf->health != VP_EKF_HEALTH_DEGRADED)) {
        return VP_RESULT_NOT_READY;
    }

    memcpy(scratch_ekf, live_ekf, sizeof(*scratch_ekf));
    result = vp_ekf_predict_imu(scratch_ekf, &sample_copy);
    if (result != VP_RESULT_OK) {
        live_ekf->health = scratch_ekf->health;
        live_ekf->rejected_imu_samples = scratch_ekf->rejected_imu_samples;
        return result;
    }

    memset(staging_entry, 0, sizeof(*staging_entry));
    result = vp_ekf_get_output(scratch_ekf, &staging_entry->output);
    if (result != VP_RESULT_OK) {
        return result;
    }
    staging_entry->has_imu_sample = scratch_ekf->has_last_accepted_imu_sample;
    if (staging_entry->has_imu_sample) {
        staging_entry->accepted_imu_sample =
            scratch_ekf->last_accepted_imu_sample;
    }
    result = refresh_checkpoint(staging_entry, scratch_ekf);
    if (result != VP_RESULT_OK) {
        return result;
    }

    {
        const uint32_t target_index = history->count == 0U ? 0U :
            (history->newest_index + 1U) % history->capacity;
        history->entries[target_index] = *staging_entry;
        history->newest_index = target_index;
        if (history->count < history->capacity) {
            history->count++;
        }
    }
    memcpy(live_ekf, scratch_ekf, sizeof(*live_ekf));
    return VP_RESULT_OK;
}

static vp_result_t replay_event(vp_ekf_t *ekf,
                               vp_time_us_t time_us,
                               const vp_ekf_history_event_t *event)
{
    switch (event->type) {
    case VP_EKF_HISTORY_EVENT_POSITION_NED:
        return vp_ekf_update_position_ned(ekf, time_us, event->measurement,
                                           event->variance);
    case VP_EKF_HISTORY_EVENT_VELOCITY_NED:
        return vp_ekf_update_velocity_ned(ekf, time_us, event->measurement,
                                           event->variance);
    case VP_EKF_HISTORY_EVENT_DOWN_POSITION:
        return vp_ekf_update_down_position_ned(
            ekf, time_us, event->scalar_measurement, event->scalar_variance);
    case VP_EKF_HISTORY_EVENT_ZERO_VELOCITY:
        return vp_ekf_update_zero_velocity_ned(
            ekf, time_us, event->scalar_variance, true);
    case VP_EKF_HISTORY_EVENT_COMPASS_YAW:
        return vp_ekf_update_compass_yaw_ned(
            ekf, time_us, event->scalar_measurement, event->scalar_variance);
    case VP_EKF_HISTORY_EVENT_GNSS_POSITION_VELOCITY: {
        vp_result_t result = vp_ekf_update_position_ned(
            ekf, time_us, event->measurement, event->variance);
        if (result != VP_RESULT_OK || !event->has_secondary_measurement) {
            return result;
        }
        return vp_ekf_update_velocity_ned(
            ekf, time_us, event->secondary_measurement,
            event->secondary_variance);
    }
    default:
        return VP_RESULT_DATA_INVALID;
    }
}

static vp_result_t refresh_checkpoint(vp_ekf_history_entry_t *entry,
                                      const vp_ekf_t *ekf)
{
    vp_ekf_output_t output;
    uint32_t row;
    uint32_t col;
    uint32_t lower_index = 0U;
    vp_result_t result = validate_snapshot_source(ekf);
    if (result != VP_RESULT_OK) {
        return result;
    }
    result = vp_ekf_get_output(ekf, &output);
    if (result != VP_RESULT_OK) {
        return result;
    }
    /* Replay recomputes state but preserves historical rejection diagnostics. */
    output.rejected_imu_samples = entry->output.rejected_imu_samples;
    output.rejected_gnss_position_updates =
        entry->output.rejected_gnss_position_updates;
    output.rejected_gnss_velocity_updates =
        entry->output.rejected_gnss_velocity_updates;
    output.rejected_baro_altitude_updates =
        entry->output.rejected_baro_altitude_updates;
    output.rejected_stationary_velocity_updates =
        entry->output.rejected_stationary_velocity_updates;
    output.rejected_compass_yaw_updates =
        entry->output.rejected_compass_yaw_updates;
    entry->output = output;
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col <= row; col++) {
            entry->covariance_lower[lower_index++] = ekf->covariance[row][col];
        }
    }
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_history_apply_current_event(
    vp_ekf_history_t *history,
    vp_time_us_t sample_time_us,
    const vp_ekf_history_event_t *event,
    vp_ekf_t *live_ekf,
    vp_ekf_t *scratch_ekf,
    vp_ekf_history_entry_t *staging_entry)
{
    vp_ekf_history_event_t event_copy;
    vp_ekf_history_entry_t *current_entry;
    vp_result_t result;
    if (history == NULL || !history->initialized || history->entries == NULL ||
        event == NULL || live_ekf == NULL || scratch_ekf == NULL ||
        staging_entry == NULL || live_ekf == scratch_ekf) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!valid_history_metadata(history)) {
        return VP_RESULT_DATA_INVALID;
    }
    event_copy = *event;
    if (!valid_event(&event_copy)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (history->count == 0U) {
        return VP_RESULT_NOT_READY;
    }
    if (memory_ranges_overlap(
            history->entries,
            (size_t)history->capacity * sizeof(history->entries[0]),
            staging_entry, sizeof(*staging_entry)) ||
        memory_ranges_overlap(history, sizeof(*history), staging_entry,
                              sizeof(*staging_entry)) ||
        memory_ranges_overlap(history, sizeof(*history), live_ekf,
                              sizeof(*live_ekf)) ||
        memory_ranges_overlap(history, sizeof(*history), scratch_ekf,
                              sizeof(*scratch_ekf)) ||
        memory_ranges_overlap(live_ekf, sizeof(*live_ekf), scratch_ekf,
                              sizeof(*scratch_ekf)) ||
        memory_ranges_overlap(history->entries,
                              (size_t)history->capacity *
                                  sizeof(history->entries[0]),
                              live_ekf, sizeof(*live_ekf)) ||
        memory_ranges_overlap(history->entries,
                              (size_t)history->capacity *
                                  sizeof(history->entries[0]),
                              scratch_ekf, sizeof(*scratch_ekf)) ||
        memory_ranges_overlap(staging_entry, sizeof(*staging_entry), live_ekf,
                              sizeof(*live_ekf)) ||
        memory_ranges_overlap(staging_entry, sizeof(*staging_entry), scratch_ekf,
                              sizeof(*scratch_ekf))) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    current_entry = &history->entries[history->newest_index];
    if (!valid_history_entry(current_entry)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (sample_time_us != current_entry->output.sample_time_us ||
        live_ekf->last_imu_time_us != sample_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    if (current_entry->events_truncated) {
        return VP_RESULT_NOT_READY;
    }
    if (current_entry->event_count >= VP_EKF_HISTORY_MAX_EVENTS_PER_EPOCH) {
        current_entry->events_truncated = true;
        return VP_RESULT_NOT_READY;
    }
    if (!live_matches_history(live_ekf, current_entry)) {
        return VP_RESULT_NOT_READY;
    }

    *scratch_ekf = *live_ekf;
    result = replay_event(scratch_ekf, sample_time_us, &event_copy);
    if (result != VP_RESULT_OK) {
        return result;
    }
    *staging_entry = *current_entry;
    staging_entry->events[staging_entry->event_count++] = event_copy;
    result = refresh_checkpoint(staging_entry, scratch_ekf);
    if (result != VP_RESULT_OK) {
        return result;
    }

    history->entries[history->newest_index] = *staging_entry;
    *live_ekf = *scratch_ekf;
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_history_replay_event(
    vp_ekf_history_t *history,
    vp_time_us_t measurement_time_us,
    const vp_ekf_history_event_t *delayed_event,
    vp_ekf_t *live_ekf,
    vp_ekf_t *scratch_ekf,
    vp_ekf_history_entry_t *staging_entries,
    uint32_t staging_capacity)
{
    uint32_t oldest;
    uint32_t target_offset = UINT32_MAX;
    uint32_t target_index;
    uint32_t offset;
    uint32_t i;
    vp_ekf_history_event_t event_copy;
    vp_result_t result;
    if (history == NULL || !history->initialized || history->entries == NULL ||
        delayed_event == NULL || live_ekf == NULL || scratch_ekf == NULL ||
        staging_entries == NULL || live_ekf == scratch_ekf ||
        history->entries == staging_entries) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!valid_history_metadata(history)) {
        return VP_RESULT_DATA_INVALID;
    }
    event_copy = *delayed_event;
    if (!valid_event(&event_copy)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (history->count < 2U || staging_capacity < history->count) {
        return VP_RESULT_NOT_READY;
    }
    if (memory_ranges_overlap(
            history->entries,
            (size_t)history->capacity * sizeof(history->entries[0]),
            staging_entries,
            (size_t)history->count * sizeof(staging_entries[0])) ||
        memory_ranges_overlap(history, sizeof(*history), staging_entries,
                              (size_t)history->count *
                                  sizeof(staging_entries[0])) ||
        memory_ranges_overlap(live_ekf, sizeof(*live_ekf), scratch_ekf,
                              sizeof(*scratch_ekf)) ||
        memory_ranges_overlap(history, sizeof(*history), live_ekf,
                              sizeof(*live_ekf)) ||
        memory_ranges_overlap(history, sizeof(*history), scratch_ekf,
                              sizeof(*scratch_ekf)) ||
        memory_ranges_overlap(history->entries,
                              (size_t)history->capacity *
                                  sizeof(history->entries[0]),
                              live_ekf, sizeof(*live_ekf)) ||
        memory_ranges_overlap(staging_entries,
                              (size_t)history->count *
                                  sizeof(staging_entries[0]),
                              live_ekf, sizeof(*live_ekf)) ||
        memory_ranges_overlap(history->entries,
                              (size_t)history->capacity *
                                  sizeof(history->entries[0]),
                              scratch_ekf, sizeof(*scratch_ekf)) ||
        memory_ranges_overlap(staging_entries,
                              (size_t)history->count *
                                  sizeof(staging_entries[0]),
                              scratch_ekf, sizeof(*scratch_ekf))) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    oldest = oldest_index(history);
    for (offset = 0U; offset < history->count; offset++) {
        const uint32_t index = (oldest + offset) % history->capacity;
        if (!valid_history_entry(&history->entries[index])) {
            return VP_RESULT_DATA_INVALID;
        }
        if (history->entries[index].output.sample_time_us ==
                measurement_time_us &&
            target_offset == UINT32_MAX) {
            target_offset = offset;
        }
    }
    for (offset = 0U; offset < history->count; offset++) {
        const uint32_t index = (oldest + offset) % history->capacity;
        uint8_t event_index;
        if (history->entries[index].event_count >
            VP_EKF_HISTORY_MAX_EVENTS_PER_EPOCH) {
            return VP_RESULT_DATA_INVALID;
        }
        for (event_index = 0U;
             event_index < history->entries[index].event_count;
             event_index++) {
            if (!valid_event(&history->entries[index].events[event_index])) {
                return VP_RESULT_DATA_INVALID;
            }
        }
    }
    if (target_offset == UINT32_MAX || target_offset == 0U ||
        target_offset >= history->count - 1U) {
        return VP_RESULT_NOT_READY;
    }
    target_index = (oldest + target_offset) % history->capacity;
    if (history->entries[target_index].events_truncated ||
        history->entries[target_index].event_count >=
            VP_EKF_HISTORY_MAX_EVENTS_PER_EPOCH ||
        live_ekf->last_imu_time_us !=
            history->entries[history->newest_index].output.sample_time_us ||
        !live_matches_history(
            live_ekf, &history->entries[history->newest_index])) {
        return VP_RESULT_NOT_READY;
    }
    for (offset = target_offset; offset < history->count; offset++) {
        const uint32_t index = (oldest + offset) % history->capacity;
        uint8_t event_index;
        if (history->entries[index].events_truncated) {
            return VP_RESULT_NOT_READY;
        }
        if (history->entries[index].event_count >
            VP_EKF_HISTORY_MAX_EVENTS_PER_EPOCH) {
            return VP_RESULT_DATA_INVALID;
        }
        for (event_index = 0U;
             event_index < history->entries[index].event_count;
             event_index++) {
            if (!valid_event(&history->entries[index].events[event_index])) {
                return VP_RESULT_DATA_INVALID;
            }
        }
    }

    for (offset = 0U; offset < history->count; offset++) {
        const uint32_t index = (oldest + offset) % history->capacity;
        staging_entries[offset] = history->entries[index];
    }
    result = vp_ekf_history_restore(
        history, history->entries[(oldest + target_offset - 1U) %
                                  history->capacity].output.sample_time_us,
        live_ekf, scratch_ekf);
    if (result != VP_RESULT_OK) {
        return result;
    }
    for (i = staging_entries[target_offset].event_count; i > 0U; i--) {
        staging_entries[target_offset].events[i] =
            staging_entries[target_offset].events[i - 1U];
    }
    staging_entries[target_offset].events[0] = event_copy;
    staging_entries[target_offset].event_count++;

    for (offset = target_offset; offset < history->count; offset++) {
        vp_ekf_history_entry_t *entry = &staging_entries[offset];
        uint8_t event_index;
        if (!entry->has_imu_sample ||
            entry->accepted_imu_sample.header.sample_time_us !=
                entry->output.sample_time_us) {
            return VP_RESULT_NOT_READY;
        }
        result = vp_ekf_predict_imu(scratch_ekf,
                                    &entry->accepted_imu_sample);
        if (result != VP_RESULT_OK) {
            return result;
        }
        for (event_index = 0U; event_index < entry->event_count; event_index++) {
            result = replay_event(scratch_ekf, entry->output.sample_time_us,
                                  &entry->events[event_index]);
            if (result != VP_RESULT_OK) {
                return result;
            }
        }
        result = refresh_checkpoint(entry, scratch_ekf);
        if (result != VP_RESULT_OK) {
            return result;
        }
        scratch_ekf->rejected_imu_samples =
            entry->output.rejected_imu_samples;
        scratch_ekf->rejected_gnss_position_updates =
            entry->output.rejected_gnss_position_updates;
        scratch_ekf->rejected_gnss_velocity_updates =
            entry->output.rejected_gnss_velocity_updates;
        scratch_ekf->rejected_baro_altitude_updates =
            entry->output.rejected_baro_altitude_updates;
        scratch_ekf->rejected_stationary_velocity_updates =
            entry->output.rejected_stationary_velocity_updates;
        scratch_ekf->rejected_compass_yaw_updates =
            entry->output.rejected_compass_yaw_updates;
    }

    for (offset = 0U; offset < history->count; offset++) {
        history->entries[offset] = staging_entries[offset];
    }
    history->newest_index = history->count - 1U;
    *live_ekf = *scratch_ekf;
    return VP_RESULT_OK;
}
