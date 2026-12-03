#ifndef VEGAPILOT_STATE_ESTIMATOR_EKF_HISTORY_H
#define VEGAPILOT_STATE_ESTIMATOR_EKF_HISTORY_H

#include "ekf.h"

#define VP_EKF_HISTORY_MAX_CAPACITY 32U
#define VP_EKF_HISTORY_MAX_EVENTS_PER_EPOCH 8U
#define VP_EKF_COVARIANCE_LOWER_SIZE \
    ((VP_EKF_ERROR_STATE_SIZE * (VP_EKF_ERROR_STATE_SIZE + 1U)) / 2U)

typedef enum {
    VP_EKF_HISTORY_EVENT_POSITION_NED = 0,
    VP_EKF_HISTORY_EVENT_VELOCITY_NED,
    VP_EKF_HISTORY_EVENT_DOWN_POSITION,
    VP_EKF_HISTORY_EVENT_ZERO_VELOCITY,
    VP_EKF_HISTORY_EVENT_COMPASS_YAW,
    VP_EKF_HISTORY_EVENT_GNSS_POSITION_VELOCITY
} vp_ekf_history_event_type_t;

typedef struct {
    vp_ekf_history_event_type_t type;
    vp_vec3f_t measurement;
    vp_vec3f_t variance;
    vp_vec3f_t secondary_measurement;
    vp_vec3f_t secondary_variance;
    bool has_secondary_measurement;
    float scalar_measurement;
    float scalar_variance;
} vp_ekf_history_event_t;

typedef struct {
    vp_ekf_output_t output;
    vp_imu_sample_t accepted_imu_sample;
    bool has_imu_sample;
    float covariance_lower[VP_EKF_COVARIANCE_LOWER_SIZE];
    vp_ekf_history_event_t events[VP_EKF_HISTORY_MAX_EVENTS_PER_EPOCH];
    uint8_t event_count;
    bool events_truncated;
} vp_ekf_history_entry_t;

typedef struct {
    vp_ekf_output_t output;
    vp_imu_sample_t accepted_imu_sample;
    bool has_imu_sample;
    float covariance[VP_EKF_ERROR_STATE_SIZE][VP_EKF_ERROR_STATE_SIZE];
    vp_ekf_history_event_t events[VP_EKF_HISTORY_MAX_EVENTS_PER_EPOCH];
    uint8_t event_count;
    bool events_truncated;
} vp_ekf_history_snapshot_t;

typedef struct {
    vp_ekf_history_entry_t *entries;
    uint32_t capacity;
    uint32_t count;
    uint32_t newest_index;
    bool initialized;
} vp_ekf_history_t;

/* Caller owns fixed storage; no allocation is performed. Capacity is 1..32.
 * Allocate both entries and lookup snapshots outside flight-task stack.
 */
vp_result_t vp_ekf_history_init(vp_ekf_history_t *history,
                                vp_ekf_history_entry_t *storage,
                                uint32_t capacity);

void vp_ekf_history_clear(vp_ekf_history_t *history);

/* Capture only healthy estimator states. Re-recording the newest epoch
 * replaces it, allowing capture after current-epoch aiding updates.
 */
vp_result_t vp_ekf_history_record(vp_ekf_history_t *history,
                                 const vp_ekf_t *ekf);

/* Predict in caller-owned scratch and capture the accepted state into a staged
 * checkpoint before committing both. Rejected samples update only the live
 * EKF's normal health/rejection diagnostics and do not advance history.
 * Scratch and staging must be distinct from live EKF and history storage.
 * Allocate the large EKF scratch outside the flight-task stack. Serialize
 * this call with other EKF/history updates.
 */
vp_result_t vp_ekf_history_predict_imu(vp_ekf_history_t *history,
                                      vp_ekf_t *live_ekf,
                                      const vp_imu_sample_t *imu_sample,
                                      vp_ekf_t *scratch_ekf,
                                      vp_ekf_history_entry_t *staging_entry);

/* Append only after the corresponding current-epoch aiding update succeeds.
 * If the per-epoch limit is reached, history marks that epoch truncated.
 */
vp_result_t vp_ekf_history_append_event(
    vp_ekf_history_t *history,
    vp_time_us_t sample_time_us,
    const vp_ekf_history_event_t *event);

/* Apply one current-epoch aiding event and journal it with the refreshed
 * checkpoint as a single transaction. Scratch and staging are caller-owned.
 */
vp_result_t vp_ekf_history_apply_current_event(
    vp_ekf_history_t *history,
    vp_time_us_t sample_time_us,
    const vp_ekf_history_event_t *event,
    vp_ekf_t *live_ekf,
    vp_ekf_t *scratch_ekf,
    vp_ekf_history_entry_t *staging_entry);

/* Only exact captured epochs are returned; no interpolation is implied. */
vp_result_t vp_ekf_history_get(const vp_ekf_history_t *history,
                               vp_time_us_t sample_time_us,
                               vp_ekf_history_snapshot_t *out_snapshot);

vp_result_t vp_ekf_history_get_bounds(const vp_ekf_history_t *history,
                                     vp_time_us_t *out_oldest_time_us,
                                     vp_time_us_t *out_newest_time_us);

/* Restore an exact checkpoint into caller-owned scratch initialized from the
 * same EKF configuration. The template/live estimator is never modified.
 * Allocate the large scratch context outside the flight-task stack.
 */
vp_result_t vp_ekf_history_restore(const vp_ekf_history_t *history,
                                  vp_time_us_t sample_time_us,
                                  const vp_ekf_t *workspace_template,
                                  vp_ekf_t *out_scratch_ekf);

/* Replay an accepted delayed aiding event from an exact captured IMU epoch
 * through the newest checkpoint. All state/history changes commit together.
 * Staging storage and scratch EKF must be distinct caller-owned memory.
 */
vp_result_t vp_ekf_history_replay_event(
    vp_ekf_history_t *history,
    vp_time_us_t measurement_time_us,
    const vp_ekf_history_event_t *delayed_event,
    vp_ekf_t *live_ekf,
    vp_ekf_t *scratch_ekf,
    vp_ekf_history_entry_t *staging_entries,
    uint32_t staging_capacity);

#endif /* VEGAPILOT_STATE_ESTIMATOR_EKF_HISTORY_H */
