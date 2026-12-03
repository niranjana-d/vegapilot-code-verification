#ifndef VEGAPILOT_MAVLINK_MISSION_UPLOAD_H
#define VEGAPILOT_MAVLINK_MISSION_UPLOAD_H

#include "mission.h"
#include "mission_store.h"
#include "../communication/mavlink/mavlink_identity.h"
#include "../communication/mavlink/mavlink_tx_queue.h"

#define VP_MAVLINK_MSG_ID_MISSION_CLEAR_ALL 45U
#define VP_MAVLINK_MSG_ID_MISSION_ACK 47U
#define VP_MAVLINK_MSG_ID_MISSION_CURRENT 42U
#define VP_MAVLINK_MSG_ID_MISSION_ITEM_REACHED 46U
#define VP_MAVLINK_MSG_ID_MISSION_REQUEST_INT 51U
#define VP_MAVLINK_MSG_ID_MISSION_ITEM 39U
#define VP_MAVLINK_MSG_ID_MISSION_REQUEST 40U
#define VP_MAVLINK_MSG_ID_MISSION_COUNT 44U
#define VP_MAVLINK_MSG_ID_MISSION_REQUEST_LIST 43U
#define VP_MAVLINK_MSG_ID_MISSION_ITEM_INT 73U

typedef vp_result_t (*vp_mavlink_mission_change_policy_fn)(
    void *context,
    const vp_mavlink_message_t *message,
    bool clearing_mission);

typedef struct {
    float default_horizontal_acceptance_m;
    float vertical_acceptance_m;
    float maximum_arrival_speed_m_s;
    uint64_t waypoint_timeout_us;
    uint64_t request_retry_interval_us;
    uint8_t maximum_request_retries;
} vp_mavlink_mission_upload_config_t;

typedef struct {
    vp_mission_t *mission;
    vp_mavlink_tx_queue_t *tx_queue;
    const vp_mavlink_identity_t *identity;
    vp_mavlink_crc_extra_fn get_crc_extra;
    void *dialect_context;
    vp_mavlink_mission_change_policy_fn authorize_change;
    void *policy_context;
    vp_mavlink_mission_upload_config_t config;
    uint32_t next_upload_id;
    uint16_t expected_count;
    uint16_t expected_sequence;
    uint8_t retries;
    uint64_t last_request_us;
    bool request_time_valid;
    bool upload_active;
    bool download_active;
    uint16_t download_count;
    bool completed_item_valid;
    uint16_t completed_item_sequence;
    uint8_t next_tx_sequence;
    uint32_t accepted_uploads;
    uint32_t rejected_uploads;
    uint32_t storage_failures;
    vp_mission_storage_t mission_storage;
    vp_mission_t *storage_workspace;
    bool persistence_enabled;
    bool storage_restore_failed;
} vp_mavlink_mission_upload_t;

vp_result_t vp_mavlink_mission_upload_initialize(
    vp_mavlink_mission_upload_t *upload,
    vp_mission_t *mission,
    vp_mavlink_tx_queue_t *tx_queue,
    const vp_mavlink_identity_t *identity,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    const vp_mavlink_mission_upload_config_t *config,
    vp_mavlink_mission_change_policy_fn authorize_change,
    void *policy_context);

/* Optional durable commit path. The storage callbacks must replace complete
 * snapshots atomically; workspace is caller-owned and distinct from mission. */
vp_result_t vp_mavlink_mission_upload_configure_storage(
    vp_mavlink_mission_upload_t *upload,
    const vp_mission_storage_t *storage,
    vp_mission_t *workspace);
/* Startup variant: restore and validate before enabling durable mission
 * changes. A backend read returning NOT_READY means no snapshot exists yet. */
vp_result_t vp_mavlink_mission_upload_restore_storage(
    vp_mavlink_mission_upload_t *upload,
    const vp_mission_storage_t *storage,
    vp_mission_t *workspace,
    bool *out_record_present);

/* Handles mission list download, waypoint upload/clear, and acknowledgments.
 * Call only after MAVLink source authentication and structural checks.
 * A waypoint mapping is restricted to NAV_WAYPOINT and supported global
 * altitude frames. */
vp_result_t vp_mavlink_mission_upload_handle(
    vp_mavlink_mission_upload_t *upload,
    const vp_mavlink_message_t *message,
    uint64_t now_us);

/* Retransmits the outstanding MISSION_REQUEST_INT on bounded retry cadence. */
vp_result_t vp_mavlink_mission_upload_poll(
    vp_mavlink_mission_upload_t *upload,
    uint64_t now_us);

/* Publish caller-scheduled current-sequence status (normally about 1 Hz). */
vp_result_t vp_mavlink_mission_upload_publish_current(
    vp_mavlink_mission_upload_t *upload,
    uint16_t current_sequence);

/* Publish one manager-reported waypoint-reached/mission-complete event. */
vp_result_t vp_mavlink_mission_upload_publish_event(
    vp_mavlink_mission_upload_t *upload,
    const vp_mission_update_result_t *update_result);

#endif /* VEGAPILOT_MAVLINK_MISSION_UPLOAD_H */
