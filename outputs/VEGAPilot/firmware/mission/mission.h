#ifndef VEGAPILOT_MISSION_H
#define VEGAPILOT_MISSION_H

#include "../navigation/navigation.h"

#define VP_MISSION_MAX_WAYPOINTS 32U

typedef struct {
    vp_geodetic_position_t position;
    float acceptance_radius_m; /* Horizontal local-NED distance. */
    float vertical_acceptance_radius_m; /* Absolute local-NED down error. */
    float maximum_speed_m_s; /* Total local-NED velocity norm at arrival. */
    uint64_t timeout_us;
} vp_mission_waypoint_t;

typedef enum {
    VP_MISSION_STATE_EMPTY = 0,
    VP_MISSION_STATE_UPLOADING,
    VP_MISSION_STATE_READY,
    VP_MISSION_STATE_ACTIVE,
    VP_MISSION_STATE_COMPLETE,
    VP_MISSION_STATE_ABORTED
} vp_mission_state_t;

typedef enum {
    VP_MISSION_ERROR_NONE = 0,
    VP_MISSION_ERROR_INVALID_ARGUMENT,
    VP_MISSION_ERROR_CAPACITY,
    VP_MISSION_ERROR_SEQUENCE,
    VP_MISSION_ERROR_WAYPOINT_INVALID,
    VP_MISSION_ERROR_TIMEOUT,
    VP_MISSION_ERROR_INCOMPLETE,
    VP_MISSION_ERROR_START_NOT_READY,
    VP_MISSION_ERROR_NAVIGATION_INVALID,
    VP_MISSION_ERROR_MODE_EXIT,
    VP_MISSION_ERROR_ABORTED
} vp_mission_error_t;

typedef enum {
    VP_MISSION_EVENT_NONE = 0,
    VP_MISSION_EVENT_WAYPOINT_REACHED,
    VP_MISSION_EVENT_MISSION_COMPLETE,
    VP_MISSION_EVENT_MISSION_ABORTED
} vp_mission_event_t;

typedef enum {
    VP_MISSION_ACTION_NONE = 0,
    VP_MISSION_ACTION_REQUEST_RTL,
    VP_MISSION_ACTION_REQUEST_LAND,
    VP_MISSION_ACTION_NO_SAFE_GUIDANCE
} vp_mission_recommendation_t;

typedef struct {
    uint16_t maximum_waypoints; /* 5..VP_MISSION_MAX_WAYPOINTS */
    uint64_t upload_timeout_us; /* Inactivity timeout; caller supplies monotonic time. */
} vp_mission_config_t;

typedef struct {
    bool valid_committed_mission;
    bool estimator_valid;
    bool navigation_valid;
    bool home_valid;
    bool prearm_conditions_valid;
    bool actuator_healthy;
    bool auto_mission_mode_selected;
} vp_mission_start_eligibility_t;

typedef struct {
    bool auto_mission_mode_active;
    bool navigation_valid;
    float horizontal_distance_to_waypoint_m;
    float vertical_distance_to_waypoint_m;
    float speed_m_s;
    bool required_conditions_met;
    bool rtl_guidance_ready;
    bool land_guidance_ready;
    uint64_t now_us;
} vp_mission_update_input_t;

typedef struct {
    vp_mission_event_t event;
    vp_mission_error_t error;
    vp_mission_recommendation_t recommendation;
    uint16_t current_sequence;
    uint16_t completed_count;
} vp_mission_update_result_t;

typedef struct {
    vp_mission_state_t state;
    vp_mission_error_t last_error;
    uint16_t committed_count;
    uint16_t upload_expected_count;
    uint16_t upload_received_count;
    uint32_t upload_id;
    bool upload_active;
} vp_mission_status_t;

typedef struct {
    vp_mission_config_t config;
    vp_mission_waypoint_t committed[VP_MISSION_MAX_WAYPOINTS];
    vp_mission_waypoint_t candidate[VP_MISSION_MAX_WAYPOINTS];
    uint16_t committed_count;
    uint16_t candidate_count;
    uint16_t next_candidate_sequence;
    uint16_t current_sequence;
    uint32_t upload_id;
    uint64_t last_upload_activity_us;
    uint64_t waypoint_started_us;
    bool upload_active;
    bool previous_upload_item_valid;
    vp_mission_waypoint_t previous_upload_item;
    vp_mission_state_t state;
    vp_mission_error_t last_error;
} vp_mission_t;

vp_result_t vp_mission_initialize(vp_mission_t *mission,
                                  const vp_mission_config_t *config);
/* Shared validator for mission adapters and persistence codecs. */
vp_result_t vp_mission_waypoint_validate(
    const vp_mission_waypoint_t *waypoint);

/* Transactional upload: begin, send zero-based sequential items, then commit.
 * Repeating the immediately previous identical item is an idempotent retry.
 */
vp_result_t vp_mission_upload_begin(vp_mission_t *mission,
                                    uint32_t upload_id,
                                    uint16_t expected_count,
                                    uint64_t now_us);
vp_result_t vp_mission_upload_item(vp_mission_t *mission,
                                   uint32_t upload_id,
                                   uint16_t sequence,
                                   const vp_mission_waypoint_t *waypoint,
                                   uint64_t now_us);
vp_result_t vp_mission_upload_commit(vp_mission_t *mission,
                                     uint32_t upload_id,
                                     uint64_t now_us);
void vp_mission_upload_cancel(vp_mission_t *mission);

/* Clear committed and candidate plans only while the vehicle is disarmed. */
vp_result_t vp_mission_clear(vp_mission_t *mission, bool vehicle_disarmed);

vp_result_t vp_mission_readback(const vp_mission_t *mission,
                                uint16_t sequence,
                                vp_mission_waypoint_t *out_waypoint);
vp_result_t vp_mission_get_status(const vp_mission_t *mission,
                                  vp_mission_status_t *out_status);

vp_result_t vp_mission_start(vp_mission_t *mission,
                             const vp_mission_start_eligibility_t *eligibility,
                             uint64_t now_us);
vp_result_t vp_mission_update(vp_mission_t *mission,
                              const vp_mission_update_input_t *input,
                              vp_mission_update_result_t *out_result);
vp_result_t vp_mission_abort(vp_mission_t *mission,
                             bool navigation_valid,
                             bool rtl_guidance_ready,
                             bool land_guidance_ready,
                             vp_mission_update_result_t *out_result);

#endif /* VEGAPILOT_MISSION_H */
