#ifndef VEGAPILOT_SYSTEM_MISSION_PROGRESS_OUTBOX_H
#define VEGAPILOT_SYSTEM_MISSION_PROGRESS_OUTBOX_H

#include "../mission/mavlink_mission_upload.h"

typedef struct {
    vp_mission_update_result_t events[VP_MISSION_MAX_WAYPOINTS];
    uint16_t read_index;
    uint16_t write_index;
    uint16_t count;
    uint16_t last_observed_completed_count;
    bool has_observed_event;
} vp_mission_progress_outbox_t;

/* Start a mission's event sequence from the known completed-waypoint count. */
vp_result_t vp_mission_progress_outbox_initialize(
    vp_mission_progress_outbox_t *outbox,
    uint16_t completed_count);

/* Queue each newly committed waypoint/complete event exactly once. */
vp_result_t vp_mission_progress_outbox_observe(
    vp_mission_progress_outbox_t *outbox,
    const vp_mission_update_result_t *update,
    uint16_t committed_waypoint_count);

/* Attempts at most one event; a failed enqueue leaves it pending for retry. */
vp_result_t vp_mission_progress_outbox_publish_one(
    vp_mission_progress_outbox_t *outbox,
    vp_mavlink_mission_upload_t *mission_upload);

#endif
