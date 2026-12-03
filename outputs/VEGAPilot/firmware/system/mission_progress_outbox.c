#include "mission_progress_outbox.h"

#include <string.h>

static bool metadata_valid(const vp_mission_progress_outbox_t *outbox)
{
    uint32_t expected_write_index;
    if (outbox->read_index >= VP_MISSION_MAX_WAYPOINTS ||
        outbox->write_index >= VP_MISSION_MAX_WAYPOINTS ||
        outbox->count > VP_MISSION_MAX_WAYPOINTS ||
        outbox->last_observed_completed_count > VP_MISSION_MAX_WAYPOINTS) {
        return false;
    }
    expected_write_index =
        ((uint32_t)outbox->read_index + outbox->count) %
        VP_MISSION_MAX_WAYPOINTS;
    return outbox->write_index == expected_write_index &&
           (outbox->has_observed_event ||
            outbox->last_observed_completed_count == 0U) &&
           (!outbox->has_observed_event ||
            outbox->last_observed_completed_count != 0U);
}

vp_result_t vp_mission_progress_outbox_initialize(
    vp_mission_progress_outbox_t *outbox,
    const uint16_t completed_count)
{
    if (outbox == 0 || completed_count > VP_MISSION_MAX_WAYPOINTS) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(outbox, 0, sizeof(*outbox));
    outbox->last_observed_completed_count = completed_count;
    outbox->has_observed_event = completed_count != 0U;
    return VP_RESULT_OK;
}

vp_result_t vp_mission_progress_outbox_observe(
    vp_mission_progress_outbox_t *outbox,
    const vp_mission_update_result_t *update,
    const uint16_t committed_waypoint_count)
{
    uint16_t expected_completed_count;

    if (outbox == 0 || update == 0 ||
        committed_waypoint_count > VP_MISSION_MAX_WAYPOINTS) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!metadata_valid(outbox)) return VP_RESULT_DATA_INVALID;
    if ((int32_t)update->event < (int32_t)VP_MISSION_EVENT_NONE ||
        update->event > VP_MISSION_EVENT_MISSION_ABORTED) {
        return VP_RESULT_DATA_INVALID;
    }
    if (update->event == VP_MISSION_EVENT_NONE ||
        update->event == VP_MISSION_EVENT_MISSION_ABORTED) {
        return VP_RESULT_NOT_READY;
    }
    if (update->event != VP_MISSION_EVENT_WAYPOINT_REACHED &&
        update->event != VP_MISSION_EVENT_MISSION_COMPLETE) {
        return VP_RESULT_DATA_INVALID;
    }
    if (committed_waypoint_count == 0U ||
        update->completed_count == 0U ||
        update->completed_count > committed_waypoint_count ||
        update->current_sequence != update->completed_count ||
        (update->event == VP_MISSION_EVENT_MISSION_COMPLETE &&
         update->completed_count != committed_waypoint_count) ||
        (update->event == VP_MISSION_EVENT_WAYPOINT_REACHED &&
         update->completed_count >= committed_waypoint_count)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (outbox->has_observed_event &&
        update->completed_count <= outbox->last_observed_completed_count) {
        return VP_RESULT_NOT_READY;
    }
    expected_completed_count = outbox->has_observed_event
        ? (uint16_t)(outbox->last_observed_completed_count + 1U)
        : 1U;
    if (update->completed_count != expected_completed_count) {
        return VP_RESULT_DATA_INVALID;
    }
    if (outbox->count >= VP_MISSION_MAX_WAYPOINTS) {
        return VP_RESULT_NOT_READY;
    }

    outbox->events[outbox->write_index] = *update;
    outbox->write_index = (uint16_t)((outbox->write_index + 1U) %
                                     VP_MISSION_MAX_WAYPOINTS);
    outbox->count++;
    outbox->last_observed_completed_count = update->completed_count;
    outbox->has_observed_event = true;
    return VP_RESULT_OK;
}

vp_result_t vp_mission_progress_outbox_publish_one(
    vp_mission_progress_outbox_t *outbox,
    vp_mavlink_mission_upload_t *mission_upload)
{
    vp_result_t result;
    if (outbox == 0 || mission_upload == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!metadata_valid(outbox)) return VP_RESULT_DATA_INVALID;
    if (outbox->count == 0U) return VP_RESULT_NOT_READY;

    result = vp_mavlink_mission_upload_publish_event(
        mission_upload, &outbox->events[outbox->read_index]);
    if (result != VP_RESULT_OK) return result;

    outbox->read_index = (uint16_t)((outbox->read_index + 1U) %
                                    VP_MISSION_MAX_WAYPOINTS);
    outbox->count--;
    return VP_RESULT_OK;
}
