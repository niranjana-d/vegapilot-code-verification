#include "mission.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool vp_mission_waypoint_valid(const vp_mission_waypoint_t *waypoint)
{
    const vp_geodetic_position_t *position;

    if (waypoint == NULL) {
        return false;
    }
    position = &waypoint->position;
    if (!isfinite(position->latitude_deg) || !isfinite(position->longitude_deg) ||
        !isfinite(position->altitude_m) || position->latitude_deg < -90.0 ||
        position->latitude_deg > 90.0 || position->longitude_deg < -180.0 ||
        position->longitude_deg > 180.0 ||
        !isfinite(waypoint->acceptance_radius_m) ||
        waypoint->acceptance_radius_m <= 0.0f ||
        !isfinite(waypoint->vertical_acceptance_radius_m) ||
        waypoint->vertical_acceptance_radius_m <= 0.0f ||
        !isfinite(waypoint->maximum_speed_m_s) ||
        waypoint->maximum_speed_m_s <= 0.0f || waypoint->timeout_us == 0U) {
        return false;
    }

    return position->altitude_reference == VP_ALTITUDE_REFERENCE_MSL ||
           position->altitude_reference == VP_ALTITUDE_REFERENCE_WGS84_ELLIPSOID ||
           position->altitude_reference == VP_ALTITUDE_REFERENCE_HOME_RELATIVE;
}

vp_result_t vp_mission_waypoint_validate(
    const vp_mission_waypoint_t *waypoint)
{
    if (waypoint == NULL) return VP_RESULT_INVALID_ARGUMENT;
    return vp_mission_waypoint_valid(waypoint)
        ? VP_RESULT_OK : VP_RESULT_DATA_INVALID;
}

static bool vp_mission_waypoint_equal(const vp_mission_waypoint_t *left,
                                      const vp_mission_waypoint_t *right)
{
    return left->position.latitude_deg == right->position.latitude_deg &&
           left->position.longitude_deg == right->position.longitude_deg &&
           left->position.altitude_m == right->position.altitude_m &&
           left->position.altitude_reference == right->position.altitude_reference &&
           left->acceptance_radius_m == right->acceptance_radius_m &&
           left->vertical_acceptance_radius_m ==
               right->vertical_acceptance_radius_m &&
           left->maximum_speed_m_s == right->maximum_speed_m_s &&
           left->timeout_us == right->timeout_us;
}

static void vp_mission_discard_candidate(vp_mission_t *mission,
                                         vp_mission_error_t error)
{
    mission->upload_active = false;
    mission->candidate_count = 0U;
    mission->next_candidate_sequence = 0U;
    mission->previous_upload_item_valid = false;
    memset(mission->candidate, 0, sizeof(mission->candidate));
    mission->state = mission->committed_count > 0U
        ? VP_MISSION_STATE_READY : VP_MISSION_STATE_EMPTY;
    mission->last_error = error;
}

static vp_mission_recommendation_t vp_mission_safe_recommendation(
    bool navigation_valid, bool rtl_ready, bool land_ready)
{
    if (!navigation_valid) {
        return land_ready ? VP_MISSION_ACTION_REQUEST_LAND
                          : VP_MISSION_ACTION_NO_SAFE_GUIDANCE;
    }
    if (rtl_ready) {
        return VP_MISSION_ACTION_REQUEST_RTL;
    }
    if (land_ready) {
        return VP_MISSION_ACTION_REQUEST_LAND;
    }
    return VP_MISSION_ACTION_NO_SAFE_GUIDANCE;
}

static void vp_mission_abort_state(vp_mission_t *mission,
                                   vp_mission_error_t error,
                                   bool navigation_valid,
                                   bool rtl_ready,
                                   bool land_ready,
                                   vp_mission_update_result_t *result)
{
    mission->state = VP_MISSION_STATE_ABORTED;
    mission->last_error = error;
    result->event = VP_MISSION_EVENT_MISSION_ABORTED;
    result->error = error;
    result->recommendation = vp_mission_safe_recommendation(
        navigation_valid, rtl_ready, land_ready);
    result->current_sequence = mission->current_sequence;
    result->completed_count = mission->current_sequence;
}

vp_result_t vp_mission_initialize(vp_mission_t *mission,
                                  const vp_mission_config_t *config)
{
    if (mission == NULL || config == NULL || config->maximum_waypoints < 5U ||
        config->maximum_waypoints > VP_MISSION_MAX_WAYPOINTS ||
        config->upload_timeout_us == 0U) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    memset(mission, 0, sizeof(*mission));
    mission->config = *config;
    mission->state = VP_MISSION_STATE_EMPTY;
    return VP_RESULT_OK;
}

vp_result_t vp_mission_upload_begin(vp_mission_t *mission,
                                    uint32_t upload_id,
                                    uint16_t expected_count,
                                    uint64_t now_us)
{
    if (mission == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (expected_count == 0U || expected_count > mission->config.maximum_waypoints) {
        mission->last_error = VP_MISSION_ERROR_CAPACITY;
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (mission->state == VP_MISSION_STATE_ACTIVE) {
        return VP_RESULT_NOT_READY;
    }

    /* Replacing an in-flight candidate never changes the committed mission. */
    memset(mission->candidate, 0, sizeof(mission->candidate));
    mission->candidate_count = expected_count;
    mission->next_candidate_sequence = 0U;
    mission->upload_id = upload_id;
    mission->last_upload_activity_us = now_us;
    mission->upload_active = true;
    mission->previous_upload_item_valid = false;
    mission->state = VP_MISSION_STATE_UPLOADING;
    mission->last_error = VP_MISSION_ERROR_NONE;
    return VP_RESULT_OK;
}

static vp_result_t vp_mission_check_upload(vp_mission_t *mission,
                                           uint32_t upload_id,
                                           uint64_t now_us)
{
    if (mission == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!mission->upload_active || mission->state != VP_MISSION_STATE_UPLOADING ||
        upload_id != mission->upload_id) {
        mission->last_error = VP_MISSION_ERROR_INVALID_ARGUMENT;
        return VP_RESULT_NOT_READY;
    }
    if (now_us < mission->last_upload_activity_us) {
        mission->last_error = VP_MISSION_ERROR_INVALID_ARGUMENT;
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (now_us - mission->last_upload_activity_us >= mission->config.upload_timeout_us) {
        vp_mission_discard_candidate(mission, VP_MISSION_ERROR_TIMEOUT);
        return VP_RESULT_NOT_READY;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_mission_upload_item(vp_mission_t *mission,
                                   uint32_t upload_id,
                                   uint16_t sequence,
                                   const vp_mission_waypoint_t *waypoint,
                                   uint64_t now_us)
{
    vp_result_t result;

    if (mission == NULL || waypoint == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_mission_check_upload(mission, upload_id, now_us);
    if (result != VP_RESULT_OK) {
        return result;
    }
    if (vp_mission_waypoint_validate(waypoint) != VP_RESULT_OK) {
        vp_mission_discard_candidate(mission, VP_MISSION_ERROR_WAYPOINT_INVALID);
        return VP_RESULT_DATA_INVALID;
    }
    if (sequence + 1U == mission->next_candidate_sequence &&
        mission->previous_upload_item_valid) {
        if (vp_mission_waypoint_equal(waypoint, &mission->previous_upload_item)) {
            mission->last_upload_activity_us = now_us;
            return VP_RESULT_OK; /* Idempotent retry of the last accepted item. */
        }
        vp_mission_discard_candidate(mission, VP_MISSION_ERROR_SEQUENCE);
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (sequence != mission->next_candidate_sequence ||
        sequence >= mission->candidate_count) {
        vp_mission_discard_candidate(mission, VP_MISSION_ERROR_SEQUENCE);
        return VP_RESULT_INVALID_ARGUMENT;
    }

    mission->candidate[sequence] = *waypoint;
    mission->previous_upload_item = *waypoint;
    mission->previous_upload_item_valid = true;
    mission->next_candidate_sequence++;
    mission->last_upload_activity_us = now_us;
    mission->last_error = VP_MISSION_ERROR_NONE;
    return VP_RESULT_OK;
}

vp_result_t vp_mission_upload_commit(vp_mission_t *mission,
                                     uint32_t upload_id,
                                     uint64_t now_us)
{
    vp_result_t result;
    uint16_t index;

    if (mission == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_mission_check_upload(mission, upload_id, now_us);
    if (result != VP_RESULT_OK) {
        return result;
    }
    if (mission->next_candidate_sequence != mission->candidate_count) {
        vp_mission_discard_candidate(mission, VP_MISSION_ERROR_INCOMPLETE);
        return VP_RESULT_NOT_READY;
    }
    for (index = 0U; index < mission->candidate_count; index++) {
        if (!vp_mission_waypoint_valid(&mission->candidate[index])) {
            vp_mission_discard_candidate(mission, VP_MISSION_ERROR_WAYPOINT_INVALID);
            return VP_RESULT_DATA_INVALID;
        }
    }

    memcpy(mission->committed, mission->candidate,
           (size_t)mission->candidate_count * sizeof(mission->candidate[0]));
    mission->committed_count = mission->candidate_count;
    mission->upload_active = false;
    mission->candidate_count = 0U;
    mission->next_candidate_sequence = 0U;
    mission->previous_upload_item_valid = false;
    mission->state = VP_MISSION_STATE_READY;
    mission->last_error = VP_MISSION_ERROR_NONE;
    return VP_RESULT_OK;
}

void vp_mission_upload_cancel(vp_mission_t *mission)
{
    if (mission == NULL || !mission->upload_active) {
        return;
    }
    mission->upload_active = false;
    mission->candidate_count = 0U;
    mission->next_candidate_sequence = 0U;
    mission->previous_upload_item_valid = false;
    memset(mission->candidate, 0, sizeof(mission->candidate));
    mission->state = mission->committed_count > 0U
        ? VP_MISSION_STATE_READY : VP_MISSION_STATE_EMPTY;
}

vp_result_t vp_mission_clear(vp_mission_t *mission, bool vehicle_disarmed)
{
    if (mission == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!vehicle_disarmed || mission->state == VP_MISSION_STATE_ACTIVE) {
        return VP_RESULT_NOT_READY;
    }
    memset(mission->committed, 0, sizeof(mission->committed));
    memset(mission->candidate, 0, sizeof(mission->candidate));
    memset(&mission->previous_upload_item, 0,
           sizeof(mission->previous_upload_item));
    mission->committed_count = 0U;
    mission->candidate_count = 0U;
    mission->next_candidate_sequence = 0U;
    mission->current_sequence = 0U;
    mission->upload_active = false;
    mission->previous_upload_item_valid = false;
    mission->last_error = VP_MISSION_ERROR_NONE;
    mission->state = VP_MISSION_STATE_EMPTY;
    return VP_RESULT_OK;
}

vp_result_t vp_mission_readback(const vp_mission_t *mission,
                                uint16_t sequence,
                                vp_mission_waypoint_t *out_waypoint)
{
    if (mission == NULL || out_waypoint == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (sequence >= mission->committed_count) {
        return VP_RESULT_NOT_READY;
    }
    *out_waypoint = mission->committed[sequence];
    return VP_RESULT_OK;
}

vp_result_t vp_mission_get_status(const vp_mission_t *mission,
                                  vp_mission_status_t *out_status)
{
    if (mission == NULL || out_status == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    out_status->state = mission->state;
    out_status->last_error = mission->last_error;
    out_status->committed_count = mission->committed_count;
    out_status->upload_expected_count = mission->upload_active
        ? mission->candidate_count : 0U;
    out_status->upload_received_count = mission->upload_active
        ? mission->next_candidate_sequence : 0U;
    out_status->upload_id = mission->upload_active ? mission->upload_id : 0U;
    out_status->upload_active = mission->upload_active;
    return VP_RESULT_OK;
}

vp_result_t vp_mission_start(vp_mission_t *mission,
                             const vp_mission_start_eligibility_t *eligibility,
                             uint64_t now_us)
{
    if (mission == NULL || eligibility == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (mission->committed_count == 0U || !eligibility->valid_committed_mission ||
        !eligibility->estimator_valid || !eligibility->navigation_valid ||
        !eligibility->home_valid || !eligibility->prearm_conditions_valid ||
        !eligibility->actuator_healthy || !eligibility->auto_mission_mode_selected) {
        mission->last_error = VP_MISSION_ERROR_START_NOT_READY;
        return VP_RESULT_NOT_READY;
    }
    if (mission->upload_active || mission->state == VP_MISSION_STATE_ACTIVE) {
        return VP_RESULT_NOT_READY;
    }
    mission->current_sequence = 0U;
    mission->waypoint_started_us = now_us;
    mission->state = VP_MISSION_STATE_ACTIVE;
    mission->last_error = VP_MISSION_ERROR_NONE;
    return VP_RESULT_OK;
}

vp_result_t vp_mission_update(vp_mission_t *mission,
                              const vp_mission_update_input_t *input,
                              vp_mission_update_result_t *out_result)
{
    const vp_mission_waypoint_t *waypoint;

    if (mission == NULL || input == NULL || out_result == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_result, 0, sizeof(*out_result));
    out_result->current_sequence = mission->current_sequence;
    out_result->completed_count = mission->current_sequence;
    if (mission->state != VP_MISSION_STATE_ACTIVE ||
        mission->current_sequence >= mission->committed_count) {
        return VP_RESULT_NOT_READY;
    }
    if (input->now_us < mission->waypoint_started_us) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!input->auto_mission_mode_active) {
        vp_mission_abort_state(mission, VP_MISSION_ERROR_MODE_EXIT,
                               input->navigation_valid,
                               input->rtl_guidance_ready,
                               input->land_guidance_ready, out_result);
        /* A mode change is owned by the central mode manager. */
        out_result->recommendation = VP_MISSION_ACTION_NONE;
        return VP_RESULT_OK;
    }
    if (!input->navigation_valid) {
        vp_mission_abort_state(mission, VP_MISSION_ERROR_NAVIGATION_INVALID,
                               false, false, input->land_guidance_ready,
                               out_result);
        return VP_RESULT_OK;
    }

    waypoint = &mission->committed[mission->current_sequence];
    if (input->now_us - mission->waypoint_started_us >= waypoint->timeout_us) {
        vp_mission_abort_state(mission, VP_MISSION_ERROR_TIMEOUT, true,
                               input->rtl_guidance_ready,
                               input->land_guidance_ready, out_result);
        return VP_RESULT_OK;
    }
    if (!isfinite(input->horizontal_distance_to_waypoint_m) ||
        input->horizontal_distance_to_waypoint_m < 0.0f ||
        !isfinite(input->vertical_distance_to_waypoint_m) ||
        input->vertical_distance_to_waypoint_m < 0.0f ||
        !isfinite(input->speed_m_s) || input->speed_m_s < 0.0f) {
        return VP_RESULT_DATA_INVALID;
    }
    if (input->horizontal_distance_to_waypoint_m <= waypoint->acceptance_radius_m &&
        input->vertical_distance_to_waypoint_m <=
            waypoint->vertical_acceptance_radius_m &&
        input->speed_m_s <= waypoint->maximum_speed_m_s &&
        input->required_conditions_met) {
        out_result->event = VP_MISSION_EVENT_WAYPOINT_REACHED;
        mission->current_sequence++;
        out_result->completed_count = mission->current_sequence;
        if (mission->current_sequence == mission->committed_count) {
            mission->state = VP_MISSION_STATE_COMPLETE;
            out_result->event = VP_MISSION_EVENT_MISSION_COMPLETE;
            out_result->current_sequence = mission->current_sequence;
            out_result->recommendation = vp_mission_safe_recommendation(
                true, input->rtl_guidance_ready, input->land_guidance_ready);
        } else {
            mission->waypoint_started_us = input->now_us;
            out_result->current_sequence = mission->current_sequence;
        }
    }
    return VP_RESULT_OK;
}

vp_result_t vp_mission_abort(vp_mission_t *mission,
                             bool navigation_valid,
                             bool rtl_guidance_ready,
                             bool land_guidance_ready,
                             vp_mission_update_result_t *out_result)
{
    if (mission == NULL || out_result == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (mission->state != VP_MISSION_STATE_ACTIVE) {
        return VP_RESULT_NOT_READY;
    }
    memset(out_result, 0, sizeof(*out_result));
    vp_mission_abort_state(mission, VP_MISSION_ERROR_ABORTED, navigation_valid,
                           rtl_guidance_ready, land_guidance_ready, out_result);
    return VP_RESULT_OK;
}
