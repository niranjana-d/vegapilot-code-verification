#include "gnss_ekf_binding.h"

#include <math.h>
#include <string.h>

static bool vp_gnss_ekf_valid_variance(vp_vec3f_t variance)
{
    return isfinite(variance.x) && variance.x > 0.0f &&
           isfinite(variance.y) && variance.y > 0.0f &&
           isfinite(variance.z) && variance.z > 0.0f;
}

static bool vp_gnss_ekf_valid_velocity(vp_vec3f_t velocity)
{
    return isfinite(velocity.x) && isfinite(velocity.y) &&
           isfinite(velocity.z);
}

vp_result_t vp_gnss_ekf_binding_init(
    vp_gnss_ekf_binding_t *binding,
    const vp_gnss_ekf_binding_config_t *config)
{
    if (binding == NULL || config == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!vp_gnss_ekf_valid_variance(config->position_variance_ned_m2) ||
        !vp_gnss_ekf_valid_variance(config->velocity_variance_ned_m2_s2) ||
        config->maximum_health_age_us == 0U ||
        !isfinite(config->maximum_horizontal_accuracy_m) ||
        config->maximum_horizontal_accuracy_m <= 0.0f ||
        !isfinite(config->maximum_vertical_accuracy_m) ||
        config->maximum_vertical_accuracy_m <= 0.0f) {
        return VP_RESULT_DATA_INVALID;
    }
    memset(binding, 0, sizeof(*binding));
    binding->config = *config;
    return VP_RESULT_OK;
}

vp_result_t vp_gnss_ekf_binding_apply(
    vp_gnss_ekf_binding_t *binding,
    const vp_navigation_t *navigation,
    const vp_gnss_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_t *ekf,
    vp_gnss_ekf_binding_output_t *out_output)
{
    const uint32_t required_fields = VP_GNSS_HAS_POSITION |
                                     VP_GNSS_HAS_ALTITUDE |
                                     VP_GNSS_HAS_FIX;
    const uint32_t accuracy_fields = VP_GNSS_HAS_HORIZONTAL_ACCURACY |
                                     VP_GNSS_HAS_VERTICAL_ACCURACY;
    vp_geodetic_position_t geodetic;
    vp_vec3f_t position_ned;
    const bool has_velocity = sample != NULL &&
        (sample->valid_fields & VP_GNSS_HAS_VELOCITY_NED) != 0U;
    const uint32_t sample_accuracy_fields = sample == NULL ? 0U :
        sample->valid_fields & accuracy_fields;
    const bool has_accuracy = sample_accuracy_fields == accuracy_fields;
    vp_result_t result;

    uint32_t health_required_fields = required_fields;

    if (binding == NULL || navigation == NULL || sample == NULL ||
        health == NULL || ekf == NULL || out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    if ((int32_t)health->status < (int32_t)VP_SENSOR_HEALTH_UNKNOWN ||
        health->status > VP_SENSOR_HEALTH_FAULT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (has_velocity) {
        health_required_fields |= VP_GNSS_HAS_VELOCITY_NED;
    }
    if (sample_accuracy_fields != 0U && sample_accuracy_fields != accuracy_fields) {
        return VP_RESULT_DATA_INVALID;
    }
    if (has_accuracy) {
        health_required_fields |= accuracy_fields;
    } else if (!binding->config.allow_configured_accuracy_fallback) {
        return VP_RESULT_NOT_READY;
    }
    if (!health->has_sample || health->status != VP_SENSOR_HEALTH_HEALTHY ||
        health->last_result != VP_RESULT_OK ||
        health->sample_age_us > binding->config.maximum_health_age_us) {
        return VP_RESULT_NOT_READY;
    }
    if (health->sample_time_us != sample->header.sample_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    if ((health->last_valid_fields & accuracy_fields) !=
        sample_accuracy_fields) {
        return VP_RESULT_DATA_INVALID;
    }
    if ((health->last_valid_fields & health_required_fields) !=
        health_required_fields) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }
    if (!sample->header.timestamp_valid ||
        (sample->valid_fields & required_fields) != required_fields ||
        (sample->fix != VP_GNSS_FIX_3D &&
         sample->fix != VP_GNSS_FIX_OTHER_VALID) ||
        sample->header.sample_time_us != ekf->last_imu_time_us ||
        (has_velocity && !vp_gnss_ekf_valid_velocity(
                             sample->velocity_ned_m_s))) {
        return VP_RESULT_DATA_INVALID;
    }
    if (has_accuracy) {
        if (!isfinite(sample->horizontal_accuracy_m) ||
            !isfinite(sample->vertical_accuracy_m) ||
            sample->horizontal_accuracy_m <= 0.0f ||
            sample->vertical_accuracy_m <= 0.0f) {
            return VP_RESULT_DATA_INVALID;
        }
        if (sample->horizontal_accuracy_m >
                binding->config.maximum_horizontal_accuracy_m ||
            sample->vertical_accuracy_m >
                binding->config.maximum_vertical_accuracy_m) {
            return VP_RESULT_NOT_READY;
        }
    }

    geodetic.latitude_deg = sample->latitude_deg;
    geodetic.longitude_deg = sample->longitude_deg;
    geodetic.altitude_m = sample->altitude_m;
    geodetic.altitude_reference = sample->altitude_reference;
    result = vp_navigation_geodetic_to_ned(navigation, &geodetic,
                                           &position_ned);
    if (result != VP_RESULT_OK) {
        return result;
    }

    /* Apply to caller-owned scratch and commit only if all requested updates
     * pass the EKF's epoch, innovation, and covariance checks. */
    binding->candidate = *ekf;
    result = vp_ekf_update_position_ned(
        &binding->candidate, sample->header.sample_time_us, position_ned,
        binding->config.position_variance_ned_m2);
    if (result != VP_RESULT_OK) {
        return result;
    }
    if (has_velocity) {
        result = vp_ekf_update_velocity_ned(
            &binding->candidate, sample->header.sample_time_us,
            sample->velocity_ned_m_s,
            binding->config.velocity_variance_ned_m2_s2);
        if (result != VP_RESULT_OK) {
            return result;
        }
    }

    *ekf = binding->candidate;
    out_output->position_ned_m = position_ned;
    out_output->position_applied = true;
    out_output->velocity_applied = has_velocity;
    out_output->accuracy_fallback_used = !has_accuracy;
    return VP_RESULT_OK;
}

vp_result_t vp_gnss_ekf_binding_apply_recorded(
    vp_gnss_ekf_binding_t *binding,
    const vp_navigation_t *navigation,
    const vp_gnss_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entry,
    vp_gnss_ekf_binding_output_t *out_output)
{
    const uint32_t required_fields = VP_GNSS_HAS_POSITION |
                                     VP_GNSS_HAS_ALTITUDE |
                                     VP_GNSS_HAS_FIX;
    const uint32_t accuracy_fields = VP_GNSS_HAS_HORIZONTAL_ACCURACY |
                                     VP_GNSS_HAS_VERTICAL_ACCURACY;
    const bool has_velocity = sample != NULL &&
        (sample->valid_fields & VP_GNSS_HAS_VELOCITY_NED) != 0U;
    const uint32_t sample_accuracy_fields = sample == NULL ? 0U :
        sample->valid_fields & accuracy_fields;
    const bool has_accuracy = sample_accuracy_fields == accuracy_fields;
    uint32_t health_required_fields = required_fields;
    vp_geodetic_position_t geodetic;
    vp_vec3f_t position_ned;
    vp_ekf_history_event_t event = {0};
    vp_result_t result;

    if (binding == NULL || navigation == NULL || sample == NULL ||
        health == NULL || history == NULL || ekf == NULL ||
        staging_entry == NULL || out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    if ((int32_t)health->status < (int32_t)VP_SENSOR_HEALTH_UNKNOWN ||
        health->status > VP_SENSOR_HEALTH_FAULT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (has_velocity) {
        health_required_fields |= VP_GNSS_HAS_VELOCITY_NED;
    }
    if (sample_accuracy_fields != 0U && sample_accuracy_fields != accuracy_fields) {
        return VP_RESULT_DATA_INVALID;
    }
    if (has_accuracy) {
        health_required_fields |= accuracy_fields;
    } else if (!binding->config.allow_configured_accuracy_fallback) {
        return VP_RESULT_NOT_READY;
    }
    if (!health->has_sample || health->status != VP_SENSOR_HEALTH_HEALTHY ||
        health->last_result != VP_RESULT_OK ||
        health->sample_age_us > binding->config.maximum_health_age_us) {
        return VP_RESULT_NOT_READY;
    }
    if (health->sample_time_us != sample->header.sample_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    if ((health->last_valid_fields & accuracy_fields) !=
            sample_accuracy_fields ||
        (health->last_valid_fields & health_required_fields) !=
            health_required_fields) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }
    if (!sample->header.timestamp_valid ||
        (sample->valid_fields & required_fields) != required_fields ||
        (sample->fix != VP_GNSS_FIX_3D &&
         sample->fix != VP_GNSS_FIX_OTHER_VALID) ||
        (has_velocity && !vp_gnss_ekf_valid_velocity(
                             sample->velocity_ned_m_s))) {
        return VP_RESULT_DATA_INVALID;
    }
    if (has_accuracy) {
        if (!isfinite(sample->horizontal_accuracy_m) ||
            !isfinite(sample->vertical_accuracy_m) ||
            sample->horizontal_accuracy_m <= 0.0f ||
            sample->vertical_accuracy_m <= 0.0f) {
            return VP_RESULT_DATA_INVALID;
        }
        if (sample->horizontal_accuracy_m >
                binding->config.maximum_horizontal_accuracy_m ||
            sample->vertical_accuracy_m >
                binding->config.maximum_vertical_accuracy_m) {
            return VP_RESULT_NOT_READY;
        }
    }
    geodetic.latitude_deg = sample->latitude_deg;
    geodetic.longitude_deg = sample->longitude_deg;
    geodetic.altitude_m = sample->altitude_m;
    geodetic.altitude_reference = sample->altitude_reference;
    result = vp_navigation_geodetic_to_ned(navigation, &geodetic,
                                           &position_ned);
    if (result != VP_RESULT_OK) {
        return result;
    }
    event.type = VP_EKF_HISTORY_EVENT_GNSS_POSITION_VELOCITY;
    event.measurement = position_ned;
    event.variance = binding->config.position_variance_ned_m2;
    event.has_secondary_measurement = has_velocity;
    if (has_velocity) {
        event.secondary_measurement = sample->velocity_ned_m_s;
        event.secondary_variance =
            binding->config.velocity_variance_ned_m2_s2;
    }
    result = vp_ekf_history_apply_current_event(
        history, sample->header.sample_time_us, &event, ekf,
        &binding->candidate, staging_entry);
    if (result != VP_RESULT_OK) {
        return result;
    }
    out_output->position_ned_m = position_ned;
    out_output->position_applied = true;
    out_output->velocity_applied = has_velocity;
    out_output->accuracy_fallback_used = !has_accuracy;
    return VP_RESULT_OK;
}

vp_result_t vp_gnss_ekf_binding_apply_delayed(
    vp_gnss_ekf_binding_t *binding,
    const vp_navigation_t *navigation,
    const vp_gnss_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entries,
    uint32_t staging_capacity,
    vp_gnss_ekf_binding_output_t *out_output)
{
    const uint32_t required_fields = VP_GNSS_HAS_POSITION |
                                     VP_GNSS_HAS_ALTITUDE |
                                     VP_GNSS_HAS_FIX;
    const uint32_t accuracy_fields = VP_GNSS_HAS_HORIZONTAL_ACCURACY |
                                     VP_GNSS_HAS_VERTICAL_ACCURACY;
    const bool has_velocity = sample != NULL &&
        (sample->valid_fields & VP_GNSS_HAS_VELOCITY_NED) != 0U;
    const uint32_t sample_accuracy_fields = sample == NULL ? 0U :
        sample->valid_fields & accuracy_fields;
    const bool has_accuracy = sample_accuracy_fields == accuracy_fields;
    uint32_t health_required_fields = required_fields;
    vp_geodetic_position_t geodetic;
    vp_vec3f_t position_ned;
    vp_ekf_history_event_t event = {0};
    vp_result_t result;

    if (binding == NULL || navigation == NULL || sample == NULL ||
        health == NULL || history == NULL || ekf == NULL ||
        staging_entries == NULL || out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    if ((int32_t)health->status < (int32_t)VP_SENSOR_HEALTH_UNKNOWN ||
        health->status > VP_SENSOR_HEALTH_FAULT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (has_velocity) {
        health_required_fields |= VP_GNSS_HAS_VELOCITY_NED;
    }
    if (sample_accuracy_fields != 0U && sample_accuracy_fields != accuracy_fields) {
        return VP_RESULT_DATA_INVALID;
    }
    if (has_accuracy) {
        health_required_fields |= accuracy_fields;
    } else if (!binding->config.allow_configured_accuracy_fallback) {
        return VP_RESULT_NOT_READY;
    }
    if (!health->has_sample || health->status != VP_SENSOR_HEALTH_HEALTHY ||
        health->last_result != VP_RESULT_OK ||
        health->sample_age_us > binding->config.maximum_health_age_us) {
        return VP_RESULT_NOT_READY;
    }
    if (health->sample_time_us != sample->header.sample_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    if ((health->last_valid_fields & accuracy_fields) !=
        sample_accuracy_fields ||
        (health->last_valid_fields & health_required_fields) !=
            health_required_fields) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }
    if (!sample->header.timestamp_valid ||
        (sample->valid_fields & required_fields) != required_fields ||
        (sample->fix != VP_GNSS_FIX_3D &&
         sample->fix != VP_GNSS_FIX_OTHER_VALID) ||
        (has_velocity &&
         !vp_gnss_ekf_valid_velocity(sample->velocity_ned_m_s))) {
        return VP_RESULT_DATA_INVALID;
    }
    if (has_accuracy) {
        if (!isfinite(sample->horizontal_accuracy_m) ||
            !isfinite(sample->vertical_accuracy_m) ||
            sample->horizontal_accuracy_m <= 0.0f ||
            sample->vertical_accuracy_m <= 0.0f) {
            return VP_RESULT_DATA_INVALID;
        }
        if (sample->horizontal_accuracy_m >
                binding->config.maximum_horizontal_accuracy_m ||
            sample->vertical_accuracy_m >
                binding->config.maximum_vertical_accuracy_m) {
            return VP_RESULT_NOT_READY;
        }
    }

    geodetic.latitude_deg = sample->latitude_deg;
    geodetic.longitude_deg = sample->longitude_deg;
    geodetic.altitude_m = sample->altitude_m;
    geodetic.altitude_reference = sample->altitude_reference;
    result = vp_navigation_geodetic_to_ned(navigation, &geodetic,
                                           &position_ned);
    if (result != VP_RESULT_OK) {
        return result;
    }

    event.type = VP_EKF_HISTORY_EVENT_GNSS_POSITION_VELOCITY;
    event.measurement = position_ned;
    event.variance = binding->config.position_variance_ned_m2;
    event.has_secondary_measurement = has_velocity;
    if (has_velocity) {
        event.secondary_measurement = sample->velocity_ned_m_s;
        event.secondary_variance =
            binding->config.velocity_variance_ned_m_s2;
    }
    result = vp_ekf_history_replay_event(
        history, sample->header.sample_time_us, &event, ekf,
        &binding->candidate, staging_entries, staging_capacity);
    if (result != VP_RESULT_OK) {
        return result;
    }

    out_output->position_ned_m = position_ned;
    out_output->position_applied = true;
    out_output->velocity_applied = has_velocity;
    out_output->accuracy_fallback_used = !has_accuracy;
    return VP_RESULT_OK;
}
