#include "calibration_store.h"

static bool storage_can_write(const vp_calibration_storage_t *storage)
{
    return storage != NULL && storage->write != NULL;
}

static bool storage_can_read(const vp_calibration_storage_t *storage)
{
    return storage != NULL && storage->read != NULL;
}

vp_result_t vp_calibration_store_sensor(
    const vp_calibration_storage_t *storage,
    const vp_sensor_calibration_validation_t *validation,
    const vp_sensor_calibration_profile_t *profile)
{
    uint8_t record[VP_CALIBRATION_STORE_MAX_RECORD_SIZE];
    uint16_t length = 0U;
    vp_result_t result;
    if (!storage_can_write(storage) || validation == NULL || profile == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    result = vp_sensor_calibration_encode(validation, profile, record,
        sizeof(record), &length);
    if (result != VP_RESULT_OK) return result;
    return storage->write(storage->context,
        (vp_calibration_store_kind_t)profile->kind,
        profile->sensor_instance_id, record, length);
}

vp_result_t vp_calibration_load_sensor(
    const vp_calibration_storage_t *storage,
    const vp_sensor_calibration_validation_t *validation,
    vp_sensor_calibration_profile_t *out_profile)
{
    uint8_t record[VP_CALIBRATION_STORE_MAX_RECORD_SIZE];
    uint16_t length = 0U;
    vp_sensor_calibration_profile_t candidate;
    vp_result_t result;
    if (!storage_can_read(storage) || validation == NULL || out_profile == NULL ||
        validation->expected_sensor_instance_id == 0U)
        return VP_RESULT_INVALID_ARGUMENT;
    result = storage->read(storage->context,
        (vp_calibration_store_kind_t)validation->expected_kind,
        validation->expected_sensor_instance_id, record, sizeof(record), &length);
    if (result != VP_RESULT_OK) return result;
    result = vp_sensor_calibration_decode(validation, record, length, &candidate);
    if (result != VP_RESULT_OK) return result;
    *out_profile = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_calibration_store_receiver(
    const vp_calibration_storage_t *storage,
    const vp_receiver_calibration_validation_t *validation,
    const vp_receiver_calibration_profile_t *profile)
{
    uint8_t record[VP_CALIBRATION_STORE_MAX_RECORD_SIZE];
    uint16_t length = 0U;
    vp_result_t result;
    if (!storage_can_write(storage) || validation == NULL || profile == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    result = vp_receiver_calibration_encode(validation, profile, record,
        sizeof(record), &length);
    if (result != VP_RESULT_OK) return result;
    return storage->write(storage->context, VP_CALIBRATION_STORE_RECEIVER,
        profile->receiver_instance_id, record, length);
}

vp_result_t vp_calibration_load_receiver(
    const vp_calibration_storage_t *storage,
    const vp_receiver_calibration_validation_t *validation,
    vp_receiver_calibration_profile_t *out_profile)
{
    uint8_t record[VP_CALIBRATION_STORE_MAX_RECORD_SIZE];
    uint16_t length = 0U;
    vp_receiver_calibration_profile_t candidate;
    vp_result_t result;
    if (!storage_can_read(storage) || validation == NULL || out_profile == NULL ||
        validation->expected_receiver_instance_id == 0U)
        return VP_RESULT_INVALID_ARGUMENT;
    result = storage->read(storage->context, VP_CALIBRATION_STORE_RECEIVER,
        validation->expected_receiver_instance_id, record, sizeof(record), &length);
    if (result != VP_RESULT_OK) return result;
    result = vp_receiver_calibration_decode(validation, record, length, &candidate);
    if (result != VP_RESULT_OK) return result;
    *out_profile = candidate;
    return VP_RESULT_OK;
}
