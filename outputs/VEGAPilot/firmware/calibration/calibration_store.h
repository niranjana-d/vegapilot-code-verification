#ifndef VEGAPILOT_CALIBRATION_STORE_H
#define VEGAPILOT_CALIBRATION_STORE_H

#include "receiver_calibration.h"
#include "sensor_calibration.h"

#define VP_CALIBRATION_STORE_MAX_RECORD_SIZE VP_RECEIVER_CALIBRATION_RECORD_SIZE

typedef enum {
    VP_CALIBRATION_STORE_ACCELEROMETER = 1,
    VP_CALIBRATION_STORE_GYROSCOPE = 2,
    VP_CALIBRATION_STORE_MAGNETOMETER = 3,
    VP_CALIBRATION_STORE_RECEIVER = 4
} vp_calibration_store_kind_t;

/* Backend writes must replace one complete record atomically. Storage layout,
 * wear policy, encryption, and recovery remain platform responsibilities. */
typedef vp_result_t (*vp_calibration_store_read_fn)(
    void *context, vp_calibration_store_kind_t kind, uint32_t instance_id,
    uint8_t *out_record, uint16_t capacity, uint16_t *out_length);
typedef vp_result_t (*vp_calibration_store_write_fn)(
    void *context, vp_calibration_store_kind_t kind, uint32_t instance_id,
    const uint8_t *record, uint16_t length);

typedef struct {
    void *context;
    vp_calibration_store_read_fn read;
    vp_calibration_store_write_fn write;
} vp_calibration_storage_t;

vp_result_t vp_calibration_store_sensor(
    const vp_calibration_storage_t *storage,
    const vp_sensor_calibration_validation_t *validation,
    const vp_sensor_calibration_profile_t *profile);
vp_result_t vp_calibration_load_sensor(
    const vp_calibration_storage_t *storage,
    const vp_sensor_calibration_validation_t *validation,
    vp_sensor_calibration_profile_t *out_profile);
vp_result_t vp_calibration_store_receiver(
    const vp_calibration_storage_t *storage,
    const vp_receiver_calibration_validation_t *validation,
    const vp_receiver_calibration_profile_t *profile);
vp_result_t vp_calibration_load_receiver(
    const vp_calibration_storage_t *storage,
    const vp_receiver_calibration_validation_t *validation,
    vp_receiver_calibration_profile_t *out_profile);

#endif
