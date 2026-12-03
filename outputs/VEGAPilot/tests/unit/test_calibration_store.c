#include "calibration_store.h"

#include <assert.h>
#include <string.h>

typedef struct {
    vp_calibration_store_kind_t kind;
    uint32_t id;
    uint16_t length;
    uint8_t record[VP_CALIBRATION_STORE_MAX_RECORD_SIZE];
    bool fail_write;
} fake_store_t;

static vp_result_t fake_read(void *context, vp_calibration_store_kind_t kind,
                             uint32_t id, uint8_t *out, uint16_t capacity,
                             uint16_t *out_length)
{
    fake_store_t *s = (fake_store_t *)context;
    if (s == NULL || out == NULL || out_length == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (s->length == 0U || s->kind != kind || s->id != id) return VP_RESULT_NOT_READY;
    if (capacity < s->length) return VP_RESULT_INVALID_ARGUMENT;
    memcpy(out, s->record, s->length); *out_length = s->length;
    return VP_RESULT_OK;
}

static vp_result_t fake_write(void *context, vp_calibration_store_kind_t kind,
                              uint32_t id, const uint8_t *record, uint16_t length)
{
    fake_store_t *s = (fake_store_t *)context;
    if (s == NULL || record == NULL || id == 0U ||
        length > VP_CALIBRATION_STORE_MAX_RECORD_SIZE) return VP_RESULT_INVALID_ARGUMENT;
    if (s->fail_write) return VP_RESULT_IO_ERROR;
    memcpy(s->record, record, length); s->kind = kind; s->id = id; s->length = length;
    return VP_RESULT_OK;
}

static vp_receiver_calibration_profile_t receiver_profile(void)
{
    vp_receiver_calibration_profile_t p;
    memset(&p, 0, sizeof(p));
    p.format_version = VP_RECEIVER_CALIBRATION_FORMAT_VERSION;
    p.receiver_instance_id = 12U; p.calibrated = true; p.channel_count = 8U;
    p.roll_channel = 0U; p.pitch_channel = 1U; p.yaw_channel = 2U; p.throttle_channel = 3U;
    p.roll.minimum = p.pitch.minimum = p.yaw.minimum = 200U;
    p.roll.center = p.pitch.center = p.yaw.center = 1000U;
    p.roll.maximum = p.pitch.maximum = p.yaw.maximum = 1800U;
    p.throttle_minimum = 200U; p.throttle_maximum = 1800U;
    return p;
}

int main(void)
{
    fake_store_t fake;
    vp_calibration_storage_t storage;
    vp_receiver_calibration_validation_t rv = {12U, 8U, 2047U};
    vp_receiver_calibration_profile_t rp = receiver_profile(), rloaded, rbefore;
    vp_sensor_calibration_validation_t sv = {
        VP_SENSOR_CALIBRATION_ACCELEROMETER, 22U, 10.0f, 4.0f, 0.01f, 100.0f
    };
    vp_sensor_calibration_profile_t sp, sloaded;

    memset(&fake, 0, sizeof(fake));
    storage.context = &fake; storage.read = fake_read; storage.write = fake_write;
    assert(vp_calibration_store_receiver(&storage, &rv, &rp) == VP_RESULT_OK);
    memset(&rloaded, 0xA5, sizeof(rloaded));
    assert(vp_calibration_load_receiver(&storage, &rv, &rloaded) == VP_RESULT_OK);
    assert(rloaded.receiver_instance_id == rp.receiver_instance_id && rloaded.roll.center == rp.roll.center);
    fake.record[16] ^= 1U;
    rbefore = rloaded;
    assert(vp_calibration_load_receiver(&storage, &rv, &rloaded) == VP_RESULT_DATA_INVALID);
    assert(memcmp(&rloaded, &rbefore, sizeof(rloaded)) == 0);

    memset(&sp, 0, sizeof(sp));
    sp.format_version = VP_SENSOR_CALIBRATION_FORMAT_VERSION;
    sp.kind = VP_SENSOR_CALIBRATION_ACCELEROMETER; sp.sensor_instance_id = 22U;
    sp.calibrated = true; sp.correction_matrix[0][0] = 1.0f;
    sp.correction_matrix[1][1] = 1.0f; sp.correction_matrix[2][2] = 1.0f;
    assert(vp_calibration_store_sensor(&storage, &sv, &sp) == VP_RESULT_OK);
    assert(vp_calibration_load_sensor(&storage, &sv, &sloaded) == VP_RESULT_OK);
    assert(sloaded.sensor_instance_id == sp.sensor_instance_id && sloaded.calibrated);
    fake.fail_write = true;
    assert(vp_calibration_store_sensor(&storage, &sv, &sp) == VP_RESULT_IO_ERROR);
    return 0;
}
