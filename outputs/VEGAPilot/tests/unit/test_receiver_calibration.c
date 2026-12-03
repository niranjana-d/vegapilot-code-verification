#include "receiver_calibration.h"

#include <assert.h>
#include <string.h>

static vp_receiver_calibration_profile_t make_profile(void)
{
    vp_receiver_calibration_profile_t p;
    memset(&p, 0, sizeof(p));
    p.format_version = VP_RECEIVER_CALIBRATION_FORMAT_VERSION;
    p.receiver_instance_id = 7U;
    p.calibrated = true;
    p.channel_count = 16U;
    p.roll_channel = 0U; p.pitch_channel = 1U; p.yaw_channel = 2U; p.throttle_channel = 3U;
    p.roll.minimum = p.pitch.minimum = p.yaw.minimum = 200U;
    p.roll.center = p.pitch.center = p.yaw.center = 1000U;
    p.roll.maximum = p.pitch.maximum = p.yaw.maximum = 1800U;
    p.throttle_minimum = 200U; p.throttle_maximum = 1800U;
    p.auxiliary_count = 1U;
    p.auxiliary_channels[0] = 4U;
    p.auxiliary_minimum[0] = 500U; p.auxiliary_maximum[0] = 1500U;
    return p;
}

int main(void)
{
    vp_receiver_calibration_validation_t v = {7U, 16U, 2047U};
    vp_receiver_calibration_profile_t p = make_profile(), decoded, before;
    uint8_t record[VP_RECEIVER_CALIBRATION_RECORD_SIZE];
    uint8_t corrupt[VP_RECEIVER_CALIBRATION_RECORD_SIZE];
    uint16_t length = 0U;

    assert(vp_receiver_calibration_validate(&v, &p) == VP_RESULT_OK);
    assert(vp_receiver_calibration_encode(&v, &p, record, sizeof(record), &length) == VP_RESULT_OK);
    assert(length == sizeof(record));
    memset(&decoded, 0xA5, sizeof(decoded));
    assert(vp_receiver_calibration_decode(&v, record, length, &decoded) == VP_RESULT_OK);
    assert(decoded.calibrated && decoded.receiver_instance_id == p.receiver_instance_id);
    assert(decoded.channel_count == p.channel_count && decoded.auxiliary_count == p.auxiliary_count);
    assert(decoded.roll.maximum == p.roll.maximum && decoded.auxiliary_maximum[0] == p.auxiliary_maximum[0]);

    before = p; p.pitch_channel = p.roll_channel;
    assert(vp_receiver_calibration_validate(&v, &p) == VP_RESULT_DATA_INVALID); p = before;
    before = p; p.roll.center = p.roll.minimum;
    assert(vp_receiver_calibration_validate(&v, &p) == VP_RESULT_DATA_INVALID); p = before;
    before = p; p.receiver_instance_id++;
    assert(vp_receiver_calibration_validate(&v, &p) == VP_RESULT_DATA_INVALID); p = before;
    before = p; p.calibrated = false;
    assert(vp_receiver_calibration_validate(&v, &p) == VP_RESULT_NOT_READY); p = before;

    memcpy(corrupt, record, sizeof(record)); corrupt[16] ^= 1U;
    before = decoded;
    assert(vp_receiver_calibration_decode(&v, corrupt, sizeof(corrupt), &decoded) == VP_RESULT_DATA_INVALID);
    assert(memcmp(&decoded, &before, sizeof(decoded)) == 0);
    assert(vp_receiver_calibration_encode(&v, &p, record, sizeof(record) - 1U, &length) == VP_RESULT_INVALID_ARGUMENT);
    return 0;
}
