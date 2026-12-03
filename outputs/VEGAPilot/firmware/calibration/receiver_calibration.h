#ifndef VEGAPILOT_CALIBRATION_RECEIVER_CALIBRATION_H
#define VEGAPILOT_CALIBRATION_RECEIVER_CALIBRATION_H

#include "../interfaces/receiver.h"

#define VP_RECEIVER_CALIBRATION_FORMAT_VERSION 1U
#define VP_RECEIVER_CALIBRATION_RECORD_SIZE 84U
#define VP_RECEIVER_CALIBRATION_AXIS_COUNT 3U

typedef struct {
    uint16_t minimum;
    uint16_t center;
    uint16_t maximum;
} vp_receiver_axis_endpoints_t;

/* Protocol-neutral channel map and endpoint profile. A driver maps these
 * validated values into its own configuration and remains responsible for
 * protocol framing and electrical setup. */
typedef struct {
    uint16_t format_version;
    uint32_t receiver_instance_id;
    bool calibrated;
    uint8_t channel_count;
    uint8_t roll_channel;
    uint8_t pitch_channel;
    uint8_t yaw_channel;
    uint8_t throttle_channel;
    vp_receiver_axis_endpoints_t roll;
    vp_receiver_axis_endpoints_t pitch;
    vp_receiver_axis_endpoints_t yaw;
    uint16_t throttle_minimum;
    uint16_t throttle_maximum;
    uint8_t auxiliary_count;
    uint8_t auxiliary_channels[VP_RECEIVER_AUX_COUNT];
    uint16_t auxiliary_minimum[VP_RECEIVER_AUX_COUNT];
    uint16_t auxiliary_maximum[VP_RECEIVER_AUX_COUNT];
} vp_receiver_calibration_profile_t;

typedef struct {
    uint32_t expected_receiver_instance_id;
    uint8_t maximum_channel_count;
    uint16_t maximum_raw_value;
} vp_receiver_calibration_validation_t;

vp_result_t vp_receiver_calibration_validate(
    const vp_receiver_calibration_validation_t *validation,
    const vp_receiver_calibration_profile_t *profile);

vp_result_t vp_receiver_calibration_encode(
    const vp_receiver_calibration_validation_t *validation,
    const vp_receiver_calibration_profile_t *profile,
    uint8_t *out_record,
    uint16_t out_capacity,
    uint16_t *out_length);

vp_result_t vp_receiver_calibration_decode(
    const vp_receiver_calibration_validation_t *validation,
    const uint8_t *record,
    uint16_t record_length,
    vp_receiver_calibration_profile_t *out_profile);

#endif /* VEGAPILOT_CALIBRATION_RECEIVER_CALIBRATION_H */
