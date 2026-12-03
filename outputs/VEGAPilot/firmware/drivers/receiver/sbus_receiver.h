#ifndef VEGAPILOT_SBUS_RECEIVER_H
#define VEGAPILOT_SBUS_RECEIVER_H

#include "../../interfaces/receiver.h"
#include "../../calibration/receiver_calibration.h"

#define VP_SBUS_FRAME_SIZE 25U
#define VP_SBUS_CHANNELS 16U

typedef struct {
    uint16_t minimum;
    uint16_t center;
    uint16_t maximum;
} vp_sbus_axis_calibration_t;

typedef struct {
    uint8_t channel_count;
    uint8_t roll_channel;
    uint8_t pitch_channel;
    uint8_t yaw_channel;
    uint8_t throttle_channel;
    vp_sbus_axis_calibration_t roll_calibration;
    vp_sbus_axis_calibration_t pitch_calibration;
    vp_sbus_axis_calibration_t yaw_calibration;
    uint16_t throttle_minimum;
    uint16_t throttle_maximum;
    uint8_t auxiliary_count;
    uint8_t auxiliary_channels[VP_RECEIVER_AUX_COUNT];
    uint16_t auxiliary_minimum[VP_RECEIVER_AUX_COUNT];
    uint16_t auxiliary_maximum[VP_RECEIVER_AUX_COUNT];
} vp_sbus_receiver_config_t;

typedef struct {
    vp_sbus_receiver_config_t config;
    uint8_t frame[VP_SBUS_FRAME_SIZE];
    uint8_t bytes_used;
    uint32_t decoded_frames;
    uint32_t invalid_frames;
} vp_sbus_receiver_t;

vp_result_t vp_sbus_receiver_initialize(const vp_sbus_receiver_config_t *config,
                                        vp_sbus_receiver_t *out_receiver);
/* Validate and map a receiver profile into SBUS-specific runtime configuration. */
vp_result_t vp_sbus_receiver_config_from_calibration(
    const vp_receiver_calibration_validation_t *validation,
    const vp_receiver_calibration_profile_t *profile,
    vp_sbus_receiver_config_t *out_config);
void vp_sbus_receiver_reset(vp_sbus_receiver_t *receiver);

/* Feed bytes after UART framing/polarity handling; timestamp is acquisition time. */
vp_result_t vp_sbus_receiver_feed(vp_sbus_receiver_t *receiver,
                                  uint8_t byte,
                                  vp_time_us_t sample_time_us,
                                  vp_receiver_sample_t *out_sample,
                                  bool *out_sample_ready);

#endif
