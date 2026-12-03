#ifndef VEGAPILOT_INTERFACES_RECEIVER_H
#define VEGAPILOT_INTERFACES_RECEIVER_H

#include "../common/types.h"

#define VP_RECEIVER_AUX_COUNT 8U /* Interface capacity, not a hardware claim. */

enum {
    VP_RC_HAS_ROLL = 1U << 0,
    VP_RC_HAS_PITCH = 1U << 1,
    VP_RC_HAS_YAW = 1U << 2,
    VP_RC_HAS_THROTTLE = 1U << 3
};

/* Axes are mapped by the receiver driver; hardware channel mapping is config. */
typedef struct {
    vp_time_us_t sample_time_us;
    bool timestamp_valid;
    uint32_t valid_fields;
    float roll;     /* normalized [-1.0, +1.0] */
    float pitch;    /* normalized [-1.0, +1.0] */
    float yaw;      /* normalized [-1.0, +1.0] */
    float throttle; /* normalized [0.0, 1.0] */
    float auxiliary[VP_RECEIVER_AUX_COUNT]; /* normalized [0.0, 1.0] */
    uint8_t auxiliary_count; /* Elements [0, auxiliary_count) are valid. */
    bool source_valid;       /* Frame/source validity, not freshness. */
    bool receiver_failsafe;
    bool receiver_failsafe_valid;
} vp_receiver_sample_t;

typedef struct {
    void *context;
    vp_result_t (*initialize)(void *context);
    vp_result_t (*read)(void *context, vp_receiver_sample_t *out_sample);
} vp_receiver_interface_t;

/*
 * Callbacks are bounded and must not allocate dynamically. Readers clear the
 * output sample before filling it. Electrical polarity, voltage levels,
 * inversion, UART settings, and channel mapping are driver configuration.
 */

#endif /* VEGAPILOT_INTERFACES_RECEIVER_H */
