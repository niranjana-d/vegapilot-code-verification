#ifndef VEGAPILOT_UBX_NAV_PVT_H
#define VEGAPILOT_UBX_NAV_PVT_H

#include "../../interfaces/sensors.h"

#define VP_UBX_NAV_PVT_PAYLOAD_SIZE 92U
#define VP_UBX_NAV_PVT_FRAME_SIZE 100U

typedef struct {
    uint8_t frame[VP_UBX_NAV_PVT_FRAME_SIZE];
    uint16_t bytes_used;
    uint16_t frame_size;
    uint32_t decoded_samples;
    uint32_t ignored_frames;
    uint32_t invalid_frames;
} vp_ubx_nav_pvt_parser_t;

void vp_ubx_nav_pvt_parser_reset(vp_ubx_nav_pvt_parser_t *parser);

/* Feed bytes after UART framing/polarity handling. sample_time_us is the
 * caller's monotonic acquisition timestamp for the byte completing the frame.
 * Unsupported, checksum-valid UBX frames are consumed and ignored.
 */
vp_result_t vp_ubx_nav_pvt_parser_feed(vp_ubx_nav_pvt_parser_t *parser,
                                       uint8_t byte,
                                       vp_time_us_t sample_time_us,
                                       vp_gnss_sample_t *out_sample,
                                       bool *out_sample_ready);

#endif
