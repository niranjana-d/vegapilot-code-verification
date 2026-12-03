#ifndef VEGAPILOT_LOG_RECORD_CODEC_H
#define VEGAPILOT_LOG_RECORD_CODEC_H

#include "logging.h"

#define VP_LOG_RECORD_CODEC_VERSION 1U
#define VP_LOG_RECORD_CODEC_HEADER_SIZE 18U
#define VP_LOG_RECORD_CODEC_CRC_SIZE 4U
#define VP_LOG_RECORD_CODEC_MAX_SIZE (VP_LOG_RECORD_CODEC_HEADER_SIZE + VP_LOGGING_MAX_PAYLOAD + VP_LOG_RECORD_CODEC_CRC_SIZE)

typedef vp_result_t (*vp_log_encoded_append_fn)(void *context,
                                               const uint8_t *bytes,
                                               uint16_t length);
typedef struct {
    void *append_context;
    vp_log_encoded_append_fn append_record;
} vp_log_record_codec_sink_t;

/* Encodes the versioned, little-endian VPLG record envelope and CRC-32. */
vp_result_t vp_log_record_encode(const vp_log_record_t *record,
                                 uint8_t *out_bytes,
                                 uint16_t out_capacity,
                                 uint16_t *out_length);
vp_result_t vp_log_record_decode(const uint8_t *bytes,
                                 uint16_t length,
                                 vp_log_record_t *out_record);
/* Adapts the logger's record callback to an atomic encoded-record append. */
vp_result_t vp_log_record_codec_sink_initialize(
    vp_log_record_codec_sink_t *codec_sink,
    vp_log_encoded_append_fn append_record,
    void *append_context,
    vp_logging_sink_t *out_sink);

#endif
