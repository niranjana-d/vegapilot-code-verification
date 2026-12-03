#ifndef VEGAPILOT_MAVLINK_H
#define VEGAPILOT_MAVLINK_H

#include "../../common/types.h"
#include "mavlink_identity.h"

#define VP_MAVLINK_MAX_PAYLOAD 255U
#define VP_MAVLINK_UNSIGNED_MAX_FRAME_LENGTH 267U
#define VP_MAVLINK_SIGNATURE_LENGTH 13U
#define VP_MAVLINK_MAX_FRAME_LENGTH \
    (VP_MAVLINK_UNSIGNED_MAX_FRAME_LENGTH + VP_MAVLINK_SIGNATURE_LENGTH)
#define VP_MAVLINK_INCOMPAT_FLAG_SIGNED 0x01U
#define VP_MAVLINK_MSG_ID_HEARTBEAT 0U
#define VP_MAVLINK_MSG_ID_SETUP_SIGNING 256U

typedef struct vp_mavlink_signing vp_mavlink_signing_t;

typedef struct {
    uint8_t version; /* 1 or 2 */
    uint8_t sequence;
    uint8_t system_id;
    uint8_t component_id;
    uint8_t compatibility_flags;
    uint32_t message_id;
    uint8_t payload_length;
    bool signature_verified;
    uint8_t payload[VP_MAVLINK_MAX_PAYLOAD];
} vp_mavlink_message_t;

/* Supplied by the generated dialect integration; unknown IDs must be rejected. */
typedef vp_result_t (*vp_mavlink_crc_extra_fn)(void *context,
                                               uint32_t message_id,
                                               uint8_t *out_crc_extra);

typedef vp_result_t (*vp_mavlink_signature_verify_fn)(
    void *context,
    const uint8_t *packet,
    uint16_t packet_length,
    const uint8_t signature[VP_MAVLINK_SIGNATURE_LENGTH]);

typedef struct {
    void *dialect_context;
    vp_mavlink_crc_extra_fn get_crc_extra;
    vp_mavlink_signature_verify_fn verify_signature;
    void *signature_context;
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t bytes_used;
    uint16_t expected_frame_length;
    bool in_frame;
    uint32_t valid_frames;
    uint32_t invalid_frames;
    uint32_t unsupported_frames;
} vp_mavlink_parser_t;

typedef vp_result_t (*vp_mavlink_policy_fn)(void *context,
                                            const vp_mavlink_message_t *message,
                                            uint8_t local_system_id,
                                            uint8_t local_component_id);
typedef vp_result_t (*vp_mavlink_handler_fn)(void *context,
                                             const vp_mavlink_message_t *message);

typedef struct {
    const vp_mavlink_identity_t *identity;
    void *context;
    vp_mavlink_policy_fn validate_and_authorize;
    vp_mavlink_handler_fn handle_message;
} vp_mavlink_router_config_t;

typedef struct {
    vp_mavlink_router_config_t config;
    /* Optional special path; SETUP_SIGNING never reaches generic handling. */
    vp_mavlink_handler_fn handle_setup_signing;
    bool require_signed_messages;
    bool last_message_time_valid;
    bool last_heartbeat_time_valid;
    bool receive_sequence_valid;
    uint8_t last_receive_sequence;
    uint64_t last_valid_message_us;
    uint64_t last_valid_heartbeat_us;
    uint32_t receive_sequence_gaps;
} vp_mavlink_router_t;

typedef struct {
    bool message_age_valid;
    uint64_t last_valid_message_us;
    uint64_t message_age_us;
    bool heartbeat_age_valid;
    uint64_t last_valid_heartbeat_us;
    uint64_t heartbeat_age_us;
    uint32_t receive_sequence_gaps;
} vp_mavlink_link_status_t;

vp_result_t vp_mavlink_parser_initialize(vp_mavlink_parser_t *parser,
                                         vp_mavlink_crc_extra_fn get_crc_extra,
                                         void *dialect_context);
/* Transport calls this after an inter-byte timeout or stream reinitialization. */
void vp_mavlink_parser_reset(vp_mavlink_parser_t *parser);
/* Signed frames remain unsupported until an explicit verifier is installed. */
vp_result_t vp_mavlink_parser_set_signature_verifier(
    vp_mavlink_parser_t *parser,
    vp_mavlink_signature_verify_fn verify_signature,
    void *signature_context);

/* Feed one byte. NOT_READY means the frame is incomplete or input is noise. */
vp_result_t vp_mavlink_parser_feed(vp_mavlink_parser_t *parser,
                                   uint8_t byte,
                                   vp_mavlink_message_t *out_message,
                                   bool *out_message_ready);

/* Encode an unsigned MAVLink 1/2 frame around dialect-serialized payload bytes. */
vp_result_t vp_mavlink_encode(const vp_mavlink_message_t *message,
                              vp_mavlink_crc_extra_fn get_crc_extra,
                              void *dialect_context,
                              uint8_t *out_frame,
                              uint16_t out_frame_capacity,
                              uint16_t *out_frame_length);

/* Signs a MAVLink 2 frame using caller-supplied signing state and time. */
vp_result_t vp_mavlink_encode_signed(
    const vp_mavlink_message_t *message,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    vp_mavlink_signing_t *signing,
    uint64_t now_timestamp_10us,
    uint8_t *out_frame,
    uint16_t out_frame_capacity,
    uint16_t *out_frame_length);

/* Validates a queued unsigned MAVLink 2 frame, then signs it in place. The
 * input and output buffers may alias. */
vp_result_t vp_mavlink_sign_encoded_frame(
    const uint8_t *unsigned_frame,
    uint16_t unsigned_frame_length,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    vp_mavlink_signing_t *signing,
    uint64_t now_timestamp_10us,
    uint8_t *out_frame,
    uint16_t out_frame_capacity,
    uint16_t *out_frame_length);

vp_result_t vp_mavlink_router_initialize(
    vp_mavlink_router_t *router,
    const vp_mavlink_router_config_t *config);
/* When enabled, unsigned MAVLink 1/2 frames are rejected before policy dispatch. */
vp_result_t vp_mavlink_router_set_require_signed_messages(
    vp_mavlink_router_t *router,
    bool require_signed_messages);

/* Install before processing traffic. This callback handles SETUP_SIGNING
 * before signed-only/generic policy and must enforce secure provisioning. */
vp_result_t vp_mavlink_router_set_setup_signing_handler(
    vp_mavlink_router_t *router,
    vp_mavlink_handler_fn handler);

/* Call only with a checksum-verified parser output and monotonic now_us. */
vp_result_t vp_mavlink_router_dispatch(vp_mavlink_router_t *router,
                                       const vp_mavlink_message_t *message,
                                       uint64_t now_us);

vp_result_t vp_mavlink_router_get_link_status(
    const vp_mavlink_router_t *router,
    uint64_t now_us,
    vp_mavlink_link_status_t *out_status);

#endif /* VEGAPILOT_MAVLINK_H */
