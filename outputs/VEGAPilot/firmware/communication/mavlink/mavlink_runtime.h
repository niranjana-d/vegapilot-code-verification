#ifndef VEGAPILOT_MAVLINK_RUNTIME_H
#define VEGAPILOT_MAVLINK_RUNTIME_H

#include "mavlink_transport.h"
#include "mavlink_tx_queue.h"

#define VP_MAVLINK_RUNTIME_MAX_RX_BYTES 64U

typedef vp_result_t (*vp_mavlink_signing_timestamp_fn)(
    void *context,
    vp_time_us_t now_us,
    uint64_t *out_timestamp_10us);

typedef struct {
    vp_mavlink_parser_t parser;
    vp_mavlink_router_t router;
    vp_mavlink_transport_t *transport;
    vp_mavlink_tx_queue_t *tx_queue;
    uint8_t pending_tx_frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t pending_tx_length;
    uint16_t pending_tx_offset;
    bool pending_tx_valid;
    bool pending_tx_signed;
    vp_mavlink_signing_t *outbound_signing;
    vp_mavlink_signing_timestamp_fn get_signing_timestamp;
    void *signing_timestamp_context;
    bool last_pump_time_valid;
    vp_time_us_t last_pump_time_us;
    uint32_t malformed_frames;
    uint32_t unsupported_frames;
    uint32_t authorized_messages;
    uint32_t rejected_messages;
    uint32_t transmitted_frames;
} vp_mavlink_runtime_t;

typedef struct {
    uint16_t received_bytes;
    uint8_t complete_frames;
    uint8_t authorized_messages;
    uint8_t rejected_messages;
    uint8_t malformed_frames;
    uint8_t unsupported_frames;
    bool transmitted_frame_completed;
    vp_result_t receive_result;
    vp_result_t transmit_result;
} vp_mavlink_runtime_pump_report_t;

vp_result_t vp_mavlink_runtime_initialize(
    vp_mavlink_runtime_t *runtime,
    vp_mavlink_transport_t *transport,
    vp_mavlink_tx_queue_t *tx_queue,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    const vp_mavlink_router_config_t *router_config);

/* Installs signature verification and optionally rejects every unsigned
 * MAVLink 1/2 frame before router policy dispatch. */
vp_result_t vp_mavlink_runtime_configure_signing(
    vp_mavlink_runtime_t *runtime,
    vp_mavlink_signature_verify_fn verify_signature,
    void *signature_context,
    bool require_signed_messages);

/* Installs the special SETUP_SIGNING callback before the first pump. It is
 * invoked outside the generic message handler and must enforce secure policy. */
vp_result_t vp_mavlink_runtime_configure_setup_signing(
    vp_mavlink_runtime_t *runtime,
    vp_mavlink_handler_fn handle_setup_signing);

/* Signs every queued MAVLink 2 service frame before transport output. Configure
 * before the first pump. The timestamp source must provide persistent,
 * monotonically increasing MAVLink 10-microsecond timestamps. */
vp_result_t vp_mavlink_runtime_configure_outbound_signing(
    vp_mavlink_runtime_t *runtime,
    vp_mavlink_signing_t *signing,
    vp_mavlink_signing_timestamp_fn get_timestamp,
    void *timestamp_context);

/* Processes no more than VP_MAVLINK_RUNTIME_MAX_RX_BYTES and makes at most one
 * transport write attempt. Partial TX frames remain owned by runtime. */
vp_result_t vp_mavlink_runtime_pump(vp_mavlink_runtime_t *runtime,
                                    vp_time_us_t now_us,
                                    uint8_t receive_budget_bytes,
                                    vp_mavlink_runtime_pump_report_t *report);

#endif /* VEGAPILOT_MAVLINK_RUNTIME_H */
