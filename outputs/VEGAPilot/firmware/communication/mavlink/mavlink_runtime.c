#include "mavlink_runtime.h"
#include "mavlink_signing.h"

#include <string.h>

vp_result_t vp_mavlink_runtime_initialize(
    vp_mavlink_runtime_t *runtime,
    vp_mavlink_transport_t *transport,
    vp_mavlink_tx_queue_t *tx_queue,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    const vp_mavlink_router_config_t *router_config)
{
    vp_result_t result;
    if (runtime == NULL || transport == NULL || tx_queue == NULL ||
        get_crc_extra == NULL || router_config == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(runtime, 0, sizeof(*runtime));
    result = vp_mavlink_parser_initialize(&runtime->parser, get_crc_extra,
                                          dialect_context);
    if (result != VP_RESULT_OK) return result;
    result = vp_mavlink_router_initialize(&runtime->router, router_config);
    if (result != VP_RESULT_OK) return result;
    runtime->transport = transport;
    runtime->tx_queue = tx_queue;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_runtime_configure_signing(
    vp_mavlink_runtime_t *runtime,
    vp_mavlink_signature_verify_fn verify_signature,
    void *signature_context,
    bool require_signed_messages)
{
    vp_result_t result;
    if (runtime == NULL || runtime->transport == NULL ||
        runtime->tx_queue == NULL || runtime->parser.get_crc_extra == NULL ||
        runtime->router.config.identity == NULL ||
        (require_signed_messages && verify_signature == NULL)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_mavlink_parser_set_signature_verifier(
        &runtime->parser, verify_signature, signature_context);
    if (result != VP_RESULT_OK) return result;
    return vp_mavlink_router_set_require_signed_messages(
        &runtime->router, require_signed_messages);
}

vp_result_t vp_mavlink_runtime_configure_outbound_signing(
    vp_mavlink_runtime_t *runtime,
    vp_mavlink_signing_t *signing,
    vp_mavlink_signing_timestamp_fn get_timestamp,
    void *timestamp_context)
{
    if (runtime == NULL || runtime->transport == NULL ||
        runtime->tx_queue == NULL || runtime->parser.get_crc_extra == NULL ||
        signing == NULL || !signing->initialized || get_timestamp == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (runtime->last_pump_time_valid || runtime->pending_tx_valid) {
        return VP_RESULT_NOT_READY;
    }
    runtime->outbound_signing = signing;
    runtime->get_signing_timestamp = get_timestamp;
    runtime->signing_timestamp_context = timestamp_context;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_runtime_configure_setup_signing(
    vp_mavlink_runtime_t *runtime,
    vp_mavlink_handler_fn handle_setup_signing)
{
    if (runtime == NULL || runtime->transport == NULL ||
        runtime->tx_queue == NULL || runtime->router.config.identity == NULL ||
        handle_setup_signing == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    if (runtime->last_pump_time_valid || runtime->pending_tx_valid)
        return VP_RESULT_NOT_READY;
    return vp_mavlink_router_set_setup_signing_handler(&runtime->router,
                                                        handle_setup_signing);
}

vp_result_t vp_mavlink_runtime_pump(vp_mavlink_runtime_t *runtime,
                                    vp_time_us_t now_us,
                                    uint8_t receive_budget_bytes,
                                    vp_mavlink_runtime_pump_report_t *report)
{
    uint8_t input[VP_MAVLINK_RUNTIME_MAX_RX_BYTES];
    uint8_t output_priority;
    uint8_t i;

    if (runtime == NULL || report == NULL || runtime->transport == NULL ||
        runtime->tx_queue == NULL || receive_budget_bytes == 0U ||
        receive_budget_bytes > VP_MAVLINK_RUNTIME_MAX_RX_BYTES ||
        (runtime->last_pump_time_valid && now_us < runtime->last_pump_time_us)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(report, 0, sizeof(*report));
    report->receive_result = VP_RESULT_NOT_READY;
    report->transmit_result = VP_RESULT_NOT_READY;
    runtime->last_pump_time_us = now_us;
    runtime->last_pump_time_valid = true;

    while (report->received_bytes < receive_budget_bytes) {
        uint16_t read_count = 0U;
        uint16_t remaining = (uint16_t)(receive_budget_bytes -
                                        report->received_bytes);
        vp_result_t result = vp_mavlink_transport_try_read(
            runtime->transport, input, remaining, &read_count);
        report->receive_result = result;
        if (result == VP_RESULT_NOT_READY) break;
        if (result != VP_RESULT_OK) break;
        report->received_bytes = (uint16_t)(report->received_bytes + read_count);
        for (i = 0U; i < read_count; i++) {
            vp_mavlink_message_t message;
            bool ready = false;
            result = vp_mavlink_parser_feed(&runtime->parser, input[i],
                                             &message, &ready);
            if (result == VP_RESULT_DATA_INVALID) {
                runtime->malformed_frames++;
                if (report->malformed_frames < UINT8_MAX)
                    report->malformed_frames++;
            } else if (result == VP_RESULT_UNSUPPORTED) {
                runtime->unsupported_frames++;
                if (report->unsupported_frames < UINT8_MAX)
                    report->unsupported_frames++;
            }
            if (ready) {
                vp_result_t dispatch_result = vp_mavlink_router_dispatch(
                    &runtime->router, &message, now_us);
                if (report->complete_frames < UINT8_MAX)
                    report->complete_frames++;
                if (dispatch_result == VP_RESULT_OK) {
                    runtime->authorized_messages++;
                    if (report->authorized_messages < UINT8_MAX)
                        report->authorized_messages++;
                } else {
                    runtime->rejected_messages++;
                    if (report->rejected_messages < UINT8_MAX)
                        report->rejected_messages++;
                }
            }
        }
        if (read_count == 0U) break;
    }

    if (!runtime->pending_tx_valid) {
        uint16_t frame_length = 0U;
        vp_result_t result = vp_mavlink_tx_queue_dequeue(
            runtime->tx_queue, runtime->pending_tx_frame,
            sizeof(runtime->pending_tx_frame), &frame_length, &output_priority);
        if (result == VP_RESULT_OK) {
            runtime->pending_tx_length = frame_length;
            runtime->pending_tx_offset = 0U;
            runtime->pending_tx_valid = true;
            runtime->pending_tx_signed = runtime->outbound_signing == NULL;
        } else if (result != VP_RESULT_NOT_READY) {
            report->transmit_result = result;
            return VP_RESULT_OK;
        }
    }

    if (runtime->pending_tx_valid) {
        if (!runtime->pending_tx_signed) {
            uint16_t signed_length = 0U;
            uint64_t signing_timestamp_10us = 0U;
            vp_result_t signing_result = runtime->get_signing_timestamp(
                runtime->signing_timestamp_context, now_us,
                &signing_timestamp_10us);
            if (signing_result == VP_RESULT_OK) {
                signing_result = vp_mavlink_sign_encoded_frame(
                    runtime->pending_tx_frame, runtime->pending_tx_length,
                    runtime->parser.get_crc_extra,
                    runtime->parser.dialect_context,
                    runtime->outbound_signing, signing_timestamp_10us,
                    runtime->pending_tx_frame,
                    sizeof(runtime->pending_tx_frame), &signed_length);
            }
            if (signing_result != VP_RESULT_OK) {
                report->transmit_result = signing_result;
                if (signing_result != VP_RESULT_NOT_READY) {
                    runtime->pending_tx_valid = false;
                    runtime->pending_tx_length = 0U;
                    runtime->pending_tx_offset = 0U;
                }
                return VP_RESULT_OK;
            }
            runtime->pending_tx_length = signed_length;
            runtime->pending_tx_offset = 0U;
            runtime->pending_tx_signed = true;
        }
        uint16_t written = 0U;
        vp_result_t result = vp_mavlink_transport_try_write(
            runtime->transport,
            &runtime->pending_tx_frame[runtime->pending_tx_offset],
            (uint16_t)(runtime->pending_tx_length - runtime->pending_tx_offset),
            &written);
        report->transmit_result = result;
        if (result == VP_RESULT_OK) {
            runtime->pending_tx_offset = (uint16_t)(runtime->pending_tx_offset +
                                                     written);
            if (runtime->pending_tx_offset == runtime->pending_tx_length) {
                runtime->pending_tx_valid = false;
                runtime->pending_tx_signed = false;
                runtime->pending_tx_length = 0U;
                runtime->pending_tx_offset = 0U;
                runtime->transmitted_frames++;
                report->transmitted_frame_completed = true;
            }
        }
    }
    return VP_RESULT_OK;
}

