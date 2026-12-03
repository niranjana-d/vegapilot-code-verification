#ifndef VEGAPILOT_MAVLINK_COMMON_ADAPTER_H
#define VEGAPILOT_MAVLINK_COMMON_ADAPTER_H

#include "mavlink.h"

/* Include this header only when the optional generated Common adapter is built. */
#include <common/mavlink.h>

vp_result_t vp_mavlink_common_crc_extra(void *context,
                                        uint32_t message_id,
                                        uint8_t *out_crc_extra);

vp_result_t vp_mavlink_common_import(const mavlink_message_t *generated,
                                     vp_mavlink_message_t *out_message);

/* Imports a signed MAVLink 2 message only after VEGAPilot verifies its CRC and
 * signature. Unsigned Common messages retain the ordinary import behavior. */
vp_result_t vp_mavlink_common_import_verified(
    const mavlink_message_t *generated,
    vp_mavlink_signature_verify_fn verify_signature,
    void *signature_context,
    vp_mavlink_message_t *out_message);

vp_result_t vp_mavlink_common_export(const vp_mavlink_message_t *message,
                                     mavlink_message_t *out_generated);

#endif /* VEGAPILOT_MAVLINK_COMMON_ADAPTER_H */
