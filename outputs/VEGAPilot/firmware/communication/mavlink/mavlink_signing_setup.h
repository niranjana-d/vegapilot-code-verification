#ifndef VEGAPILOT_MAVLINK_SIGNING_SETUP_H
#define VEGAPILOT_MAVLINK_SIGNING_SETUP_H

#include "mavlink_signing_store.h"

typedef vp_result_t (*vp_mavlink_signing_setup_authorize_fn)(
    void *context,
    uint8_t source_system_id,
    uint8_t source_component_id,
    bool signature_verified);

/* Handles a directly addressed Common SETUP_SIGNING message. Register a
 * wrapper with vp_mavlink_router_set_setup_signing_handler() or
 * vp_mavlink_runtime_configure_setup_signing(); the required policy callback
 * must authorize secure ingress, source, and disarmed state. Serialize
 * against parser/signing use. Disabling a key does not change signed-only
 * routing. */
vp_result_t vp_mavlink_signing_setup_handle(
    const vp_mavlink_message_t *message,
    uint8_t local_system_id,
    uint8_t local_component_id,
    uint8_t local_link_id,
    vp_mavlink_signing_t *active_signing,
    const vp_mavlink_signing_secure_store_t *secure_store,
    vp_mavlink_signing_setup_authorize_fn authorize,
    void *authorize_context);

#endif
