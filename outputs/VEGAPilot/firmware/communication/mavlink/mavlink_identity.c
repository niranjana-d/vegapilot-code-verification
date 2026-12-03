#include "mavlink_identity.h"

#include <stddef.h>

vp_result_t vp_mavlink_identity_validate(const vp_mavlink_identity_t *identity)
{
    if (identity == NULL || identity->local_system_id == 0U ||
        identity->local_component_id == 0U || identity->gcs_system_id == 0U ||
        identity->gcs_component_id == 0U ||
        (identity->wire_version != 1U && identity->wire_version != 2U)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    return VP_RESULT_OK;
}
