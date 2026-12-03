#ifndef VEGAPILOT_MAVLINK_IDENTITY_H
#define VEGAPILOT_MAVLINK_IDENTITY_H

#include "../../common/types.h"

typedef struct {
    uint8_t local_system_id;
    uint8_t local_component_id;
    uint8_t gcs_system_id;
    uint8_t gcs_component_id;
    uint8_t wire_version;
} vp_mavlink_identity_t;

vp_result_t vp_mavlink_identity_validate(const vp_mavlink_identity_t *identity);

#endif /* VEGAPILOT_MAVLINK_IDENTITY_H */
