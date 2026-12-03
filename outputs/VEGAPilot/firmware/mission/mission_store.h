#ifndef VEGAPILOT_MISSION_STORE_H
#define VEGAPILOT_MISSION_STORE_H

#include "mission.h"

#define VP_MISSION_STORE_FORMAT_VERSION 1U
#define VP_MISSION_STORE_HEADER_SIZE 8U
#define VP_MISSION_STORE_WAYPOINT_SIZE 41U
#define VP_MISSION_STORE_CRC_SIZE 4U
#define VP_MISSION_STORE_MAX_RECORD_SIZE \
    (VP_MISSION_STORE_HEADER_SIZE + \
     VP_MISSION_MAX_WAYPOINTS * VP_MISSION_STORE_WAYPOINT_SIZE + \
     VP_MISSION_STORE_CRC_SIZE)

/* Serialize store/mission calls at the application boundary. Write callbacks
 * are synchronous and must be bounded; invoke them from a non-flight-control
 * service context. Success must mean the complete record is durably replaced
 * atomically; failure must leave the prior record intact. */
/* read returns NOT_READY only for an empty/uninitialized store. */
typedef vp_result_t (*vp_mission_store_read_fn)(
    void *context, uint8_t *out_record, uint16_t capacity,
    uint16_t *out_length);
typedef vp_result_t (*vp_mission_store_write_fn)(
    void *context, const uint8_t *record, uint16_t length);

typedef struct {
    void *context;
    vp_mission_store_read_fn read;
    vp_mission_store_write_fn write;
} vp_mission_storage_t;

/* Bounded little-endian snapshot with CRC-32; no storage backend is assumed. */
vp_result_t vp_mission_store_encode(
    const vp_mission_t *mission, uint8_t *out_record,
    uint16_t out_capacity, uint16_t *out_length);
vp_result_t vp_mission_store_decode(
    const vp_mission_config_t *config, const uint8_t *record,
    uint16_t record_length, vp_mission_t *out_mission);
vp_result_t vp_mission_store_save(
    const vp_mission_storage_t *storage, const vp_mission_t *mission);
/* Commit replacement only after its complete snapshot is durably written.
 * workspace is caller-owned and must not alias mission. */
vp_result_t vp_mission_store_commit_upload(
    const vp_mission_storage_t *storage, vp_mission_t *workspace,
    vp_mission_t *mission, uint32_t upload_id, uint64_t now_us);
/* Persist a clear before replacing the in-memory plan. */
vp_result_t vp_mission_store_clear(
    const vp_mission_storage_t *storage, vp_mission_t *workspace,
    vp_mission_t *mission, bool vehicle_disarmed);
/* Loads into a candidate first; failure leaves the initialized destination
 * unchanged. Loading is rejected during an active mission or upload. An empty
 * snapshot represents an explicitly cleared mission. */
vp_result_t vp_mission_store_load(
    const vp_mission_storage_t *storage, const vp_mission_config_t *config,
    vp_mission_t *in_out_mission);

#endif /* VEGAPILOT_MISSION_STORE_H */
