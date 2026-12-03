#ifndef VEGAPILOT_MAVLINK_TX_QUEUE_H
#define VEGAPILOT_MAVLINK_TX_QUEUE_H

#include "mavlink.h"

#define VP_MAVLINK_TX_QUEUE_CAPACITY 8U

typedef struct {
    uint8_t bytes[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t length;
    uint8_t priority;
    uint64_t order;
    bool occupied;
} vp_mavlink_tx_queue_entry_t;

typedef struct {
    vp_mavlink_tx_queue_entry_t entries[VP_MAVLINK_TX_QUEUE_CAPACITY];
    uint64_t next_order;
    uint32_t accepted_frames;
    uint32_t sent_frames;
    uint32_t congestion_drops;
    uint8_t count;
} vp_mavlink_tx_queue_t;

typedef struct {
    uint8_t queued_frames;
    uint32_t accepted_frames;
    uint32_t sent_frames;
    uint32_t congestion_drops;
} vp_mavlink_tx_queue_status_t;

void vp_mavlink_tx_queue_initialize(vp_mavlink_tx_queue_t *queue);

/* Copies one already encoded frame. Higher priority values are sent first;
 * equal-priority frames retain FIFO order. Full queues reject the new frame. */
vp_result_t vp_mavlink_tx_queue_enqueue(vp_mavlink_tx_queue_t *queue,
                                        const uint8_t *frame,
                                        uint16_t frame_length,
                                        uint8_t priority);

/* Copies and removes the next frame without waiting for transport readiness. */
vp_result_t vp_mavlink_tx_queue_dequeue(vp_mavlink_tx_queue_t *queue,
                                        uint8_t *out_frame,
                                        uint16_t out_capacity,
                                        uint16_t *out_frame_length,
                                        uint8_t *out_priority);

vp_result_t vp_mavlink_tx_queue_get_status(
    const vp_mavlink_tx_queue_t *queue,
    vp_mavlink_tx_queue_status_t *out_status);

#endif /* VEGAPILOT_MAVLINK_TX_QUEUE_H */
