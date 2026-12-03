#include "mavlink_tx_queue.h"

#include <string.h>

void vp_mavlink_tx_queue_initialize(vp_mavlink_tx_queue_t *queue)
{
    if (queue != NULL) {
        memset(queue, 0, sizeof(*queue));
    }
}

vp_result_t vp_mavlink_tx_queue_enqueue(vp_mavlink_tx_queue_t *queue,
                                        const uint8_t *frame,
                                        uint16_t frame_length,
                                        uint8_t priority)
{
    uint8_t index;
    vp_mavlink_tx_queue_entry_t *entry = NULL;

    if (queue == NULL || frame == NULL || frame_length == 0U ||
        frame_length > VP_MAVLINK_MAX_FRAME_LENGTH) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (queue->count >= VP_MAVLINK_TX_QUEUE_CAPACITY) {
        queue->congestion_drops++;
        return VP_RESULT_NOT_READY;
    }
    for (index = 0U; index < VP_MAVLINK_TX_QUEUE_CAPACITY; index++) {
        if (!queue->entries[index].occupied) {
            entry = &queue->entries[index];
            break;
        }
    }
    if (entry == NULL) {
        return VP_RESULT_DATA_INVALID;
    }
    memcpy(entry->bytes, frame, frame_length);
    entry->length = frame_length;
    entry->priority = priority;
    entry->order = queue->next_order++;
    entry->occupied = true;
    queue->count++;
    queue->accepted_frames++;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_tx_queue_dequeue(vp_mavlink_tx_queue_t *queue,
                                        uint8_t *out_frame,
                                        uint16_t out_capacity,
                                        uint16_t *out_frame_length,
                                        uint8_t *out_priority)
{
    uint8_t index;
    vp_mavlink_tx_queue_entry_t *best = NULL;

    if (queue == NULL || out_frame == NULL || out_frame_length == NULL ||
        out_priority == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_frame_length = 0U;
    if (queue->count == 0U) {
        return VP_RESULT_NOT_READY;
    }
    for (index = 0U; index < VP_MAVLINK_TX_QUEUE_CAPACITY; index++) {
        vp_mavlink_tx_queue_entry_t *candidate = &queue->entries[index];
        if (!candidate->occupied) {
            continue;
        }
        if (best == NULL || candidate->priority > best->priority ||
            (candidate->priority == best->priority &&
             candidate->order < best->order)) {
            best = candidate;
        }
    }
    if (best == NULL) {
        return VP_RESULT_DATA_INVALID;
    }
    if (out_capacity < best->length) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memcpy(out_frame, best->bytes, best->length);
    *out_frame_length = best->length;
    *out_priority = best->priority;
    best->occupied = false;
    best->length = 0U;
    queue->count--;
    queue->sent_frames++;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_tx_queue_get_status(
    const vp_mavlink_tx_queue_t *queue,
    vp_mavlink_tx_queue_status_t *out_status)
{
    if (queue == NULL || out_status == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    out_status->queued_frames = queue->count;
    out_status->accepted_frames = queue->accepted_frames;
    out_status->sent_frames = queue->sent_frames;
    out_status->congestion_drops = queue->congestion_drops;
    return VP_RESULT_OK;
}
