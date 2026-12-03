#ifndef VEGAPILOT_MAVLINK_MOCK_TRANSPORT_H
#define VEGAPILOT_MAVLINK_MOCK_TRANSPORT_H

#include "mavlink_transport.h"

#define VP_MAVLINK_MOCK_TRANSPORT_CAPACITY 256U

typedef struct {
    uint8_t rx[VP_MAVLINK_MOCK_TRANSPORT_CAPACITY];
    uint8_t tx[VP_MAVLINK_MOCK_TRANSPORT_CAPACITY];
    uint16_t rx_head;
    uint16_t rx_count;
    uint16_t tx_head;
    uint16_t tx_count;
    bool fail_reads;
    bool fail_writes;
} vp_mavlink_mock_transport_t;

void vp_mavlink_mock_transport_initialize(vp_mavlink_mock_transport_t *mock);
vp_mavlink_transport_ops_t vp_mavlink_mock_transport_get_ops(
    vp_mavlink_mock_transport_t *mock);
vp_result_t vp_mavlink_mock_transport_inject_rx(
    vp_mavlink_mock_transport_t *mock,
    const uint8_t *bytes,
    uint16_t length);
vp_result_t vp_mavlink_mock_transport_drain_tx(
    vp_mavlink_mock_transport_t *mock,
    uint8_t *out_bytes,
    uint16_t capacity,
    uint16_t *out_length);

#endif /* VEGAPILOT_MAVLINK_MOCK_TRANSPORT_H */
