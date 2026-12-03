#include "mavlink_mock_transport.h"

#include <string.h>

void vp_mavlink_mock_transport_initialize(vp_mavlink_mock_transport_t *mock)
{
    if (mock != NULL) {
        memset(mock, 0, sizeof(*mock));
    }
}

static vp_result_t mock_read(void *context, uint8_t *buffer, uint16_t capacity,
                             uint16_t *out_read)
{
    vp_mavlink_mock_transport_t *mock = (vp_mavlink_mock_transport_t *)context;
    uint16_t count;
    uint16_t i;
    if (mock == NULL || buffer == NULL || out_read == NULL || capacity == 0U) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_read = 0U;
    if (mock->fail_reads) return VP_RESULT_IO_ERROR;
    if (mock->rx_count == 0U) return VP_RESULT_NOT_READY;
    count = mock->rx_count < capacity ? mock->rx_count : capacity;
    for (i = 0U; i < count; i++) {
        buffer[i] = mock->rx[(mock->rx_head + i) % VP_MAVLINK_MOCK_TRANSPORT_CAPACITY];
    }
    mock->rx_head = (uint16_t)((mock->rx_head + count) %
                               VP_MAVLINK_MOCK_TRANSPORT_CAPACITY);
    mock->rx_count = (uint16_t)(mock->rx_count - count);
    *out_read = count;
    return VP_RESULT_OK;
}

static vp_result_t mock_write(void *context, const uint8_t *buffer,
                              uint16_t length, uint16_t *out_written)
{
    vp_mavlink_mock_transport_t *mock = (vp_mavlink_mock_transport_t *)context;
    uint16_t available;
    uint16_t count;
    uint16_t tail;
    uint16_t i;
    if (mock == NULL || buffer == NULL || out_written == NULL || length == 0U) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_written = 0U;
    if (mock->fail_writes) return VP_RESULT_IO_ERROR;
    available = (uint16_t)(VP_MAVLINK_MOCK_TRANSPORT_CAPACITY - mock->tx_count);
    if (available == 0U) return VP_RESULT_NOT_READY;
    count = length < available ? length : available;
    tail = (uint16_t)((mock->tx_head + mock->tx_count) %
                      VP_MAVLINK_MOCK_TRANSPORT_CAPACITY);
    for (i = 0U; i < count; i++) {
        mock->tx[(tail + i) % VP_MAVLINK_MOCK_TRANSPORT_CAPACITY] = buffer[i];
    }
    mock->tx_count = (uint16_t)(mock->tx_count + count);
    *out_written = count;
    return VP_RESULT_OK;
}

vp_mavlink_transport_ops_t vp_mavlink_mock_transport_get_ops(
    vp_mavlink_mock_transport_t *mock)
{
    vp_mavlink_transport_ops_t ops;
    ops.context = mock;
    ops.try_read = mock_read;
    ops.try_write = mock_write;
    return ops;
}

vp_result_t vp_mavlink_mock_transport_inject_rx(
    vp_mavlink_mock_transport_t *mock,
    const uint8_t *bytes,
    uint16_t length)
{
    uint16_t available;
    uint16_t tail;
    uint16_t i;
    if (mock == NULL || (bytes == NULL && length != 0U)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    available = (uint16_t)(VP_MAVLINK_MOCK_TRANSPORT_CAPACITY - mock->rx_count);
    if (length > available) return VP_RESULT_NOT_READY;
    tail = (uint16_t)((mock->rx_head + mock->rx_count) %
                      VP_MAVLINK_MOCK_TRANSPORT_CAPACITY);
    for (i = 0U; i < length; i++) {
        mock->rx[(tail + i) % VP_MAVLINK_MOCK_TRANSPORT_CAPACITY] = bytes[i];
    }
    mock->rx_count = (uint16_t)(mock->rx_count + length);
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_mock_transport_drain_tx(
    vp_mavlink_mock_transport_t *mock,
    uint8_t *out_bytes,
    uint16_t capacity,
    uint16_t *out_length)
{
    uint16_t count;
    uint16_t i;
    if (mock == NULL || out_bytes == NULL || out_length == NULL || capacity == 0U) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_length = 0U;
    if (mock->tx_count == 0U) return VP_RESULT_NOT_READY;
    count = mock->tx_count < capacity ? mock->tx_count : capacity;
    for (i = 0U; i < count; i++) {
        out_bytes[i] = mock->tx[(mock->tx_head + i) % VP_MAVLINK_MOCK_TRANSPORT_CAPACITY];
    }
    mock->tx_head = (uint16_t)((mock->tx_head + count) %
                               VP_MAVLINK_MOCK_TRANSPORT_CAPACITY);
    mock->tx_count = (uint16_t)(mock->tx_count - count);
    *out_length = count;
    return VP_RESULT_OK;
}
