#include "mavlink_transport.h"

#include <string.h>

vp_result_t vp_mavlink_transport_initialize(
    vp_mavlink_transport_t *transport,
    const vp_mavlink_transport_ops_t *ops)
{
    if (transport == NULL || ops == NULL || ops->try_read == NULL ||
        ops->try_write == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(transport, 0, sizeof(*transport));
    transport->ops = *ops;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_transport_try_read(vp_mavlink_transport_t *transport,
                                          uint8_t *buffer,
                                          uint16_t capacity,
                                          uint16_t *out_read)
{
    vp_result_t result;
    if (transport == NULL || buffer == NULL || capacity == 0U ||
        out_read == NULL || transport->ops.try_read == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_read = 0U;
    result = transport->ops.try_read(transport->ops.context, buffer,
                                     capacity, out_read);
    if (*out_read > capacity || (result != VP_RESULT_OK && *out_read != 0U)) {
        *out_read = 0U;
        transport->local_io_faults++;
        return VP_RESULT_DATA_INVALID;
    }
    if (result == VP_RESULT_OK) {
        if (*out_read == 0U) {
            transport->local_io_faults++;
            return VP_RESULT_DATA_INVALID;
        }
        transport->bytes_received += *out_read;
    } else if (result == VP_RESULT_NOT_READY) {
        transport->read_not_ready++;
    } else if (result == VP_RESULT_IO_ERROR) {
        transport->local_io_faults++;
    }
    return result;
}

vp_result_t vp_mavlink_transport_try_write(vp_mavlink_transport_t *transport,
                                           const uint8_t *buffer,
                                           uint16_t length,
                                           uint16_t *out_written)
{
    vp_result_t result;
    if (transport == NULL || buffer == NULL || length == 0U ||
        out_written == NULL || transport->ops.try_write == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_written = 0U;
    result = transport->ops.try_write(transport->ops.context, buffer, length,
                                      out_written);
    if (*out_written > length ||
        (result != VP_RESULT_OK && *out_written != 0U)) {
        *out_written = 0U;
        transport->local_io_faults++;
        return VP_RESULT_DATA_INVALID;
    }
    if (result == VP_RESULT_OK) {
        if (*out_written == 0U) {
            transport->local_io_faults++;
            return VP_RESULT_DATA_INVALID;
        }
        transport->bytes_transmitted += *out_written;
    } else if (result == VP_RESULT_NOT_READY) {
        transport->write_not_ready++;
    } else if (result == VP_RESULT_IO_ERROR) {
        transport->local_io_faults++;
    }
    return result;
}

vp_result_t vp_mavlink_transport_get_status(
    const vp_mavlink_transport_t *transport,
    vp_mavlink_transport_status_t *out_status)
{
    if (transport == NULL || out_status == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    out_status->bytes_received = transport->bytes_received;
    out_status->bytes_transmitted = transport->bytes_transmitted;
    out_status->read_not_ready = transport->read_not_ready;
    out_status->write_not_ready = transport->write_not_ready;
    out_status->local_io_faults = transport->local_io_faults;
    return VP_RESULT_OK;
}
