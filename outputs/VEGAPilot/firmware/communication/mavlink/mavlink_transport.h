#ifndef VEGAPILOT_MAVLINK_TRANSPORT_H
#define VEGAPILOT_MAVLINK_TRANSPORT_H

#include "mavlink.h"

typedef vp_result_t (*vp_mavlink_transport_read_fn)(void *context,
                                                    uint8_t *buffer,
                                                    uint16_t capacity,
                                                    uint16_t *out_read);
typedef vp_result_t (*vp_mavlink_transport_write_fn)(void *context,
                                                     const uint8_t *buffer,
                                                     uint16_t length,
                                                     uint16_t *out_written);

typedef struct {
    void *context;
    vp_mavlink_transport_read_fn try_read;
    vp_mavlink_transport_write_fn try_write;
} vp_mavlink_transport_ops_t;

typedef struct {
    vp_mavlink_transport_ops_t ops;
    uint64_t bytes_received;
    uint64_t bytes_transmitted;
    uint32_t read_not_ready;
    uint32_t write_not_ready;
    uint32_t local_io_faults;
} vp_mavlink_transport_t;

typedef struct {
    uint64_t bytes_received;
    uint64_t bytes_transmitted;
    uint32_t read_not_ready;
    uint32_t write_not_ready;
    uint32_t local_io_faults;
} vp_mavlink_transport_status_t;

vp_result_t vp_mavlink_transport_initialize(
    vp_mavlink_transport_t *transport,
    const vp_mavlink_transport_ops_t *ops);

/* Nonblocking: OK may report a partial transfer; NOT_READY reports zero bytes. */
vp_result_t vp_mavlink_transport_try_read(vp_mavlink_transport_t *transport,
                                          uint8_t *buffer,
                                          uint16_t capacity,
                                          uint16_t *out_read);
vp_result_t vp_mavlink_transport_try_write(vp_mavlink_transport_t *transport,
                                           const uint8_t *buffer,
                                           uint16_t length,
                                           uint16_t *out_written);
vp_result_t vp_mavlink_transport_get_status(
    const vp_mavlink_transport_t *transport,
    vp_mavlink_transport_status_t *out_status);

/* Platform adapters may classify an IO_ERROR separately; this supplements the
 * generic local_io_faults counter updated by try_read/try_write. */
#endif /* VEGAPILOT_MAVLINK_TRANSPORT_H */
