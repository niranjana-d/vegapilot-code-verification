#ifndef VEGAPILOT_MAVLINK_SERVICE_RUNTIME_H
#define VEGAPILOT_MAVLINK_SERVICE_RUNTIME_H

#include "mavlink_application_dispatcher.h"
#include "mavlink_runtime.h"
#include "mavlink_telemetry_publisher.h"
#include "../../system/mission_progress_outbox.h"
#include "mavlink_failsafe_status.h"

typedef struct {
    vp_mavlink_runtime_t *runtime;
    vp_mavlink_application_dispatcher_t *dispatcher;
    vp_mission_progress_outbox_t *mission_progress;
    vp_mavlink_failsafe_status_t *failsafe_status;
    vp_mavlink_telemetry_publisher_t *telemetry_publisher;
    uint32_t mission_current_period_us;
    vp_time_us_t mission_current_next_release_us;
    bool mission_current_enabled;
} vp_mavlink_service_runtime_t;

typedef struct {
    vp_result_t mission_retry_result;
    vp_result_t parameter_poll_result;
    vp_result_t mission_progress_result;
    vp_result_t failsafe_status_result;
    vp_result_t mission_current_result;
    uint32_t mission_current_skipped_releases;
    vp_result_t telemetry_result;
    vp_mavlink_telemetry_publish_report_t telemetry;
    vp_mavlink_runtime_pump_report_t pump;
} vp_mavlink_service_runtime_report_t;

/* All protocol services must use the runtime's shared TX queue. The progress
 * outbox is optional; pass NULL when mission progress is not configured. */
vp_result_t vp_mavlink_service_runtime_initialize(
    vp_mavlink_service_runtime_t *service,
    vp_mavlink_runtime_t *runtime,
    vp_mavlink_application_dispatcher_t *dispatcher,
    vp_mission_progress_outbox_t *mission_progress,
    vp_mavlink_telemetry_publisher_t *telemetry_publisher);

/* Optional caller-selected MISSION_CURRENT cadence. Pass period 0 to disable;
 * the first absolute release is supplied explicitly, with no rate default. */
vp_result_t vp_mavlink_service_runtime_schedule_mission_current(
    vp_mavlink_service_runtime_t *service,
    uint32_t period_us,
    vp_time_us_t first_release_us);

/* Optional bounded failsafe STATUSTEXT publisher on the shared TX queue.
 * The safety-cycle owner must call observe() with each evaluated decision. */
vp_result_t vp_mavlink_service_runtime_attach_failsafe_status(
    vp_mavlink_service_runtime_t *service,
    vp_mavlink_failsafe_status_t *failsafe_status);

/* Set time, service bounded protocol work, then pump RX/TX once. The caller
 * schedules MISSION_CURRENT and all control/estimator work separately. */
vp_result_t vp_mavlink_service_runtime_tick(
    vp_mavlink_service_runtime_t *service,
    vp_time_us_t now_us,
    uint8_t receive_budget_bytes,
    vp_mavlink_service_runtime_report_t *report);

#endif /* VEGAPILOT_MAVLINK_SERVICE_RUNTIME_H */
