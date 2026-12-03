#include "mavlink_service_runtime.h"

#include <string.h>

#include "../../scheduler/scheduler.h"

static bool configuration_valid(
    const vp_mavlink_runtime_t *runtime,
    const vp_mavlink_application_dispatcher_t *dispatcher)
{
    return runtime != NULL && dispatcher != NULL && runtime->transport != NULL &&
           runtime->tx_queue != NULL && runtime->router.config.handle_message ==
               vp_mavlink_application_dispatcher_handle &&
           runtime->router.config.context == dispatcher &&
           runtime->router.config.identity != NULL &&
           dispatcher->mission_upload != NULL &&
           dispatcher->mission_upload->mission != NULL &&
           dispatcher->commands != NULL && dispatcher->parameters != NULL &&
           dispatcher->mission_upload->tx_queue == runtime->tx_queue &&
           dispatcher->commands->tx_queue == runtime->tx_queue &&
           dispatcher->parameters->tx_queue == runtime->tx_queue &&
           dispatcher->mission_upload->identity ==
               runtime->router.config.identity &&
           dispatcher->commands->identity == runtime->router.config.identity &&
           dispatcher->parameters->identity == runtime->router.config.identity;
}

vp_result_t vp_mavlink_service_runtime_initialize(
    vp_mavlink_service_runtime_t *service,
    vp_mavlink_runtime_t *runtime,
    vp_mavlink_application_dispatcher_t *dispatcher,
    vp_mission_progress_outbox_t *mission_progress,
    vp_mavlink_telemetry_publisher_t *telemetry_publisher)
{
    if (service == NULL || !configuration_valid(runtime, dispatcher)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (telemetry_publisher != NULL &&
        (telemetry_publisher->scheduler == NULL ||
         telemetry_publisher->tx_queue != runtime->tx_queue ||
         telemetry_publisher->get_crc_extra == NULL ||
         telemetry_publisher->build_message == NULL ||
         telemetry_publisher->identity != runtime->router.config.identity)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    memset(service, 0, sizeof(*service));
    service->runtime = runtime;
    service->dispatcher = dispatcher;
    service->mission_progress = mission_progress;
    service->telemetry_publisher = telemetry_publisher;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_service_runtime_attach_failsafe_status(
    vp_mavlink_service_runtime_t *service,
    vp_mavlink_failsafe_status_t *failsafe_status)
{
    if (service == NULL || failsafe_status == NULL ||
        !configuration_valid(service->runtime, service->dispatcher) ||
        failsafe_status->tx_queue != service->runtime->tx_queue ||
        failsafe_status->identity != service->runtime->router.config.identity ||
        failsafe_status->get_crc_extra == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    service->failsafe_status = failsafe_status;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_service_runtime_schedule_mission_current(
    vp_mavlink_service_runtime_t *service,
    uint32_t period_us,
    vp_time_us_t first_release_us)
{
    if (service == NULL ||
        !configuration_valid(service->runtime, service->dispatcher)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (period_us == 0U) {
        service->mission_current_enabled = false;
        service->mission_current_period_us = 0U;
        service->mission_current_next_release_us = 0U;
        return VP_RESULT_OK;
    }
    service->mission_current_period_us = period_us;
    service->mission_current_next_release_us = first_release_us;
    service->mission_current_enabled = true;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_service_runtime_tick(
    vp_mavlink_service_runtime_t *service,
    vp_time_us_t now_us,
    uint8_t receive_budget_bytes,
    vp_mavlink_service_runtime_report_t *report)
{
    vp_result_t result;

    if (service == NULL || report == NULL ||
        !configuration_valid(service->runtime, service->dispatcher) ||
        receive_budget_bytes == 0U ||
        receive_budget_bytes > VP_MAVLINK_RUNTIME_MAX_RX_BYTES ||
        (service != NULL && service->runtime != NULL &&
         service->runtime->last_pump_time_valid &&
         now_us < service->runtime->last_pump_time_us)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    memset(report, 0, sizeof(*report));
    report->mission_retry_result = VP_RESULT_NOT_READY;
    report->parameter_poll_result = VP_RESULT_NOT_READY;
    report->mission_progress_result = VP_RESULT_NOT_READY;
    report->failsafe_status_result = VP_RESULT_NOT_READY;
    report->mission_current_result = VP_RESULT_NOT_READY;
    report->telemetry_result = VP_RESULT_NOT_READY;

    result = vp_mavlink_application_dispatcher_set_time(service->dispatcher,
                                                        now_us);
    if (result != VP_RESULT_OK) {
        return result;
    }

    report->mission_retry_result = vp_mavlink_mission_upload_poll(
        service->dispatcher->mission_upload, now_us);
    report->parameter_poll_result = vp_mavlink_parameter_protocol_poll(
        service->dispatcher->parameters);
    if (service->mission_progress != NULL) {
        report->mission_progress_result = vp_mission_progress_outbox_publish_one(
            service->mission_progress, service->dispatcher->mission_upload);
    }
    if (service->failsafe_status != NULL) {
        report->failsafe_status_result =
            vp_mavlink_failsafe_status_publish_one(service->failsafe_status);
    }
    if (service->mission_current_enabled &&
        now_us >= service->mission_current_next_release_us) {
        vp_time_us_t next_release_us;
        result = vp_scheduler_advance_release(
            service->mission_current_next_release_us, now_us,
            service->mission_current_period_us, &next_release_us,
            &report->mission_current_skipped_releases);
        if (result == VP_RESULT_OK) {
            service->mission_current_next_release_us = next_release_us;
            report->mission_current_result =
                vp_mavlink_mission_upload_publish_current(
                    service->dispatcher->mission_upload,
                    service->dispatcher->mission_upload->mission->current_sequence);
        } else {
            report->mission_current_result = result;
        }
    }
    if (service->telemetry_publisher != NULL) {
        report->telemetry_result = vp_mavlink_telemetry_publisher_poll(
            service->telemetry_publisher, now_us, &report->telemetry);
    }

    return vp_mavlink_runtime_pump(service->runtime, now_us,
                                   receive_budget_bytes, &report->pump);
}
