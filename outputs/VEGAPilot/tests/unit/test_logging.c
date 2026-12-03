#include <assert.h>
#include <string.h>

#include "logging.h"

typedef struct {
    bool locked;
    uint16_t last_event;
    uint32_t writes;
} fake_logging_t;

static bool try_lock(void *context)
{
    fake_logging_t *fake = (fake_logging_t *)context;
    if (fake->locked) return false;
    fake->locked = true;
    return true;
}

static void unlock(void *context)
{
    ((fake_logging_t *)context)->locked = false;
}

static vp_result_t write_record(void *context, const vp_log_record_t *record)
{
    fake_logging_t *fake = (fake_logging_t *)context;
    fake->last_event = record->event_id;
    fake->writes++;
    return VP_RESULT_OK;
}

static void test_priority_retention_and_drain(void)
{
    fake_logging_t fake = {false, 0U, 0U};
    vp_logging_t logging;
    const vp_logging_config_t config = {2U, &fake, try_lock, unlock};
    const vp_logging_sink_t sink = {&fake, write_record};
    vp_log_record_t record = {0};
    vp_logging_stats_t stats;

    assert(vp_logging_initialize(&logging, &config, &sink) == VP_RESULT_OK);
    record.type = VP_LOG_RECORD_EVENT;
    record.priority = VP_LOG_PRIORITY_DEBUG;
    record.event_id = 10U;
    assert(vp_logging_emit(&logging, &record) == VP_RESULT_OK);
    record.priority = VP_LOG_PRIORITY_INFO;
    record.event_id = 20U;
    assert(vp_logging_emit(&logging, &record) == VP_RESULT_OK);
    record.priority = VP_LOG_PRIORITY_SAFETY;
    record.event_id = 30U;
    assert(vp_logging_emit(&logging, &record) == VP_RESULT_OK);
    assert(vp_logging_get_stats(&logging, &stats) == VP_RESULT_OK);
    assert(stats.queued_records == 2U);
    assert(stats.dropped_by_priority[VP_LOG_PRIORITY_DEBUG] == 1U);
    assert(vp_logging_drain_one(&logging) == VP_RESULT_OK);
    assert(fake.last_event == 30U);
    assert(fake.writes == 1U);
}

static void test_busy_lock_returns_without_sink_work(void)
{
    fake_logging_t fake = {true, 0U, 0U};
    vp_logging_t logging;
    const vp_logging_config_t config = {2U, &fake, try_lock, unlock};
    const vp_logging_sink_t sink = {&fake, write_record};
    vp_log_record_t record = {0};
    assert(vp_logging_initialize(&logging, &config, &sink) == VP_RESULT_OK);
    record.type = VP_LOG_RECORD_EVENT;
    record.priority = VP_LOG_PRIORITY_INFO;
    assert(vp_logging_emit(&logging, &record) == VP_RESULT_NOT_READY);
    assert(fake.writes == 0U);
}

int main(void)
{
    test_priority_retention_and_drain();
    test_busy_lock_returns_without_sink_work();
    return 0;
}
