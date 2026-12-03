#include <assert.h>

#include "gnss_health_binding.h"
#include "sensors.h"

static void test_gnss_health_maps_only_fresh_usable_position_and_fix(void)
{
    const uint32_t position_and_fix =
        VP_GNSS_HAS_POSITION | VP_GNSS_HAS_FIX;
    vp_sensor_health_snapshot_t snapshot = {0};
    vp_failsafe_input_t input = {0};

    snapshot.status = VP_SENSOR_HEALTH_HEALTHY;
    snapshot.has_sample = true;
    snapshot.last_valid_fields = position_and_fix;
    assert(vp_gnss_health_bind_snapshot(&snapshot, &input) == VP_RESULT_OK);
    assert(input.gnss_valid);

    snapshot.status = VP_SENSOR_HEALTH_DEGRADED;
    snapshot.last_valid_fields = position_and_fix;
    assert(vp_gnss_health_bind_snapshot(&snapshot, &input) == VP_RESULT_OK);
    assert(input.gnss_valid);

    snapshot.status = VP_SENSOR_HEALTH_STALE;
    assert(vp_gnss_health_bind_snapshot(&snapshot, &input) == VP_RESULT_OK);
    assert(!input.gnss_valid);

    snapshot.status = VP_SENSOR_HEALTH_FAULT;
    assert(vp_gnss_health_bind_snapshot(&snapshot, &input) == VP_RESULT_OK);
    assert(!input.gnss_valid);

    snapshot.status = VP_SENSOR_HEALTH_HEALTHY;
    snapshot.last_valid_fields = VP_GNSS_HAS_POSITION;
    assert(vp_gnss_health_bind_snapshot(&snapshot, &input) == VP_RESULT_OK);
    assert(!input.gnss_valid);

    snapshot.last_valid_fields = position_and_fix;
    snapshot.has_sample = false;
    assert(vp_gnss_health_bind_snapshot(&snapshot, &input) == VP_RESULT_OK);
    assert(!input.gnss_valid);
}

static void test_invalid_gnss_snapshot_preserves_policy_input(void)
{
    vp_sensor_health_snapshot_t snapshot = {0};
    vp_failsafe_input_t input = {0};

    snapshot.status = (vp_sensor_health_status_t)99;
    input.gnss_valid = true;
    assert(vp_gnss_health_bind_snapshot(&snapshot, &input) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert(input.gnss_valid);
}

int main(void)
{
    test_gnss_health_maps_only_fresh_usable_position_and_fix();
    test_invalid_gnss_snapshot_preserves_policy_input();
    return 0;
}
