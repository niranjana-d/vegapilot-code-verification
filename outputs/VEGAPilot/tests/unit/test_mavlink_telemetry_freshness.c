#include <assert.h>
#include <string.h>

#include "mavlink_telemetry_freshness.h"

static void test_age_gates_valid_streams(void)
{
    vp_mavlink_telemetry_snapshot_t snapshot;
    vp_mavlink_telemetry_freshness_t age;
    memset(&snapshot, 0, sizeof(snapshot));
    memset(&age, 0, sizeof(age));
    snapshot.heartbeat_valid = true;
    snapshot.attitude_valid = true;
    snapshot.estimated_position_valid = true;
    snapshot.raw_gps_valid = true;
    snapshot.battery_valid = true;
    snapshot.roll_rad = 1.25f;
    age.attitude = (vp_telemetry_sample_age_t){true, 900U, 100U};
    age.estimated_position = (vp_telemetry_sample_age_t){true, 899U, 100U};
    age.raw_gps = (vp_telemetry_sample_age_t){true, 800U, 200U};
    age.battery = (vp_telemetry_sample_age_t){true, 1000U, 10U};

    assert(vp_mavlink_telemetry_freshness_apply(&snapshot, &age, 1000U) == VP_RESULT_OK);
    assert(snapshot.heartbeat_valid);
    assert(snapshot.attitude_valid);
    assert(!snapshot.estimated_position_valid);
    assert(snapshot.raw_gps_valid);
    assert(snapshot.battery_valid);
    assert(snapshot.roll_rad == 1.25f);
}

static void test_invalid_or_future_timestamps_fail_closed(void)
{
    vp_mavlink_telemetry_snapshot_t snapshot;
    vp_mavlink_telemetry_freshness_t age;
    memset(&snapshot, 0, sizeof(snapshot));
    memset(&age, 0, sizeof(age));
    snapshot.attitude_valid = true;
    snapshot.estimated_position_valid = true;
    snapshot.raw_gps_valid = true;
    snapshot.battery_valid = true;
    age.attitude = (vp_telemetry_sample_age_t){true, 1U, 0U};
    age.estimated_position = (vp_telemetry_sample_age_t){true, 11U, 100U};
    age.raw_gps = (vp_telemetry_sample_age_t){false, 0U, 100U};
    age.battery = (vp_telemetry_sample_age_t){true, 8U, 1U};

    assert(vp_mavlink_telemetry_freshness_apply(&snapshot, &age, 10U) == VP_RESULT_OK);
    assert(!snapshot.attitude_valid);
    assert(!snapshot.estimated_position_valid);
    assert(!snapshot.raw_gps_valid);
    assert(!snapshot.battery_valid);
}

int main(void)
{
    test_age_gates_valid_streams();
    test_invalid_or_future_timestamps_fail_closed();
    return 0;
}
