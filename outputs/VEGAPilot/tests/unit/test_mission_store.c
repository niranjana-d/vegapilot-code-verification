#include <assert.h>
#include <string.h>

#include "mission_store.h"

static vp_mission_waypoint_t waypoint(double latitude, double longitude,
                                      float altitude,
                                      vp_altitude_reference_t reference,
                                      float horizontal_radius,
                                      float vertical_radius,
                                      float maximum_speed,
                                      uint64_t timeout_us)
{
    const vp_mission_waypoint_t result = {
        {latitude, longitude, altitude, reference},
        horizontal_radius, vertical_radius, maximum_speed, timeout_us};
    return result;
}

static void upload_plan(vp_mission_t *mission,
                        const vp_mission_config_t *config,
                        const vp_mission_waypoint_t *waypoints,
                        uint16_t count)
{
    uint16_t index;
    assert(vp_mission_initialize(mission, config) == VP_RESULT_OK);
    assert(vp_mission_upload_begin(mission, 21U, count, 0U) == VP_RESULT_OK);
    for (index = 0U; index < count; index++) {
        assert(vp_mission_upload_item(mission, 21U, index, &waypoints[index],
                                      (uint64_t)index + 1U) == VP_RESULT_OK);
    }
    assert(vp_mission_upload_commit(mission, 21U, (uint64_t)count + 1U) ==
           VP_RESULT_OK);
}

static void assert_waypoint_equal(const vp_mission_waypoint_t *actual,
                                  const vp_mission_waypoint_t *expected)
{
    assert(actual->position.latitude_deg == expected->position.latitude_deg);
    assert(actual->position.longitude_deg == expected->position.longitude_deg);
    assert(actual->position.altitude_m == expected->position.altitude_m);
    assert(actual->position.altitude_reference ==
           expected->position.altitude_reference);
    assert(actual->acceptance_radius_m == expected->acceptance_radius_m);
    assert(actual->vertical_acceptance_radius_m ==
           expected->vertical_acceptance_radius_m);
    assert(actual->maximum_speed_m_s == expected->maximum_speed_m_s);
    assert(actual->timeout_us == expected->timeout_us);
}

static void test_complete_snapshot_round_trip(void)
{
    const vp_mission_config_t config = {12U, 2000000U};
    const vp_mission_waypoint_t expected[] = {
        {{12.3456789, 77.1234567, 18.25f,
          VP_ALTITUDE_REFERENCE_MSL}, 4.5f, 2.75f, 3.25f, 987654321U},
        {{-45.125, 170.875, 123.5f,
          VP_ALTITUDE_REFERENCE_WGS84_ELLIPSOID}, 8.0f, 6.0f, 11.0f,
         1234567890123ULL}
    };
    vp_mission_t source;
    vp_mission_t decoded;
    vp_mission_waypoint_t actual;
    uint8_t record[VP_MISSION_STORE_MAX_RECORD_SIZE];
    uint16_t length = 0U;

    upload_plan(&source, &config, expected, 2U);
    assert(vp_mission_store_encode(&source, record, sizeof(record), &length) ==
           VP_RESULT_OK);
    assert(length == VP_MISSION_STORE_HEADER_SIZE +
                     2U * VP_MISSION_STORE_WAYPOINT_SIZE +
                     VP_MISSION_STORE_CRC_SIZE);
    assert(vp_mission_store_decode(&config, record, length, &decoded) ==
           VP_RESULT_OK);
    assert(decoded.committed_count == 2U);
    assert(decoded.state == VP_MISSION_STATE_READY);
    assert(vp_mission_readback(&decoded, 0U, &actual) == VP_RESULT_OK);
    assert_waypoint_equal(&actual, &expected[0]);
    assert(vp_mission_readback(&decoded, 1U, &actual) == VP_RESULT_OK);
    assert_waypoint_equal(&actual, &expected[1]);
}

static void test_invalid_records_preserve_destination(void)
{
    const vp_mission_config_t config = {8U, 1000000U};
    const vp_mission_waypoint_t source_waypoint = waypoint(
        1.25, 2.5, 40.0f, VP_ALTITUDE_REFERENCE_HOME_RELATIVE,
        3.0f, 2.0f, 1.0f, 5000000U);
    const vp_mission_waypoint_t prior_waypoint = waypoint(
        10.0, 20.0, 30.0f, VP_ALTITUDE_REFERENCE_HOME_RELATIVE,
        4.0f, 3.0f, 2.0f, 6000000U);
    vp_mission_t source;
    vp_mission_t destination;
    uint8_t record[VP_MISSION_STORE_MAX_RECORD_SIZE];
    uint8_t corrupted[VP_MISSION_STORE_MAX_RECORD_SIZE];
    uint16_t length = 0U;

    upload_plan(&source, &config, &source_waypoint, 1U);
    upload_plan(&destination, &config, &prior_waypoint, 1U);
    assert(vp_mission_store_encode(&source, record, sizeof(record), &length) ==
           VP_RESULT_OK);
    memcpy(corrupted, record, length);
    corrupted[10] ^= 0x80U;
    assert(vp_mission_store_decode(&config, corrupted, length, &destination) ==
           VP_RESULT_DATA_INVALID);
    assert(destination.committed_count == 1U);
    assert_waypoint_equal(&destination.committed[0], &prior_waypoint);

    memcpy(corrupted, record, length);
    corrupted[4] = (uint8_t)(VP_MISSION_STORE_FORMAT_VERSION + 1U);
    assert(vp_mission_store_decode(&config, corrupted, length, &destination) ==
           VP_RESULT_DATA_INVALID);
    assert(destination.committed_count == 1U);
    assert_waypoint_equal(&destination.committed[0], &prior_waypoint);

    assert(vp_mission_store_decode(&config, record, (uint16_t)(length - 1U),
                                   &destination) == VP_RESULT_DATA_INVALID);
    assert(destination.committed_count == 1U);
    assert_waypoint_equal(&destination.committed[0], &prior_waypoint);
    assert(vp_mission_store_decode(&config, record,
        (uint16_t)(VP_MISSION_STORE_MAX_RECORD_SIZE + 1U), &destination) ==
        VP_RESULT_DATA_INVALID);
}

static void test_encode_capacity_and_empty_snapshot(void)
{
    const vp_mission_config_t config = {5U, 1000000U};
    vp_mission_t empty;
    uint8_t record[VP_MISSION_STORE_MAX_RECORD_SIZE];
    uint16_t length = 77U;

    assert(vp_mission_initialize(&empty, &config) == VP_RESULT_OK);
    assert(vp_mission_store_encode(&empty, record,
        (uint16_t)(VP_MISSION_STORE_HEADER_SIZE + VP_MISSION_STORE_CRC_SIZE - 1U),
        &length) == VP_RESULT_INVALID_ARGUMENT);
    assert(length == 77U);
    assert(vp_mission_store_encode(&empty, record, sizeof(record), &length) ==
           VP_RESULT_OK);
    assert(length == VP_MISSION_STORE_HEADER_SIZE +
                     VP_MISSION_STORE_CRC_SIZE);
    assert(vp_mission_store_decode(&config, record, length, &empty) ==
           VP_RESULT_OK);
    assert(empty.committed_count == 0U);
    assert(empty.state == VP_MISSION_STATE_EMPTY);
}

int main(void)
{
    test_complete_snapshot_round_trip();
    test_invalid_records_preserve_destination();
    test_encode_capacity_and_empty_snapshot();
    return 0;
}
