#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "failsafe.h"
#include "ekf.h"
#include "mavlink.h"
#include "mission.h"
#include "navigation.h"
#include "parameters.h"
#include "scheduler.h"
#include "sensor_health.h"
#include "actuator_output.h"

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "fault scenario failed: %s:%d: %s\n", \
                __FILE__, __LINE__, #condition); \
        return false; \
    } \
} while (0)

static bool sensor_faults(void)
{
    vp_sensor_health_t health;
    vp_sensor_health_snapshot_t snapshot;
    const vp_sensor_health_config_t gnss_config = {
        VP_GNSS_HAS_POSITION, 100U, 1U};
    const vp_sensor_health_config_t imu_config = {
        VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL, 100U, 1U};
    vp_sample_header_t header = {100U, true};
    vp_navigation_t navigation;
    const vp_navigation_config_t nav_config = {100.0};
    const vp_navigation_home_eligibility_t eligible = {true, true, true, true};
    const vp_geodetic_position_t home = {
        0.0, 0.0, 0.0f, VP_ALTITUDE_REFERENCE_MSL};
    const vp_geodetic_position_t jump = {
        1.0, 0.0, 0.0f, VP_ALTITUDE_REFERENCE_MSL};
    vp_vec3f_t ned;

    /* GNSS loss and delayed delivery both become stale at query time. */
    CHECK(vp_sensor_health_initialize(&health, &gnss_config) == VP_RESULT_OK);
    CHECK(vp_sensor_health_observe(&health, VP_RESULT_OK, &header,
                                   VP_GNSS_HAS_POSITION, 100U) == VP_RESULT_OK);
    CHECK(vp_sensor_health_observe(&health, VP_RESULT_NOT_READY, NULL, 0U,
                                   150U) == VP_RESULT_OK);
    CHECK(vp_sensor_health_get_snapshot(&health, 201U, &snapshot) ==
          VP_RESULT_OK);
    CHECK(snapshot.status == VP_SENSOR_HEALTH_STALE); /* GNSS loss */

    CHECK(vp_sensor_health_initialize(&health, &gnss_config) == VP_RESULT_OK);
    header = (vp_sample_header_t){100U, true};
    CHECK(vp_sensor_health_observe(&health, VP_RESULT_OK, &header,
                                   VP_GNSS_HAS_POSITION, 100U) == VP_RESULT_OK);
    header.sample_time_us = 90U;
    CHECK(vp_sensor_health_observe(&health, VP_RESULT_OK, &header,
                                   VP_GNSS_HAS_POSITION, 200U) == VP_RESULT_OK);
    CHECK(health.status == VP_SENSOR_HEALTH_FAULT); /* delayed/out-of-order GNSS */

    CHECK(vp_sensor_health_initialize(&health, &gnss_config) == VP_RESULT_OK);
    CHECK(vp_sensor_health_observe(&health, VP_RESULT_DATA_INVALID, NULL, 0U,
                                   100U) == VP_RESULT_OK);
    CHECK(vp_sensor_health_get_snapshot(&health, 100U, &snapshot) ==
          VP_RESULT_OK);
    CHECK(snapshot.status == VP_SENSOR_HEALTH_FAULT); /* invalid GNSS */

    CHECK(vp_sensor_health_initialize(&health, &imu_config) == VP_RESULT_OK);
    header = (vp_sample_header_t){100U, true};
    CHECK(vp_sensor_health_observe(&health, VP_RESULT_OK, &header,
                                   imu_config.required_fields, 100U) == VP_RESULT_OK);
    CHECK(vp_sensor_health_get_snapshot(&health, 201U, &snapshot) ==
          VP_RESULT_OK);
    CHECK(snapshot.status == VP_SENSOR_HEALTH_STALE); /* IMU timeout */

    CHECK(vp_sensor_health_initialize(&health, &imu_config) == VP_RESULT_OK);
    header = (vp_sample_header_t){100U, false};
    CHECK(vp_sensor_health_observe(&health, VP_RESULT_OK, &header,
                                   imu_config.required_fields, 100U) == VP_RESULT_OK);
    CHECK(health.status == VP_SENSOR_HEALTH_FAULT); /* invalid timestamp */

    CHECK(vp_navigation_init(&navigation, &nav_config) == VP_RESULT_OK);
    CHECK(vp_navigation_capture_home(&navigation, &home, &eligible) == VP_RESULT_OK);
    CHECK(vp_navigation_geodetic_to_ned(&navigation, &jump, &ned) ==
          VP_RESULT_DATA_INVALID); /* out-of-envelope GNSS jump */
    return true;
}

static bool estimator_corruption(void)
{
    vp_ekf_config_t config = {0};
    vp_ekf_nominal_state_t initial = {0};
    float covariance[VP_EKF_ERROR_STATE_SIZE];
    vp_ekf_t ekf;
    vp_ekf_output_t output;
    vp_imu_sample_t sample = {0};
    uint32_t i;
    config.gravity_m_s2 = 9.80665f;
    config.maximum_imu_dt_us = 10000U;
    config.gyro_noise_variance = 0.01f;
    config.accel_noise_variance = 0.01f;
    config.gyro_bias_walk_variance = 0.001f;
    config.accel_bias_walk_variance = 0.001f;
    config.minimum_quaternion_norm = 0.1f;
    config.maximum_covariance_asymmetry = 0.01f;
    config.maximum_imu_angular_rate_rad_s = 1000000.0f;
    config.maximum_imu_specific_force_m_s2 = 1000000.0f;
    config.maximum_gnss_position_innovation_squared = 25.0f;
    config.maximum_gnss_velocity_innovation_squared = 25.0f;
    config.maximum_baro_altitude_innovation_squared = 25.0f;
    config.maximum_stationary_velocity_innovation_squared = 25.0f;
    config.maximum_compass_yaw_innovation_squared = 25.0f;
    config.maximum_position_norm_m = 1000000.0f;
    config.maximum_velocity_norm_m_s = 10000.0f;
    config.maximum_gyro_bias_norm_rad_s = 1000.0f;
    config.maximum_accel_bias_norm_m_s2 = 10000.0f;
    initial.attitude_body_to_ned.w = 1.0f;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; ++i) {
        config.maximum_covariance_diagonal[i] = 100.0f;
        covariance[i] = 1.0f;
    }
    CHECK(vp_ekf_initialize(&config, &initial, covariance, 100U, &ekf) ==
          VP_RESULT_OK);
    sample.header.timestamp_valid = true;
    sample.header.sample_time_us = 200U;
    sample.valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    sample.acceleration_body_frd_m_s2 = (vp_vec3f_t){NAN, 0.0f, -9.80665f};
    CHECK(vp_ekf_predict_imu(&ekf, &sample) == VP_RESULT_DATA_INVALID);
    CHECK(ekf.health == VP_EKF_HEALTH_DEGRADED);
    CHECK(ekf.rejected_imu_samples == 1U);
    CHECK(vp_ekf_get_output(&ekf, &output) == VP_RESULT_OK);
    CHECK(output.nominal.position_ned_m.x == 0.0f);
    return true;
}

static vp_failsafe_input_t healthy_armed_input(vp_flight_mode_t mode)
{
    vp_failsafe_input_t input = {0};
    input.flight.safety_state = VP_VEHICLE_ARMED;
    input.flight.flight_mode = mode;
    input.flight.armable = true;
    input.estimator_valid = true;
    input.attitude_valid = true;
    input.navigation_valid = true;
    input.position_valid = true;
    input.home_valid = true;
    input.gnss_valid = true;
    input.altitude_valid = true;
    input.vertical_state_valid = true;
    input.receiver_healthy = true;
    input.control_input_valid = true;
    input.controllers_healthy = true;
    input.actuator_healthy = true;
    input.rtl_guidance_ready = true;
    input.land_guidance_ready = true;
    input.battery_state = VP_FAILSAFE_BATTERY_VALID;
    input.communication_heartbeat_valid = true;
    input.communication_age_valid = true;
    input.communication_age_us = 10U;
    return input;
}

static bool initialize_failsafe(vp_failsafe_t *failsafe)
{
    const vp_failsafe_config_t config = {100U, 1000U, 10000U, false};
    return vp_failsafe_initialize(&config, failsafe) == VP_RESULT_OK;
}

typedef struct {
    vp_result_t write_result;
    vp_result_t safe_result;
    uint32_t write_calls;
    uint32_t safe_calls;
} fault_actuator_t;

static vp_result_t fault_actuator_initialize(void *context)
{
    (void)context;
    return VP_RESULT_OK;
}

static vp_result_t fault_actuator_write(
    void *context,
    const vp_actuator_command_t *command)
{
    fault_actuator_t *actuator = (fault_actuator_t *)context;
    if (command == NULL || !command->enabled) return VP_RESULT_INVALID_ARGUMENT;
    actuator->write_calls++;
    return actuator->write_result;
}

static vp_result_t fault_actuator_force_safe(void *context)
{
    fault_actuator_t *actuator = (fault_actuator_t *)context;
    actuator->safe_calls++;
    return actuator->safe_result;
}

static bool actuator_output_fault(void)
{
    fault_actuator_t fake = {VP_RESULT_IO_ERROR, VP_RESULT_OK, 0U, 0U};
    vp_actuator_interface_t interface = {0};
    vp_actuator_command_t command = {0};
    vp_actuator_output_t owner = VP_ACTUATOR_OUTPUT_INITIALIZER;
    unsigned int motor;

    interface.context = &fake;
    interface.initialize = fault_actuator_initialize;
    interface.write = fault_actuator_write;
    interface.force_safe = fault_actuator_force_safe;
    command.enabled = true;
    for (motor = 0U; motor < VP_MOTOR_COUNT; ++motor) {
        command.motor_demand[motor] = 0.5f;
    }

    CHECK(vp_actuator_output_initialize(&interface, &owner) == VP_RESULT_OK);
    CHECK(owner.state == VP_ACTUATOR_OUTPUT_SAFE);
    CHECK(fake.safe_calls == 1U);
    CHECK(vp_actuator_output_apply(&owner, VP_VEHICLE_ARMED, &command) ==
          VP_RESULT_IO_ERROR);
    CHECK(fake.write_calls == 1U);
    CHECK(fake.safe_calls == 2U); /* failed write immediately requests safe */
    CHECK(owner.state == VP_ACTUATOR_OUTPUT_FAULT);
    CHECK(owner.last_apply_result == VP_RESULT_IO_ERROR);
    CHECK(owner.last_safe_result == VP_RESULT_OK);

    fake.safe_result = VP_RESULT_IO_ERROR;
    CHECK(vp_actuator_output_force_safe(&owner) == VP_RESULT_IO_ERROR);
    CHECK(fake.safe_calls == 3U);
    CHECK(owner.state == VP_ACTUATOR_OUTPUT_FAULT);
    return true;
}

static bool safety_faults(void)
{
    vp_failsafe_t failsafe;
    vp_failsafe_input_t input;
    vp_failsafe_decision_t decision;
    vp_flight_modes_t modes;
    vp_flight_readiness_t readiness = {0};
    vp_flight_mode_status_t mode_status;

    CHECK(initialize_failsafe(&failsafe));
    input = healthy_armed_input(VP_FLIGHT_MODE_POS_HOLD);
    input.receiver_healthy = false;
    CHECK(vp_failsafe_evaluate(&failsafe, &input, &decision) == VP_RESULT_OK);
    CHECK(decision.has_target_mode && decision.target_mode == VP_FLIGHT_MODE_RTL);
    CHECK(decision.selected_reason == VP_FAILSAFE_REASON_RECEIVER); /* RC loss */

    CHECK(initialize_failsafe(&failsafe));
    input = healthy_armed_input(VP_FLIGHT_MODE_AUTO_MISSION);
    input.communication_heartbeat_valid = false;
    input.communication_age_valid = false;
    input.communication_loss_detected = true;
    CHECK(vp_failsafe_evaluate(&failsafe, &input, &decision) == VP_RESULT_OK);
    CHECK(decision.mission_abort_required);
    CHECK(decision.target_mode == VP_FLIGHT_MODE_RTL); /* telemetry loss */

    CHECK(initialize_failsafe(&failsafe));
    input = healthy_armed_input(VP_FLIGHT_MODE_STABILIZE);
    input.battery_state = VP_FAILSAFE_BATTERY_WARNING;
    CHECK(vp_failsafe_evaluate(&failsafe, &input, &decision) == VP_RESULT_OK);
    CHECK(decision.action == VP_FAILSAFE_ACTION_REPORT_WARNING);
    CHECK(decision.selected_reason == VP_FAILSAFE_REASON_BATTERY_WARNING);

    CHECK(initialize_failsafe(&failsafe));
    input = healthy_armed_input(VP_FLIGHT_MODE_STABILIZE);
    input.battery_state = VP_FAILSAFE_BATTERY_CRITICAL;
    CHECK(vp_failsafe_evaluate(&failsafe, &input, &decision) == VP_RESULT_OK);
    CHECK(decision.critical_latched);
    CHECK(decision.selected_reason == VP_FAILSAFE_REASON_BATTERY_CRITICAL);

    /* Actuator health becomes a mode-exit fault; no verified guidance remains. */
    CHECK(vp_flight_modes_initialize(&modes) == VP_RESULT_OK);
    modes.safety_state = VP_VEHICLE_ARMED;
    readiness.attitude_valid = true;
    readiness.control_input_valid = true;
    readiness.controllers_healthy = true;
    readiness.actuator_healthy = false;
    CHECK(vp_flight_modes_get_status(&modes, &readiness, &mode_status) ==
          VP_RESULT_OK);
    CHECK(mode_status.mode_exit_required);
    CHECK(initialize_failsafe(&failsafe));
    input = healthy_armed_input(VP_FLIGHT_MODE_STABILIZE);
    input.actuator_healthy = false;
    input.flight = mode_status;
    CHECK(vp_failsafe_evaluate(&failsafe, &input, &decision) == VP_RESULT_OK);
    CHECK(decision.action == VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE);
    CHECK(decision.critical_latched); /* actuator failure */

    CHECK(initialize_failsafe(&failsafe));
    input = healthy_armed_input(VP_FLIGHT_MODE_STABILIZE);
    input.critical_control_failure = true; /* aggregated motor-fault input */
    CHECK(vp_failsafe_evaluate(&failsafe, &input, &decision) == VP_RESULT_OK);
    CHECK(decision.critical_latched);
    CHECK(decision.selected_reason == VP_FAILSAFE_REASON_CRITICAL_CONTROL);
    return true;
}

static bool timing_overrun(void)
{
    const vp_scheduler_task_config_t task = {
        1U, 1000U, 1000U, 5U, VP_SCHEDULER_TASK_FLIGHT_CRITICAL};
    const vp_scheduler_policy_t policy = {5000U, 2U, 3U};
    vp_scheduler_t scheduler;
    vp_scheduler_timing_report_t report;
    CHECK(vp_scheduler_init(&scheduler, &task, 1U, &policy) == VP_RESULT_OK);
    CHECK(vp_scheduler_record_completion(&scheduler, 1U, 1000U, 1001U, 2001U,
                                         &report) == VP_RESULT_OK);
    CHECK(report.overrun_level == VP_SCHEDULER_OVERRUN_ISOLATED);
    CHECK(vp_scheduler_record_completion(&scheduler, 1U, 3000U, 3001U, 4001U,
                                         &report) == VP_RESULT_OK);
    CHECK(report.overrun_level == VP_SCHEDULER_OVERRUN_REPEATED);
    CHECK(vp_scheduler_record_completion(&scheduler, 1U, 5000U, 5001U, 6001U,
                                         &report) == VP_RESULT_OK);
    CHECK(report.overrun_level == VP_SCHEDULER_OVERRUN_SEVERE);
    CHECK(report.recommend_failsafe_review);
    return true;
}

static vp_result_t mock_crc_extra(void *context, uint32_t id, uint8_t *out_extra)
{
    (void)context;
    if (id != 77U) return VP_RESULT_UNSUPPORTED;
    *out_extra = 42U;
    return VP_RESULT_OK;
}

static bool malformed_mavlink(void)
{
    vp_mavlink_message_t message = {0};
    vp_mavlink_message_t output;
    vp_mavlink_parser_t parser;
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t length = 0U;
    uint16_t i;
    bool ready = false;
    vp_result_t result = VP_RESULT_NOT_READY;
    message.version = 2U;
    message.sequence = 1U;
    message.system_id = 255U;
    message.component_id = 190U;
    message.message_id = 77U;
    message.payload_length = 1U;
    message.payload[0] = 3U;
    CHECK(vp_mavlink_encode(&message, mock_crc_extra, NULL, frame,
                            sizeof(frame), &length) == VP_RESULT_OK);
    frame[length - 1U] ^= 0x80U;
    CHECK(vp_mavlink_parser_initialize(&parser, mock_crc_extra, NULL) ==
          VP_RESULT_OK);
    for (i = 0U; i < length; ++i) {
        result = vp_mavlink_parser_feed(&parser, frame[i], &output, &ready);
    }
    CHECK(result == VP_RESULT_DATA_INVALID);
    CHECK(!ready && parser.invalid_frames == 1U);
    return true;
}

static bool mission_faults(void)
{
    vp_mission_t mission;
    vp_mission_t empty_mission;
    const vp_mission_config_t config = {5U, 1000U};
    const vp_mission_waypoint_t original_waypoint = {
        {0.0, 0.0, 1.0f, VP_ALTITUDE_REFERENCE_HOME_RELATIVE},
        1.0f, 1.0f, 0.5f, 10000U};
    vp_mission_waypoint_t replacement_waypoint = original_waypoint;
    vp_mission_waypoint_t invalid_waypoint = original_waypoint;
    vp_mission_waypoint_t readback;

    CHECK(vp_mission_initialize(&mission, &config) == VP_RESULT_OK);
    CHECK(vp_mission_upload_begin(&mission, 1U, 1U, 0U) == VP_RESULT_OK);
    CHECK(vp_mission_upload_item(&mission, 1U, 0U,
                                 &original_waypoint, 1U) == VP_RESULT_OK);
    CHECK(vp_mission_upload_commit(&mission, 1U, 2U) == VP_RESULT_OK);

    replacement_waypoint.position.latitude_deg = 0.001;
    invalid_waypoint.acceptance_radius_m = -1.0f;
    CHECK(vp_mission_upload_begin(&mission, 2U, 2U, 3U) == VP_RESULT_OK);
    CHECK(vp_mission_upload_item(&mission, 2U, 0U,
                                 &replacement_waypoint, 4U) == VP_RESULT_OK);
    CHECK(vp_mission_upload_item(&mission, 2U, 1U, &invalid_waypoint, 5U) ==
          VP_RESULT_DATA_INVALID); /* invalid replacement item */
    CHECK(mission.state == VP_MISSION_STATE_READY);
    CHECK(mission.committed_count == 1U);
    CHECK(vp_mission_readback(&mission, 0U, &readback) == VP_RESULT_OK);
    CHECK(readback.position.latitude_deg ==
          original_waypoint.position.latitude_deg);

    CHECK(vp_mission_upload_begin(&mission, 3U, 2U, 6U) == VP_RESULT_OK);
    CHECK(vp_mission_upload_item(&mission, 3U, 0U,
                                 &replacement_waypoint, 7U) == VP_RESULT_OK);
    vp_mission_upload_cancel(&mission); /* interrupted replacement transfer */
    CHECK(mission.state == VP_MISSION_STATE_READY);
    CHECK(mission.committed_count == 1U);
    CHECK(vp_mission_readback(&mission, 0U, &readback) == VP_RESULT_OK);
    CHECK(readback.position.latitude_deg ==
          original_waypoint.position.latitude_deg);

    CHECK(vp_mission_initialize(&empty_mission, &config) == VP_RESULT_OK);
    CHECK(vp_mission_upload_begin(&empty_mission, 4U, 1U, 0U) ==
          VP_RESULT_OK);
    CHECK(vp_mission_upload_item(&empty_mission, 4U, 0U,
                                 &invalid_waypoint, 1U) ==
          VP_RESULT_DATA_INVALID);
    CHECK(empty_mission.state == VP_MISSION_STATE_EMPTY);
    CHECK(empty_mission.committed_count == 0U);
    return true;
}

typedef struct {
    uint8_t bytes[VP_PARAMETERS_MAX_STORAGE_SIZE];
    uint16_t length;
} corrupt_store_t;

static vp_result_t corrupt_read(void *context, uint8_t *buffer,
                                uint16_t capacity, uint16_t *out_length)
{
    corrupt_store_t *store = (corrupt_store_t *)context;
    if (capacity < store->length) return VP_RESULT_INVALID_ARGUMENT;
    memcpy(buffer, store->bytes, store->length);
    *out_length = store->length;
    return VP_RESULT_OK;
}

static vp_result_t sink_write(void *context, const uint8_t *data, uint16_t length)
{
    (void)context;
    (void)data;
    (void)length;
    return VP_RESULT_OK;
}

static bool parameter_corruption(void)
{
    corrupt_store_t store = {{0U}, 14U};
    const vp_parameter_definition_t definition = {
        1U, "critical_gain", VP_PARAMETER_TYPE_FLOAT32,
        {.float32 = 0.5f}, {.float32 = 0.1f}, {.float32 = 1.0f},
        true, true, true, VP_PARAMETER_RUNTIME_DISARMED_ONLY, NULL, NULL};
    const vp_parameters_config_t config = {1U, 100U};
    const vp_parameter_storage_t storage = {&store, corrupt_read, sink_write};
    vp_parameters_t parameters;
    vp_parameters_status_t status;
    vp_parameter_typed_value_t value;
    CHECK(vp_parameters_initialize(&parameters, &definition, 1U, &config,
                                   &storage) == VP_RESULT_OK);
    CHECK(vp_parameters_load(&parameters) == VP_RESULT_DATA_INVALID);
    CHECK(vp_parameters_get_status(&parameters, &status) == VP_RESULT_OK);
    CHECK(status.storage_fault);
    CHECK(vp_parameters_get(&parameters, 1U, &value) == VP_RESULT_OK);
    CHECK(value.value.float32 == 0.5f); /* validated default retained */
    return true;
}

int main(void)
{
    const struct {
        const char *name;
        bool (*run)(void);
    } scenarios[] = {
        {"actuator command write failure and failed safe retry",
         actuator_output_fault},
        {"GNSS loss/delay/invalid/jump and IMU timeout/timestamp", sensor_faults},
        {"estimator corruption", estimator_corruption},
        {"RC/telemetry/battery/actuator/motor fault policy", safety_faults},
        {"timing overrun escalation", timing_overrun},
        {"malformed MAVLink checksum", malformed_mavlink},
        {"invalid/interrupted mission upload", mission_faults},
        {"corrupt parameter snapshot", parameter_corruption},
    };
    unsigned int i;
    for (i = 0U; i < sizeof(scenarios) / sizeof(scenarios[0]); ++i) {
        if (!scenarios[i].run()) return 1;
        printf("PASS: %s\n", scenarios[i].name);
    }
    printf("PASS: %lu deterministic fault groups\n",
           (unsigned long)(sizeof(scenarios) / sizeof(scenarios[0])));
    return 0;
}
