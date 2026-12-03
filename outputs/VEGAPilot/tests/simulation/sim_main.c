#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "attitude_controller.h"
#include "battery.h"
#include "ekf.h"
#include "math_utils.h"
#include "mission.h"
#include "motor_mixer.h"
#include "navigation.h"
#include "position_controller.h"
#include "rate_controller.h"
#include "receiver.h"
#include "sensors.h"
#include "velocity_controller.h"

#define SIM_DT_US 10000U
#define SIM_DT_S 0.01f
#define SIM_MAX_STEPS 5000U
#define SIM_GRAVITY_M_S2 9.80665f
#define SIM_METERS_PER_DEG_LAT 111132.0
#define SIM_MISSION_WAYPOINT_COUNT 5U
#define SIM_MISSION_START_US SIM_DT_US

typedef struct {
    vp_vec3f_t position_ned_m;
    vp_vec3f_t velocity_ned_m_s;
    vp_vec3f_t angular_rate_frd_rad_s;
    vp_vec3f_t acceleration_ned_m_s2;
    vp_quatf_t attitude_body_to_ned;
    vp_imu_sample_t imu;
    vp_gnss_sample_t gnss;
    vp_barometer_sample_t barometer;
    vp_receiver_sample_t receiver;
    vp_battery_sample_t battery;
    vp_actuator_command_t actuator;
    uint32_t actuator_writes;
    uint32_t telemetry_records;
} simulation_t;

static vp_pid_config_t pid_config(float kp, float minimum, float maximum)
{
    vp_pid_config_t config = {0};
    config.kp = kp;
    config.derivative_time_constant_s = 0.02f;
    config.anti_windup_gain = 1.0f;
    config.minimum_dt_s = 0.001f;
    config.maximum_dt_s = 0.02f;
    config.output_minimum = minimum;
    config.output_maximum = maximum;
    config.integrator_minimum = minimum;
    config.integrator_maximum = maximum;
    return config;
}

static vp_quatf_t attitude_from_roll_pitch(float roll, float pitch)
{
    const float cr = cosf(roll * 0.5f);
    const float sr = sinf(roll * 0.5f);
    const float cp = cosf(pitch * 0.5f);
    const float sp = sinf(pitch * 0.5f);
    vp_quatf_t q = {cr * cp, sr * cp, cr * sp, -sr * sp};
    return q;
}

static vp_result_t initialize_estimator(vp_ekf_t *estimator)
{
    vp_ekf_config_t config = {0};
    vp_ekf_nominal_state_t initial_state = {0};
    float covariance[VP_EKF_ERROR_STATE_SIZE];
    uint32_t index;

    config.gravity_m_s2 = SIM_GRAVITY_M_S2;
    config.maximum_imu_dt_us = SIM_DT_US * 2U;
    config.gyro_noise_variance = 0.001f;
    config.accel_noise_variance = 0.01f;
    config.gyro_bias_walk_variance = 0.00001f;
    config.accel_bias_walk_variance = 0.0001f;
    config.minimum_quaternion_norm = 0.001f;
    config.maximum_covariance_asymmetry = 0.01f;
    config.maximum_imu_angular_rate_rad_s = 1000.0f;
    config.maximum_imu_specific_force_m_s2 = 1000.0f;
    config.maximum_gnss_position_innovation_squared = 25.0f;
    config.maximum_gnss_velocity_innovation_squared = 25.0f;
    config.maximum_baro_altitude_innovation_squared = 25.0f;
    config.maximum_stationary_velocity_innovation_squared = 25.0f;
    config.maximum_compass_yaw_innovation_squared = 25.0f;
    config.maximum_position_norm_m = 1000.0f;
    config.maximum_velocity_norm_m_s = 100.0f;
    config.maximum_gyro_bias_norm_rad_s = 10.0f;
    config.maximum_accel_bias_norm_m_s2 = 20.0f;
    for (index = 0U; index < VP_EKF_ERROR_STATE_SIZE; ++index) {
        config.maximum_covariance_diagonal[index] = 1000.0f;
        covariance[index] = 1.0f;
    }
    initial_state.attitude_body_to_ned.w = 1.0f;
    return vp_ekf_initialize(&config, &initial_state, covariance, 0U,
                             estimator);
}

static vp_result_t initialize_controllers(
    vp_position_controller_t *position,
    vp_velocity_controller_t *velocity,
    vp_attitude_controller_t *attitude,
    vp_rate_controller_t *rate,
    vp_motor_mixer_t *mixer)
{
    vp_position_controller_config_t position_config = {0};
    vp_velocity_controller_config_t velocity_config = {0};
    vp_attitude_controller_config_t attitude_config = {0};
    vp_rate_controller_config_t rate_config = {0};
    vp_motor_mixer_config_t mixer_config = {0};
    const vp_vec3f_t contributions[VP_MOTOR_COUNT] = {
        {1.0f, 1.0f, 1.0f}, {-1.0f, 1.0f, -1.0f},
        {-1.0f, -1.0f, 1.0f}, {1.0f, -1.0f, -1.0f},
    };
    unsigned int axis;
    unsigned int motor;
    vp_result_t result;

    position_config.maximum_velocity_m_s = 2.0f;
    position_config.maximum_acceleration_m_s2 = 2.0f;
    velocity_config.maximum_velocity_m_s = 2.0f;
    velocity_config.maximum_acceleration_m_s2 = 1.5f;
    for (axis = 0U; axis < VP_POSITION_AXIS_COUNT; ++axis) {
        position_config.axis[axis] = pid_config(0.8f, -2.0f, 2.0f);
    }
    for (axis = 0U; axis < VP_VELOCITY_AXIS_COUNT; ++axis) {
        velocity_config.axis[axis] = pid_config(2.0f, -1.5f, 1.5f);
    }
    attitude_config.rate_gain_per_rad = (vp_vec3f_t){4.0f, 4.0f, 2.0f};
    attitude_config.maximum_rate_body_frd_rad_s = (vp_vec3f_t){1.0f, 1.0f, 1.0f};
    attitude_config.minimum_quaternion_norm = 0.1f;
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; ++axis) {
        rate_config.axis[axis] = pid_config(2.0f, -0.4f, 0.4f);
    }
    mixer_config.minimum_demand = 0.05f;
    mixer_config.maximum_demand = 0.95f;
    for (motor = 0U; motor < VP_MOTOR_COUNT; ++motor) {
        mixer_config.motor[motor].actuator_index = motor;
        mixer_config.motor[motor].rotation = (motor % 2U)
            ? VP_MOTOR_ROTATION_CCW : VP_MOTOR_ROTATION_CW;
        mixer_config.motor[motor].control_contribution = contributions[motor];
    }

    result = vp_position_controller_initialize(&position_config, position);
    if (result != VP_RESULT_OK) return result;
    result = vp_velocity_controller_initialize(&velocity_config, velocity);
    if (result != VP_RESULT_OK) return result;
    result = vp_attitude_controller_initialize(&attitude_config, attitude);
    if (result != VP_RESULT_OK) return result;
    result = vp_rate_controller_initialize(&rate_config, rate);
    if (result != VP_RESULT_OK) return result;
    result = vp_motor_mixer_initialize(&mixer_config, mixer);
    if (result != VP_RESULT_OK) return result;

    result = vp_position_controller_set_enabled(position, true);
    if (result != VP_RESULT_OK) return result;
    result = vp_velocity_controller_set_enabled(velocity, true);
    if (result != VP_RESULT_OK) return result;
    result = vp_attitude_controller_set_enabled(attitude, true);
    if (result != VP_RESULT_OK) return result;
    return vp_rate_controller_set_enabled(rate, true);
}

static vp_result_t mock_sensors(simulation_t *sim, uint64_t now_us)
{
    vp_vec3f_t specific_force_ned = sim->acceleration_ned_m_s2;
    vp_vec3f_t specific_force_body;
    specific_force_ned.z -= SIM_GRAVITY_M_S2;
    memset(&sim->imu, 0, sizeof(sim->imu));
    sim->imu.header.timestamp_valid = true;
    sim->imu.header.sample_time_us = now_us;
    sim->imu.valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    sim->imu.angular_rate_body_frd_rad_s = sim->angular_rate_frd_rad_s;
    /* Transform ideal plant specific force back into body FRD. */
    if (vp_quatf_rotate_vector(
        vp_quatf_conjugate(sim->attitude_body_to_ned), specific_force_ned,
        &specific_force_body) != VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    sim->imu.acceleration_body_frd_m_s2 = specific_force_body;

    memset(&sim->gnss, 0, sizeof(sim->gnss));
    sim->gnss.header.timestamp_valid = true;
    sim->gnss.header.sample_time_us = now_us;
    sim->gnss.valid_fields = VP_GNSS_HAS_POSITION | VP_GNSS_HAS_VELOCITY_NED |
                             VP_GNSS_HAS_ALTITUDE | VP_GNSS_HAS_FIX;
    sim->gnss.latitude_deg = sim->position_ned_m.x / SIM_METERS_PER_DEG_LAT;
    sim->gnss.longitude_deg = sim->position_ned_m.y / SIM_METERS_PER_DEG_LAT;
    sim->gnss.altitude_m = -sim->position_ned_m.z;
    sim->gnss.altitude_reference = VP_ALTITUDE_REFERENCE_HOME_RELATIVE;
    sim->gnss.velocity_ned_m_s = sim->velocity_ned_m_s;
    sim->gnss.fix = VP_GNSS_FIX_3D;
    sim->gnss.satellites_used = 12U;
    sim->gnss.horizontal_accuracy_m = 0.1f;
    sim->gnss.vertical_accuracy_m = 0.2f;

    memset(&sim->barometer, 0, sizeof(sim->barometer));
    sim->barometer.header.timestamp_valid = true;
    sim->barometer.header.sample_time_us = now_us;
    sim->barometer.valid_fields = VP_BAROMETER_HAS_PRESSURE |
                                  VP_BAROMETER_HAS_TEMPERATURE |
                                  VP_BAROMETER_HAS_ALTITUDE;
    sim->barometer.pressure_pa = 101325.0f;
    sim->barometer.temperature_c = 20.0f;
    sim->barometer.altitude_m = -sim->position_ned_m.z;
    sim->barometer.altitude_reference = VP_ALTITUDE_REFERENCE_HOME_RELATIVE;

    memset(&sim->receiver, 0, sizeof(sim->receiver));
    sim->receiver.timestamp_valid = true;
    sim->receiver.sample_time_us = now_us;
    sim->receiver.valid_fields = VP_RC_HAS_ROLL | VP_RC_HAS_PITCH |
                                 VP_RC_HAS_YAW | VP_RC_HAS_THROTTLE;
    sim->receiver.source_valid = true;
    sim->receiver.receiver_failsafe_valid = true;

    memset(&sim->battery, 0, sizeof(sim->battery));
    sim->battery.timestamp_valid = true;
    sim->battery.sample_time_us = now_us;
    sim->battery.valid_fields = VP_BATTERY_HAS_VOLTAGE | VP_BATTERY_HAS_STATE;
    sim->battery.voltage_v = 15.2f;
    sim->battery.state = VP_BATTERY_STATE_NORMAL;
    return VP_RESULT_OK;
}

static vp_result_t mock_actuator_write(simulation_t *sim,
                                       const vp_actuator_command_t *command)
{
    unsigned int i;
    if (command == NULL || !command->enabled) return VP_RESULT_INVALID_ARGUMENT;
    for (i = 0U; i < VP_MOTOR_COUNT; ++i) {
        if (!isfinite(command->motor_demand[i]) ||
            command->motor_demand[i] < 0.05f ||
            command->motor_demand[i] > 0.95f) {
            return VP_RESULT_DATA_INVALID;
        }
    }
    sim->actuator = *command;
    sim->actuator_writes++;
    return VP_RESULT_OK;
}

static vp_result_t integrate_attitude(simulation_t *sim, float dt_s)
{
    const vp_quatf_t omega = {
        0.0f,
        sim->angular_rate_frd_rad_s.x,
        sim->angular_rate_frd_rad_s.y,
        sim->angular_rate_frd_rad_s.z,
    };
    const vp_quatf_t derivative = vp_quatf_multiply(
        sim->attitude_body_to_ned, omega);
    vp_quatf_t next = {
        sim->attitude_body_to_ned.w + 0.5f * derivative.w * dt_s,
        sim->attitude_body_to_ned.x + 0.5f * derivative.x * dt_s,
        sim->attitude_body_to_ned.y + 0.5f * derivative.y * dt_s,
        sim->attitude_body_to_ned.z + 0.5f * derivative.z * dt_s,
    };
    return vp_quatf_normalize(next, 0.1f, &sim->attitude_body_to_ned);
}

static vp_result_t simulate_plant(simulation_t *sim,
                                  const vp_motor_mixer_output_t *mix,
                                  float dt_s,
                                  vp_vec3f_t *out_acceleration_ned)
{
    vp_vec3f_t body_thrust;
    vp_vec3f_t thrust_ned;
    float mean_demand = 0.0f;
    unsigned int i;
    for (i = 0U; i < VP_MOTOR_COUNT; ++i) {
        mean_demand += sim->actuator.motor_demand[i] / (float)VP_MOTOR_COUNT;
    }
    body_thrust = (vp_vec3f_t){0.0f, 0.0f,
                               -2.0f * SIM_GRAVITY_M_S2 * mean_demand};
    if (vp_quatf_rotate_vector(sim->attitude_body_to_ned, body_thrust,
                               &thrust_ned) != VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    *out_acceleration_ned = (vp_vec3f_t){thrust_ned.x, thrust_ned.y,
                                         thrust_ned.z + SIM_GRAVITY_M_S2};

    /* Fixed-gain rigid-body approximation; constants are simulation-only. */
    sim->angular_rate_frd_rad_s.x += mix->achieved_control_effort.x * 8.0f * dt_s;
    sim->angular_rate_frd_rad_s.y += mix->achieved_control_effort.y * 8.0f * dt_s;
    sim->angular_rate_frd_rad_s.z += mix->achieved_control_effort.z * 8.0f * dt_s;
    if (integrate_attitude(sim, dt_s) != VP_RESULT_OK) return VP_RESULT_DATA_INVALID;

    sim->velocity_ned_m_s = vp_vec3f_add(
        sim->velocity_ned_m_s, vp_vec3f_scale(*out_acceleration_ned, dt_s));
    sim->position_ned_m = vp_vec3f_add(
        sim->position_ned_m, vp_vec3f_scale(sim->velocity_ned_m_s, dt_s));
    sim->acceleration_ned_m_s2 = *out_acceleration_ned;
    return VP_RESULT_OK;
}

int main(void)
{
    simulation_t sim = {0};
    vp_navigation_t navigation;
    vp_mission_t mission;
    vp_ekf_t estimator;
    vp_ekf_output_t estimator_output;
    vp_position_controller_t position_controller;
    vp_velocity_controller_t velocity_controller;
    vp_attitude_controller_t attitude_controller;
    vp_rate_controller_t rate_controller;
    vp_motor_mixer_t mixer;
    vp_geodetic_position_t home = {
        0.0, 0.0, 0.0f, VP_ALTITUDE_REFERENCE_MSL};
    const vp_mission_waypoint_t waypoints[SIM_MISSION_WAYPOINT_COUNT] = {
        {{4.0 / SIM_METERS_PER_DEG_LAT, 0.0, 0.0f,
          VP_ALTITUDE_REFERENCE_HOME_RELATIVE}, 0.35f, 1.0f, 2.0f, 30000000U},
        {{8.0 / SIM_METERS_PER_DEG_LAT, 0.0, 0.0f,
          VP_ALTITUDE_REFERENCE_HOME_RELATIVE}, 0.35f, 1.0f, 2.0f, 30000000U},
        {{12.0 / SIM_METERS_PER_DEG_LAT, 0.0, 0.0f,
          VP_ALTITUDE_REFERENCE_HOME_RELATIVE}, 0.35f, 1.0f, 2.0f, 30000000U},
        {{16.0 / SIM_METERS_PER_DEG_LAT, 0.0, 0.0f,
          VP_ALTITUDE_REFERENCE_HOME_RELATIVE}, 0.35f, 1.0f, 2.0f, 30000000U},
        {{20.0 / SIM_METERS_PER_DEG_LAT, 0.0, 0.0f,
          VP_ALTITUDE_REFERENCE_HOME_RELATIVE}, 0.35f, 1.0f, 2.0f, 30000000U},
    };
    const vp_navigation_config_t navigation_config = {100.0};
    const vp_navigation_home_eligibility_t home_eligibility = {
        true, true, true, true};
    const vp_mission_config_t mission_config = {5U, 1000000U};
    const vp_mission_start_eligibility_t mission_eligibility = {
        true, true, true, true, true, true, true};
    vp_mission_update_result_t mission_result;
    vp_mission_waypoint_t active_waypoint;
    vp_vec3f_t target_ned;
    vp_vec3f_t measured_ned;
    vp_vec3f_t measured_gnss_ned;
    vp_vec3f_t measured_velocity_ned;
    vp_vec3f_t desired_attitude_acceleration;
    vp_vec3f_t actual_acceleration;
    vp_vec3f_t desired_rate;
    vp_position_controller_output_t position_output;
    vp_velocity_controller_output_t velocity_output;
    vp_attitude_controller_output_t attitude_output;
    vp_rate_controller_output_t rate_output;
    vp_motor_mixer_output_t mix_output;
    uint32_t step;
    uint16_t upload_sequence;
    uint16_t completed_waypoints = 0U;
    bool mission_complete = false;

    sim.attitude_body_to_ned = (vp_quatf_t){1.0f, 0.0f, 0.0f, 0.0f};
    if (vp_navigation_init(&navigation, &navigation_config) != VP_RESULT_OK ||
        vp_navigation_capture_home(&navigation, &home, &home_eligibility) !=
            VP_RESULT_OK ||
        initialize_estimator(&estimator) != VP_RESULT_OK ||
        vp_mission_initialize(&mission, &mission_config) != VP_RESULT_OK ||
        initialize_controllers(&position_controller, &velocity_controller,
                               &attitude_controller, &rate_controller,
                               &mixer) != VP_RESULT_OK) {
        fprintf(stderr, "simulation initialization failed\n");
        return 1;
    }
    if (vp_mission_upload_begin(&mission, 1U,
                                SIM_MISSION_WAYPOINT_COUNT, 0U) != VP_RESULT_OK) {
        fprintf(stderr, "mission upload initialization failed\n");
        return 1;
    }
    for (upload_sequence = 0U;
         upload_sequence < SIM_MISSION_WAYPOINT_COUNT; ++upload_sequence) {
        if (vp_mission_upload_item(&mission, 1U, upload_sequence,
                                   &waypoints[upload_sequence],
                                   (uint64_t)upload_sequence + 1U) !=
            VP_RESULT_OK) {
            fprintf(stderr, "mission waypoint upload failed at sequence %u\n",
                    (unsigned int)upload_sequence);
            return 1;
        }
    }
    if (vp_mission_upload_commit(&mission, 1U,
                                 SIM_MISSION_WAYPOINT_COUNT + 1U) !=
            VP_RESULT_OK ||
        vp_mission_start(&mission, &mission_eligibility,
                         SIM_MISSION_START_US) != VP_RESULT_OK) {
        fprintf(stderr, "mission commit/start failed\n");
        return 1;
    }

    for (step = 0U; step < SIM_MAX_STEPS; ++step) {
        const uint64_t now_us = (uint64_t)SIM_MISSION_START_US +
                                (uint64_t)step * SIM_DT_US;
        float distance_m;
        float bearing_rad;
        float collective;
        unsigned int i;

        if (mission.state != VP_MISSION_STATE_ACTIVE ||
            vp_mission_readback(&mission, mission.current_sequence,
                                &active_waypoint) != VP_RESULT_OK ||
            vp_navigation_geodetic_to_ned(&navigation,
                                          &active_waypoint.position,
                                          &target_ned) != VP_RESULT_OK) {
            fprintf(stderr, "active mission target unavailable at step %u\n",
                    step);
            return 1;
        }

        if (mock_sensors(&sim, now_us) != VP_RESULT_OK) {
            fprintf(stderr, "mock sensor generation failed at step %u\n", step);
            return 1;
        }
        if (vp_navigation_geodetic_to_ned(
                &navigation,
                &(vp_geodetic_position_t){sim.gnss.latitude_deg,
                                          sim.gnss.longitude_deg,
                                          sim.gnss.altitude_m,
                                          sim.gnss.altitude_reference},
                &measured_gnss_ned) != VP_RESULT_OK ||
            vp_ekf_predict_imu(&estimator, &sim.imu) != VP_RESULT_OK ||
            vp_ekf_update_position_ned(
                &estimator, now_us, measured_gnss_ned,
                (vp_vec3f_t){0.01f, 0.01f, 0.04f}) != VP_RESULT_OK ||
            vp_ekf_update_velocity_ned(
                &estimator, now_us, sim.gnss.velocity_ned_m_s,
                (vp_vec3f_t){0.04f, 0.04f, 0.09f}) != VP_RESULT_OK ||
            vp_ekf_update_down_position_ned(
                &estimator, now_us, -sim.barometer.altitude_m, 0.04f) !=
                VP_RESULT_OK ||
            vp_ekf_get_output(&estimator, &estimator_output) != VP_RESULT_OK ||
            estimator_output.health != VP_EKF_HEALTH_HEALTHY) {
            fprintf(stderr, "estimator update failed at step %u\n", step);
            return 1;
        }
        measured_ned = estimator_output.nominal.position_ned_m;
        measured_velocity_ned =
            estimator_output.nominal.velocity_ned_m_s;
        if (!isfinite(measured_ned.x) || !isfinite(measured_ned.y) ||
            !isfinite(measured_ned.z) ||
            !isfinite(measured_velocity_ned.x) ||
            !isfinite(measured_velocity_ned.y) ||
            !isfinite(measured_velocity_ned.z) ||
            vp_navigation_horizontal_range_bearing(
                &(vp_vec3f_t){target_ned.x - measured_ned.x,
                              target_ned.y - measured_ned.y, 0.0f},
                &distance_m, &bearing_rad) != VP_RESULT_OK) {
            fprintf(stderr, "mock navigation state rejected at step %u\n", step);
            return 1;
        }
        (void)bearing_rad;

        if (mission.state == VP_MISSION_STATE_ACTIVE) {
            const vp_mission_update_input_t input = {
                .auto_mission_mode_active = true,
                .navigation_valid = true,
                .horizontal_distance_to_waypoint_m = distance_m,
                .vertical_distance_to_waypoint_m = fabsf(target_ned.z -
                                                         measured_ned.z),
                .speed_m_s = sqrtf(
                    measured_velocity_ned.x * measured_velocity_ned.x +
                    measured_velocity_ned.y * measured_velocity_ned.y +
                    measured_velocity_ned.z * measured_velocity_ned.z),
                .required_conditions_met = true,
                .rtl_guidance_ready = true,
                .land_guidance_ready = true,
                .now_us = now_us};
            if (vp_mission_update(&mission, &input, &mission_result) !=
                VP_RESULT_OK) {
                fprintf(stderr, "mission update failed at step %u\n", step);
                return 1;
            }
            mission_complete = mission_result.event ==
                              VP_MISSION_EVENT_MISSION_COMPLETE;
            completed_waypoints = mission_result.completed_count;
        }

        if (vp_position_controller_step(&position_controller, target_ned,
                                        measured_ned, SIM_DT_S,
                                        &position_output) != VP_RESULT_OK ||
            vp_velocity_controller_step(&velocity_controller,
                                        position_output.velocity_setpoint_ned_m_s,
                                        measured_velocity_ned, SIM_DT_S,
                                        &velocity_output) != VP_RESULT_OK) {
            fprintf(stderr, "control update failed at step %u\n", step);
            return 1;
        }

        desired_attitude_acceleration = velocity_output.acceleration_setpoint_ned_m_s2;
        {
            const vp_quatf_t desired = attitude_from_roll_pitch(
                0.0f,
                -atan2f(desired_attitude_acceleration.x,
                        SIM_GRAVITY_M_S2 - desired_attitude_acceleration.z));
            if (vp_attitude_controller_step(&attitude_controller, desired,
                                            sim.attitude_body_to_ned,
                                            &attitude_output) != VP_RESULT_OK) {
                fprintf(stderr, "attitude update failed at step %u\n", step);
                return 1;
            }
        }
        desired_rate = attitude_output.desired_rate_body_frd_rad_s;
        if (vp_rate_controller_step(&rate_controller, desired_rate,
                                    sim.angular_rate_frd_rad_s, SIM_DT_S,
                                    &rate_output) != VP_RESULT_OK) {
            fprintf(stderr, "rate update failed at step %u\n", step);
            return 1;
        }
        collective = 0.5f * sqrtf(
            (SIM_GRAVITY_M_S2 - desired_attitude_acceleration.z) *
                (SIM_GRAVITY_M_S2 - desired_attitude_acceleration.z) +
            desired_attitude_acceleration.x * desired_attitude_acceleration.x +
            desired_attitude_acceleration.y * desired_attitude_acceleration.y) /
            SIM_GRAVITY_M_S2;
        if (vp_motor_mixer_step(&mixer, collective,
                                rate_output.control_effort, true,
                                &mix_output) != VP_RESULT_OK ||
            mock_actuator_write(&sim, &mix_output.actuator_command) !=
                VP_RESULT_OK) {
            fprintf(stderr, "mock actuator rejected command at step %u\n", step);
            return 1;
        }
        if (vp_rate_controller_apply_tracking_feedback(
                &rate_controller, mix_output.achieved_control_effort,
                SIM_DT_S) != VP_RESULT_OK ||
            simulate_plant(&sim, &mix_output, SIM_DT_S,
                           &actual_acceleration) != VP_RESULT_OK ||
            vp_velocity_controller_apply_tracking_feedback(
                &velocity_controller, actual_acceleration, SIM_DT_S) !=
                VP_RESULT_OK) {
            fprintf(stderr, "plant or tracking update failed at step %u\n", step);
            return 1;
        }
        sim.telemetry_records++;

        if (mission_complete) break;
    }

    if (!mission_complete || mission.state != VP_MISSION_STATE_COMPLETE ||
        completed_waypoints != SIM_MISSION_WAYPOINT_COUNT ||
        estimator_output.health != VP_EKF_HEALTH_HEALTHY ||
        estimator_output.rejected_imu_samples != 0U ||
        estimator_output.rejected_gnss_position_updates != 0U ||
        estimator_output.rejected_gnss_velocity_updates != 0U ||
        estimator_output.rejected_baro_altitude_updates != 0U ||
        fabsf(estimator_output.nominal.position_ned_m.x -
              sim.position_ned_m.x) > 0.5f ||
        fabsf(estimator_output.nominal.position_ned_m.y -
              sim.position_ned_m.y) > 0.5f ||
        fabsf(estimator_output.nominal.position_ned_m.z -
              sim.position_ned_m.z) > 0.5f ||
        fabsf(estimator_output.nominal.velocity_ned_m_s.x -
              sim.velocity_ned_m_s.x) > 1.0f ||
        sim.actuator_writes == 0U || sim.telemetry_records == 0U) {
        fprintf(stderr, "scenario did not complete deterministically\n");
        return 1;
    }
    printf("PASS: completed %u simulated mission waypoints\n",
           (unsigned int)completed_waypoints);
    for (step = 0U; step < VP_MOTOR_COUNT; ++step) {
        if (!isfinite(sim.actuator.motor_demand[step])) return 1;
    }
    printf("deterministic mission complete: north=%.3f m, speed=%.3f m/s, "
           "actuator writes=%lu, telemetry samples=%lu\n",
           (double)sim.position_ned_m.x,
           (double)sim.velocity_ned_m_s.x,
           (unsigned long)sim.actuator_writes,
           (unsigned long)sim.telemetry_records);
    return 0;
}
