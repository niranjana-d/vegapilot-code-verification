cmake_minimum_required(VERSION 3.16)
project(vegapilot_host_unit_tests C)

enable_testing()

set(VP_MAVLINK_COMMON_INCLUDE_DIR "" CACHE PATH
    "Root of official generated MAVLink headers containing common/mavlink.h")

add_executable(test_ms5611
    test_ms5611.c
    ../../firmware/drivers/barometer/ms5611.c
)
target_include_directories(test_ms5611 PRIVATE
    ../../firmware/drivers/barometer
    ../../firmware/common
)
set_target_properties(test_ms5611 PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
add_test(NAME ms5611 COMMAND test_ms5611)

add_executable(test_icm42688p
    test_icm42688p.c
    ../../firmware/drivers/imu/icm42688p.c
)
target_include_directories(test_icm42688p PRIVATE
    ../../firmware/drivers/imu
    ../../firmware/common
)
set_target_properties(test_icm42688p PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
if(NOT MSVC)
    target_link_libraries(test_icm42688p m)
endif()
add_test(NAME icm42688p COMMAND test_icm42688p)

add_executable(test_sensor_health
    test_sensor_health.c
    ../../firmware/health/sensor_health.c
)
target_include_directories(test_sensor_health PRIVATE
    ../../firmware/health
    ../../firmware/calibration
    ../../firmware/interfaces
    ../../firmware/common
)
set_target_properties(test_sensor_health PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
add_test(NAME sensor_health COMMAND test_sensor_health)

add_executable(test_gnss_health_binding
    test_gnss_health_binding.c
    ../../firmware/system/gnss_health_binding.c
)
target_include_directories(test_gnss_health_binding PRIVATE
    ../../firmware/system
    ../../firmware/health
    ../../firmware/interfaces
    ../../firmware/failsafe
    ../../firmware/flight_modes
    ../../firmware/common
)
set_target_properties(test_gnss_health_binding PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
add_test(NAME gnss_health_binding COMMAND test_gnss_health_binding)

add_executable(test_motion_sensor_health_binding
    test_motion_sensor_health_binding.c
    ../../firmware/system/motion_sensor_health_binding.c
)
target_include_directories(test_motion_sensor_health_binding PRIVATE
    ../../firmware/system
    ../../firmware/health
    ../../firmware/interfaces
    ../../firmware/failsafe
    ../../firmware/flight_modes
    ../../firmware/common
)
set_target_properties(test_motion_sensor_health_binding PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
add_test(NAME motion_sensor_health_binding COMMAND test_motion_sensor_health_binding)

add_executable(test_estimator_health_binding
    test_estimator_health_binding.c
    ../../firmware/system/estimator_health_binding.c
    ../../firmware/math/math_utils.c
)
target_include_directories(test_estimator_health_binding PRIVATE
    ../../firmware/system
    ../../firmware/estimation/state_estimator
    ../../firmware/failsafe
    ../../firmware/flight_modes
    ../../firmware/math
    ../../firmware/common
)
set_target_properties(test_estimator_health_binding PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
if(NOT MSVC)
    target_link_libraries(test_estimator_health_binding m)
endif()
add_test(NAME estimator_health_binding COMMAND test_estimator_health_binding)

add_executable(test_math_utils
    test_math_utils.c
    ../../firmware/math/math_utils.c
)
target_include_directories(test_math_utils PRIVATE
    ../../firmware/math
    ../../firmware/common
)
set_target_properties(test_math_utils PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
if(NOT MSVC)
    target_link_libraries(test_math_utils m)
endif()
add_test(NAME math_utils COMMAND test_math_utils)

add_executable(test_ekf
    test_ekf.c
    ../../firmware/estimation/state_estimator/ekf.c
    ../../firmware/math/math_utils.c
)
target_include_directories(test_ekf PRIVATE
    ../../firmware/estimation/state_estimator
    ../../firmware/math
    ../../firmware/interfaces
    ../../firmware/common
)
set_target_properties(test_ekf PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
if(NOT MSVC)
    target_link_libraries(test_ekf m)
endif()
add_test(NAME ekf COMMAND test_ekf)

add_executable(test_pid
    test_pid.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
target_include_directories(test_pid PRIVATE
    ../../firmware/control/pid
    ../../firmware/math
    ../../firmware/common
)
set_target_properties(test_pid PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
if(NOT MSVC)
    target_link_libraries(test_pid m)
endif()
add_test(NAME pid COMMAND test_pid)

add_executable(test_rate_controller
    test_rate_controller.c
    ../../firmware/control/rate_controller/rate_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
target_include_directories(test_rate_controller PRIVATE
    ../../firmware/control/rate_controller
    ../../firmware/control/pid
    ../../firmware/math
    ../../firmware/common
)
set_target_properties(test_rate_controller PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
if(NOT MSVC)
    target_link_libraries(test_rate_controller m)
endif()
add_test(NAME rate_controller COMMAND test_rate_controller)

add_executable(test_attitude_controller
    test_attitude_controller.c
    ../../firmware/control/attitude_controller/attitude_controller.c
    ../../firmware/math/math_utils.c
)
target_include_directories(test_attitude_controller PRIVATE
    ../../firmware/control/attitude_controller
    ../../firmware/math
    ../../firmware/common
)
set_target_properties(test_attitude_controller PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
if(NOT MSVC)
    target_link_libraries(test_attitude_controller m)
endif()
add_test(NAME attitude_controller COMMAND test_attitude_controller)

add_executable(test_velocity_controller
    test_velocity_controller.c
    ../../firmware/control/velocity_controller/velocity_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
target_include_directories(test_velocity_controller PRIVATE
    ../../firmware/control/velocity_controller
    ../../firmware/control/pid
    ../../firmware/math
    ../../firmware/common
)
set_target_properties(test_velocity_controller PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
if(NOT MSVC)
    target_link_libraries(test_velocity_controller m)
endif()
add_test(NAME velocity_controller COMMAND test_velocity_controller)

# Phase 24 coverage for the remaining major portable policy/integration modules.
set(VP_HOST_INCLUDE_DIRS
    ../../firmware/common
    ../../firmware/interfaces
    ../../firmware/drivers/receiver
    ../../firmware/drivers/gnss
    ../../firmware/health
    ../../firmware/math
    ../../firmware/control/pid
    ../../firmware/control/altitude_controller
    ../../firmware/control/altitude_hold
    ../../firmware/control/altitude_setpoint
    ../../firmware/system
    ../../firmware/control/position_controller
    ../../firmware/control/manual_control
    ../../firmware/control/motor_mixer
    ../../firmware/flight_modes
    ../../firmware/failsafe
    ../../firmware/navigation
    ../../firmware/estimation/state_estimator
    ../../firmware/mission
    ../../firmware/communication/mavlink
    ../../firmware/parameters
    ../../firmware/logging
    ../../firmware/scheduler
    ../../firmware/calibration
)

function(vp_add_host_test target)
    add_executable(${target} ${ARGN})
    target_include_directories(${target} PRIVATE ${VP_HOST_INCLUDE_DIRS})
    set_target_properties(${target} PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED YES)
    if(NOT MSVC)
        target_link_libraries(${target} m)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

vp_add_host_test(test_esp32_nvs_store
    test_esp32_nvs_store.c
    ../../firmware/platform/esp32/vp_nvs_store.c
)
target_include_directories(test_esp32_nvs_store BEFORE PRIVATE
    stubs
    ../../firmware/platform/esp32
)

vp_add_host_test(test_position_controller
    test_position_controller.c
    ../../firmware/control/position_controller/position_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_altitude_controller
    test_altitude_controller.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_altitude_hold
    test_altitude_hold.c
    ../../firmware/control/altitude_hold/altitude_hold.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_altitude_mode_runtime
    test_altitude_mode_runtime.c
    ../../firmware/system/altitude_mode_runtime.c
    ../../firmware/control/altitude_hold/altitude_hold.c
    ../../firmware/control/altitude_setpoint/altitude_setpoint.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/flight_modes/flight_modes.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_mission_recommendation_binding
    test_mission_recommendation_binding.c
    ../../firmware/system/mission_recommendation_binding.c
    ../../firmware/system/altitude_mode_runtime.c
    ../../firmware/control/altitude_hold/altitude_hold.c
    ../../firmware/control/altitude_setpoint/altitude_setpoint.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/flight_modes/flight_modes.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_mission_recommendation_runtime
    test_mission_recommendation_runtime.c
    ../../firmware/system/mission_recommendation_runtime.c
    ../../firmware/system/mission_recommendation_binding.c
    ../../firmware/system/altitude_mode_runtime.c
    ../../firmware/control/altitude_hold/altitude_hold.c
    ../../firmware/control/altitude_setpoint/altitude_setpoint.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/flight_modes/flight_modes.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_motor_mixer
    test_motor_mixer.c
    ../../firmware/control/motor_mixer/motor_mixer.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_flight_modes
    test_flight_modes.c
    ../../firmware/flight_modes/flight_modes.c
)
vp_add_host_test(test_failsafe
    test_failsafe.c
    ../../firmware/failsafe/failsafe.c
)
vp_add_host_test(test_navigation
    test_navigation.c
    ../../firmware/navigation/navigation.c
)
vp_add_host_test(test_rtl_guidance
    test_rtl_guidance.c
    ../../firmware/system/rtl_landing_runtime_binding.c
    ../../firmware/system/landing_runtime_binding.c
    ../../firmware/system/landing_confirmation_binding.c
    ../../firmware/navigation/rtl_guidance.c
    ../../firmware/navigation/landing_guidance.c
    ../../firmware/navigation/landing_controller_binding.c
    ../../firmware/navigation/navigation.c
    ../../firmware/control/position_controller/position_controller.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_landing_guidance
    test_landing_guidance.c
    ../../firmware/navigation/landing_guidance.c
    ../../firmware/navigation/landing_controller_binding.c
    ../../firmware/navigation/navigation.c
    ../../firmware/control/position_controller/position_controller.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_landing_runtime_binding
    test_landing_runtime_binding.c
    ../../firmware/system/landing_runtime_binding.c
    ../../firmware/system/landing_confirmation_binding.c
    ../../firmware/navigation/landing_controller_binding.c
    ../../firmware/navigation/landing_guidance.c
    ../../firmware/navigation/navigation.c
    ../../firmware/control/position_controller/position_controller.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_mission
    test_mission.c
    ../../firmware/mission/mission.c
    ../../firmware/navigation/navigation.c
)
vp_add_host_test(test_mission_store
    test_mission_store.c
    ../../firmware/mission/mission_store.c
    ../../firmware/mission/mission.c
    ../../firmware/navigation/navigation.c
)
vp_add_host_test(test_mavlink_mission_upload
    test_mavlink_mission_upload.c
    ../../firmware/system/mission_progress_outbox.c
    ../../firmware/mission/mavlink_mission_upload.c
    ../../firmware/mission/mission_store.c
    ../../firmware/mission/mission.c
    ../../firmware/communication/mavlink/mavlink.c
    ../../firmware/communication/mavlink/mavlink_signing.c
    ../../firmware/communication/mavlink/mavlink_identity.c
    ../../firmware/communication/mavlink/mavlink_tx_queue.c
    ../../firmware/navigation/navigation.c
)
vp_add_host_test(test_mission_guidance
    test_mission_guidance.c
    ../../firmware/mission/mission_guidance.c
    ../../firmware/mission/mission.c
    ../../firmware/navigation/navigation.c
    ../../firmware/control/position_controller/position_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_mission_control_binding
    test_mission_control_binding.c
    ../../firmware/system/mission_control_binding.c
    ../../firmware/mission/mission_guidance.c
    ../../firmware/mission/mission.c
    ../../firmware/navigation/navigation.c
    ../../firmware/control/position_controller/position_controller.c
    ../../firmware/control/velocity_controller/velocity_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_stabilized_control_binding
    test_stabilized_control_binding.c
    ../../firmware/system/stabilized_control_binding.c
    ../../firmware/control/attitude_controller/attitude_controller.c
    ../../firmware/control/rate_controller/rate_controller.c
    ../../firmware/control/manual_control/manual_control.c
    ../../firmware/control/motor_mixer/motor_mixer.c
    ../../firmware/control/pid/pid.c
    ../../firmware/flight_modes/flight_modes.c
    ../../firmware/health/receiver_health.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_position_hold_binding
    test_position_hold_binding.c
    ../../firmware/system/position_hold_binding.c
    ../../firmware/control/position_controller/position_controller.c
    ../../firmware/control/velocity_controller/velocity_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_mavlink
    test_mavlink.c
    ../../firmware/communication/mavlink/mavlink.c
    ../../firmware/communication/mavlink/mavlink_signing.c
    ../../firmware/communication/mavlink/mavlink_identity.c
    ../../firmware/communication/mavlink/mavlink_tx_queue.c
    ../../firmware/communication/mavlink/mavlink_telemetry_scheduler.c
    ../../firmware/communication/mavlink/mavlink_transport.c
    ../../firmware/communication/mavlink/mavlink_mock_transport.c
    ../../firmware/communication/mavlink/mavlink_runtime.c
    ../../firmware/communication/mavlink/mavlink_telemetry_publisher.c
)
vp_add_host_test(test_mavlink_signing
    test_mavlink_signing.c
    ../../firmware/communication/mavlink/mavlink.c
    ../../firmware/communication/mavlink/mavlink_signing.c
    ../../firmware/communication/mavlink/mavlink_identity.c
)
vp_add_host_test(test_mavlink_signing_store
    test_mavlink_signing_store.c
    ../../firmware/communication/mavlink/mavlink_signing.c
    ../../firmware/communication/mavlink/mavlink_signing_store.c
)
vp_add_host_test(test_mavlink_signing_setup
    test_mavlink_signing_setup.c
    ../../firmware/communication/mavlink/mavlink_signing.c
    ../../firmware/communication/mavlink/mavlink_signing_store.c
    ../../firmware/communication/mavlink/mavlink_signing_setup.c
)
if(VP_MAVLINK_COMMON_INCLUDE_DIR AND
   EXISTS "${VP_MAVLINK_COMMON_INCLUDE_DIR}/common/mavlink.h")
    vp_add_host_test(test_mavlink_common_adapter
        test_mavlink_common_adapter.c
        ../../firmware/communication/mavlink/mavlink_common_adapter.c
        ../../firmware/communication/mavlink/mavlink.c
        ../../firmware/communication/mavlink/mavlink_signing.c
        ../../firmware/communication/mavlink/mavlink_identity.c
    )
    target_include_directories(test_mavlink_common_adapter PRIVATE
        "${VP_MAVLINK_COMMON_INCLUDE_DIR}")
endif()
vp_add_host_test(test_parameters
    test_parameters.c
    ../../firmware/parameters/parameters.c
)
vp_add_host_test(test_parameter_readiness_binding
    test_parameter_readiness_binding.c
    ../../firmware/system/parameter_readiness_binding.c
    ../../firmware/parameters/parameters.c
    ../../firmware/flight_modes/flight_modes.c
)
vp_add_host_test(test_logging
    test_logging.c
    ../../firmware/logging/logging.c
)
vp_add_host_test(test_scheduler
    test_scheduler.c
    ../../firmware/scheduler/scheduler.c
)
vp_add_host_test(test_startup
    test_startup.c
    ../../firmware/system/startup.c
)
vp_add_host_test(test_receiver_health
    test_receiver_health.c
    ../../firmware/health/receiver_health.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_battery_health
    test_battery_health.c
    ../../firmware/health/battery_health.c
    ../../firmware/system/battery_health_binding.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_receiver_health_binding
    test_receiver_health_binding.c
    ../../firmware/system/receiver_health_binding.c
    ../../firmware/flight_modes/flight_modes.c
    ../../firmware/failsafe/failsafe.c
)
vp_add_host_test(test_failsafe_action_binding
    test_failsafe_action_binding.c
    ../../firmware/system/failsafe_action_binding.c
    ../../firmware/system/altitude_mode_runtime.c
    ../../firmware/control/altitude_hold/altitude_hold.c
    ../../firmware/control/altitude_setpoint/altitude_setpoint.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/flight_modes/flight_modes.c
    ../../firmware/failsafe/failsafe.c
    ../../firmware/mission/mission.c
    ../../firmware/navigation/navigation.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_safety_cycle
    test_safety_cycle.c
    ../../firmware/system/safety_cycle.c
    ../../firmware/system/flight_control_safety_runtime_binding.c
    ../../firmware/system/flight_control_runtime_binding.c
    ../../firmware/system/flight_control_dispatch_binding.c
    ../../firmware/system/flight_control_cycle_binding.c
    ../../firmware/system/autonomous_setpoint_binding.c
    ../../firmware/system/stabilized_control_binding.c
    ../../firmware/system/autonomous_control_binding.c
    ../../firmware/system/acceleration_to_attitude_binding.c
    ../../firmware/system/mavlink_health_binding.c
    ../../firmware/system/gnss_health_binding.c
    ../../firmware/system/motion_sensor_health_binding.c
    ../../firmware/system/estimator_health_binding.c
    ../../firmware/system/landing_confirmation_binding.c
    ../../firmware/system/landing_runtime_binding.c
    ../../firmware/system/rtl_landing_runtime_binding.c
    ../../firmware/navigation/landing_controller_binding.c
    ../../firmware/navigation/landing_guidance.c
    ../../firmware/navigation/rtl_guidance.c
    ../../firmware/system/actuator_output.c
    ../../firmware/control/manual_control/manual_control.c
    ../../firmware/control/velocity_controller/velocity_controller.c
    ../../firmware/control/attitude_controller/attitude_controller.c
    ../../firmware/control/rate_controller/rate_controller.c
    ../../firmware/control/motor_mixer/motor_mixer.c
    ../../firmware/health/battery_health.c
    ../../firmware/system/battery_health_binding.c
    ../../firmware/mission/mission.c
    ../../firmware/navigation/navigation.c
    ../../firmware/control/position_controller/position_controller.c
    ../../firmware/system/receiver_health_binding.c
    ../../firmware/system/failsafe_action_binding.c
    ../../firmware/system/altitude_mode_runtime.c
    ../../firmware/control/altitude_hold/altitude_hold.c
    ../../firmware/control/altitude_setpoint/altitude_setpoint.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/flight_modes/flight_modes.c
    ../../firmware/failsafe/failsafe.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_actuator_output
    test_actuator_output.c
    ../../firmware/system/actuator_output.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_gnss_ekf_binding
    test_gnss_ekf_binding.c
    ../../firmware/system/gnss_ekf_binding.c
    ../../firmware/navigation/navigation.c
    ../../firmware/estimation/state_estimator/ekf.c
    ../../firmware/estimation/state_estimator/ekf_history.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_barometer_ekf_binding
    test_barometer_ekf_binding.c
    ../../firmware/system/barometer_ekf_binding.c
    ../../firmware/navigation/navigation.c
    ../../firmware/estimation/state_estimator/ekf.c
    ../../firmware/estimation/state_estimator/ekf_history.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_ekf_delayed_compass
    test_ekf_delayed_compass.c
    ../../firmware/system/compass_yaw_ekf_binding.c
    ../../firmware/system/compass_heading.c
    ../../firmware/estimation/state_estimator/ekf.c
    ../../firmware/estimation/state_estimator/ekf_history.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_ekf_delayed_gnss_barometer
    test_ekf_delayed_gnss_barometer.c
    ../../firmware/system/gnss_ekf_binding.c
    ../../firmware/system/barometer_ekf_binding.c
    ../../firmware/navigation/navigation.c
    ../../firmware/estimation/state_estimator/ekf.c
    ../../firmware/estimation/state_estimator/ekf_history.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_ekf_history_replay_edges
    test_ekf_history_replay_edges.c
    ../../firmware/estimation/state_estimator/ekf.c
    ../../firmware/estimation/state_estimator/ekf_history.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_ekf_delayed_zero_velocity
    test_ekf_delayed_zero_velocity.c
    ../../firmware/system/zero_velocity_ekf_binding.c
    ../../firmware/estimation/state_estimator/ekf.c
    ../../firmware/estimation/state_estimator/ekf_history.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_ekf_stationary_initializer
    test_ekf_stationary_initializer.c
    ../../firmware/estimation/state_estimator/ekf_stationary_initializer.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_flight_stability
    test_flight_stability.c
    ../../firmware/health/flight_stability.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_manual_control
    test_manual_control.c
    ../../firmware/control/manual_control/manual_control.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_mavlink_standard_telemetry
    test_mavlink_standard_telemetry.c
    ../../firmware/communication/mavlink/mavlink_standard_telemetry.c
)
vp_add_host_test(test_mavlink_flight_status_binding
    test_mavlink_flight_status_binding.c
    ../../firmware/system/mavlink_flight_status_binding.c
)
vp_add_host_test(test_mavlink_failsafe_status
    test_mavlink_failsafe_status.c
    ../../firmware/communication/mavlink/mavlink_failsafe_status.c
    ../../firmware/communication/mavlink/mavlink.c
    ../../firmware/communication/mavlink/mavlink_signing.c
    ../../firmware/communication/mavlink/mavlink_identity.c
    ../../firmware/communication/mavlink/mavlink_tx_queue.c
)
vp_add_host_test(test_mavlink_failsafe_status_binding
    test_mavlink_failsafe_status_binding.c
    ../../firmware/system/mavlink_failsafe_status_binding.c
    ../../firmware/communication/mavlink/mavlink_failsafe_status.c
    ../../firmware/communication/mavlink/mavlink.c
    ../../firmware/communication/mavlink/mavlink_signing.c
    ../../firmware/communication/mavlink/mavlink_identity.c
    ../../firmware/communication/mavlink/mavlink_tx_queue.c
)
vp_add_host_test(test_failsafe_logging_binding
    test_failsafe_logging_binding.c
    ../../firmware/system/failsafe_logging_binding.c
    ../../firmware/logging/logging.c
)
vp_add_host_test(test_mavlink_command_protocol
    test_mavlink_command_protocol.c
    ../../firmware/communication/mavlink/mavlink_command_protocol.c
    ../../firmware/communication/mavlink/mavlink.c
    ../../firmware/communication/mavlink/mavlink_signing.c
    ../../firmware/communication/mavlink/mavlink_identity.c
    ../../firmware/communication/mavlink/mavlink_tx_queue.c
)
vp_add_host_test(test_sensor_calibration
    test_sensor_calibration.c
    ../../firmware/calibration/sensor_calibration.c
)
vp_add_host_test(test_receiver_calibration
    test_receiver_calibration.c
    ../../firmware/calibration/receiver_calibration.c
)
vp_add_host_test(test_sbus_calibration_binding
    test_sbus_calibration_binding.c
    ../../firmware/drivers/receiver/sbus_receiver.c
    ../../firmware/calibration/receiver_calibration.c
)
vp_add_host_test(test_calibration_store
    test_calibration_store.c
    ../../firmware/calibration/calibration_store.c
    ../../firmware/calibration/sensor_calibration.c
    ../../firmware/calibration/receiver_calibration.c
)
vp_add_host_test(test_imu_calibration_binding
    test_imu_calibration_binding.c
    ../../firmware/system/imu_calibration_binding.c
    ../../firmware/calibration/sensor_calibration.c
)
vp_add_host_test(test_compass_calibration_profile
    test_compass_calibration_profile.c
    ../../firmware/system/compass_heading.c
    ../../firmware/calibration/sensor_calibration.c
)
vp_add_host_test(test_mavlink_parameter_protocol
    test_mavlink_parameter_protocol.c
    ../../firmware/communication/mavlink/mavlink_parameter_protocol.c
    ../../firmware/parameters/parameters.c
    ../../firmware/communication/mavlink/mavlink.c
    ../../firmware/communication/mavlink/mavlink_signing.c
    ../../firmware/communication/mavlink/mavlink_identity.c
    ../../firmware/communication/mavlink/mavlink_tx_queue.c
)
vp_add_host_test(test_log_record_codec
    test_log_record_codec.c
    ../../firmware/logging/log_record_codec.c
    ../../firmware/logging/logging.c
)
vp_add_host_test(test_sbus_receiver
    test_sbus_receiver.c
    ../../firmware/drivers/receiver/sbus_receiver.c
)
vp_add_host_test(test_ubx_nav_pvt
    test_ubx_nav_pvt.c
    ../../firmware/drivers/gnss/ubx_nav_pvt.c
    ../../firmware/system/ubx_nav_pvt_health_binding.c
    ../../firmware/health/sensor_health.c
)
vp_add_host_test(test_gnss_telemetry_binding
    test_gnss_telemetry_binding.c
    ../../firmware/system/gnss_telemetry_binding.c
)
vp_add_host_test(test_mavlink_telemetry_freshness
    test_mavlink_telemetry_freshness.c
    ../../firmware/system/mavlink_telemetry_freshness.c
)
vp_add_host_test(test_ekf_attitude_telemetry_binding
    test_ekf_attitude_telemetry_binding.c
    ../../firmware/system/ekf_attitude_telemetry_binding.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_battery_telemetry_binding
    test_battery_telemetry_binding.c
    ../../firmware/system/battery_telemetry_binding.c
)
vp_add_host_test(test_ekf_position_telemetry_binding
    test_ekf_position_telemetry_binding.c
    ../../firmware/system/ekf_position_telemetry_binding.c
    ../../firmware/navigation/navigation.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_mission_progress_runtime_binding
    test_mission_progress_runtime_binding.c
    ../../firmware/system/mission_progress_runtime_binding.c
    ../../firmware/system/mission_progress_outbox.c
    ../../firmware/system/mission_control_binding.c
    ../../firmware/mission/mission_guidance.c
    ../../firmware/mission/mission.c
    ../../firmware/mission/mavlink_mission_upload.c
    ../../firmware/navigation/navigation.c
    ../../firmware/control/position_controller/position_controller.c
    ../../firmware/control/velocity_controller/velocity_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
    ../../firmware/communication/mavlink/mavlink.c
    ../../firmware/communication/mavlink/mavlink_signing.c
    ../../firmware/communication/mavlink/mavlink_identity.c
    ../../firmware/communication/mavlink/mavlink_tx_queue.c
)
vp_add_host_test(test_mavlink_flight_command_binding
    test_mavlink_flight_command_binding.c
    ../../firmware/system/mavlink_flight_command_binding.c
    ../../firmware/system/failsafe_action_binding.c
    ../../firmware/system/actuator_output.c
    ../../firmware/system/altitude_mode_runtime.c
    ../../firmware/flight_modes/flight_modes.c
    ../../firmware/failsafe/failsafe.c
    ../../firmware/mission/mission.c
    ../../firmware/control/altitude_hold/altitude_hold.c
    ../../firmware/control/altitude_setpoint/altitude_setpoint.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_mavlink_application_dispatcher
    test_mavlink_application_dispatcher.c
    ../../firmware/communication/mavlink/mavlink_application_dispatcher.c
)
vp_add_host_test(test_mavlink_service_runtime
    test_mavlink_service_runtime.c
    ../../firmware/communication/mavlink/mavlink_service_runtime.c
    ../../firmware/communication/mavlink/mavlink_failsafe_status.c
    ../../firmware/communication/mavlink/mavlink.c
    ../../firmware/communication/mavlink/mavlink_signing.c
    ../../firmware/communication/mavlink/mavlink_identity.c
    ../../firmware/communication/mavlink/mavlink_tx_queue.c
    ../../firmware/communication/mavlink/mavlink_application_dispatcher.c
    ../../firmware/scheduler/scheduler.c
)
vp_add_host_test(test_acceleration_to_attitude_binding
    test_acceleration_to_attitude_binding.c
    ../../firmware/system/acceleration_to_attitude_binding.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_autonomous_control_binding
    test_autonomous_control_binding.c
    ../../firmware/system/autonomous_control_binding.c
    ../../firmware/system/acceleration_to_attitude_binding.c
    ../../firmware/control/attitude_controller/attitude_controller.c
    ../../firmware/control/rate_controller/rate_controller.c
    ../../firmware/control/motor_mixer/motor_mixer.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_flight_control_dispatch_binding
    test_flight_control_dispatch_binding.c
    ../../firmware/system/flight_control_dispatch_binding.c
    ../../firmware/system/flight_control_cycle_binding.c
    ../../firmware/system/flight_control_runtime_binding.c
    ../../firmware/system/autonomous_setpoint_binding.c
    ../../firmware/system/altitude_mode_runtime.c
    ../../firmware/control/altitude_hold/altitude_hold.c
    ../../firmware/control/altitude_setpoint/altitude_setpoint.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/flight_modes/flight_modes.c
    ../../firmware/system/actuator_output.c
    ../../firmware/system/stabilized_control_binding.c
    ../../firmware/system/autonomous_control_binding.c
    ../../firmware/system/acceleration_to_attitude_binding.c
    ../../firmware/control/manual_control/manual_control.c
    ../../firmware/control/velocity_controller/velocity_controller.c
    ../../firmware/control/attitude_controller/attitude_controller.c
    ../../firmware/control/rate_controller/rate_controller.c
    ../../firmware/control/motor_mixer/motor_mixer.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_autonomous_setpoint_binding
    test_autonomous_setpoint_binding.c
    ../../firmware/system/autonomous_setpoint_binding.c
    ../../firmware/system/altitude_mode_runtime.c
    ../../firmware/control/altitude_hold/altitude_hold.c
    ../../firmware/control/altitude_setpoint/altitude_setpoint.c
    ../../firmware/control/altitude_controller/altitude_controller.c
    ../../firmware/flight_modes/flight_modes.c
    ../../firmware/control/velocity_controller/velocity_controller.c
    ../../firmware/control/pid/pid.c
    ../../firmware/math/math_utils.c
)
vp_add_host_test(test_scheduler_diagnostics_binding
    test_scheduler_diagnostics_binding.c
    ../../firmware/system/scheduler_diagnostics_binding.c
    ../../firmware/scheduler/scheduler.c
)


