idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES vegapilot_esp32_platform vegapilot_esp32_nvs_store
             vegapilot_device_drivers
             vegapilot_sensor_health vegapilot_math
             vegapilot_sensor_calibration
             vegapilot_imu_calibration_binding
             vegapilot_compass_yaw_ekf_binding
             vegapilot_receiver_health
             vegapilot_sbus_receiver
             vegapilot_ubx_gnss
             vegapilot_ubx_gnss_health_binding
             vegapilot_state_estimator vegapilot_pid
             vegapilot_rate_controller vegapilot_attitude_controller
             vegapilot_velocity_controller vegapilot_position_controller
             vegapilot_motor_mixer vegapilot_flight_modes vegapilot_failsafe
             vegapilot_navigation vegapilot_mission vegapilot_mavlink
             vegapilot_parameters vegapilot_logging vegapilot_scheduler
             vegapilot_parameter_readiness_binding
             vegapilot_startup
             vegapilot_battery_health
             vegapilot_flight_stability
             vegapilot_manual_control
             vegapilot_mavlink_parameter_protocol
             vegapilot_mission_control_binding
             vegapilot_stabilized_control_binding
             vegapilot_position_hold_binding
             vegapilot_gnss_telemetry_binding
             vegapilot_mavlink_telemetry_freshness
             vegapilot_ekf_attitude_telemetry_binding
             vegapilot_ekf_position_telemetry_binding
             vegapilot_battery_telemetry_binding
             vegapilot_mission_progress_outbox
             vegapilot_mavlink_flight_command_binding
             vegapilot_mavlink_flight_status_binding
             vegapilot_mavlink_failsafe_status
             vegapilot_mavlink_failsafe_status_binding
             vegapilot_failsafe_logging_binding
             vegapilot_mission_recommendation_binding
             vegapilot_mission_recommendation_runtime
             vegapilot_mavlink_application_dispatcher
             vegapilot_mavlink_service_runtime
             vegapilot_acceleration_to_attitude_binding
             vegapilot_autonomous_control_binding
             vegapilot_flight_control_dispatch_binding
             vegapilot_flight_control_cycle_binding
             vegapilot_autonomous_setpoint_binding
             vegapilot_flight_control_runtime_binding
             vegapilot_flight_control_safety_runtime_binding
             vegapilot_scheduler_diagnostics_binding
             vegapilot_battery_health_binding
             vegapilot_altitude_controller
             vegapilot_altitude_hold
             vegapilot_altitude_setpoint
             vegapilot_altitude_mode_runtime
             vegapilot_receiver_health_binding
             vegapilot_failsafe_action_binding
             vegapilot_safety_cycle
             vegapilot_actuator_output
)
