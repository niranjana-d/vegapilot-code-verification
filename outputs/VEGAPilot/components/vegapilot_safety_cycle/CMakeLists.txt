idf_component_register(
    SRCS "../../firmware/system/safety_cycle.c"
         "../../firmware/system/mavlink_health_binding.c"
         "../../firmware/system/landing_confirmation_binding.c"
         "../../firmware/system/landing_runtime_binding.c"
         "../../firmware/system/rtl_landing_runtime_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/failsafe"
                 "../../firmware/flight_modes"
                 "../../firmware/health"
                 "../../firmware/interfaces"
                 "../../firmware/control/altitude_hold"
                 "../../firmware/control/altitude_setpoint"
                 "../../firmware/control/altitude_controller"
                 "../../firmware/control/pid"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_receiver_health_binding vegapilot_failsafe_action_binding
             vegapilot_battery_health_binding vegapilot_actuator_output
             vegapilot_gnss_health_binding
             vegapilot_motion_sensor_health_binding vegapilot_mission
             vegapilot_estimator_health_binding vegapilot_mavlink
             vegapilot_navigation
)
