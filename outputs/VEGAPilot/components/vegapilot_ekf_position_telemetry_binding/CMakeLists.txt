idf_component_register(
    SRCS "../../firmware/system/ekf_position_telemetry_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/estimation/state_estimator"
                 "../../firmware/navigation"
                 "../../firmware/communication/mavlink"
                 "../../firmware/flight_modes"
                 "../../firmware/math"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_state_estimator vegapilot_navigation
             vegapilot_mavlink vegapilot_flight_modes vegapilot_math
)
