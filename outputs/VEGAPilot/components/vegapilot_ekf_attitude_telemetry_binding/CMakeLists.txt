idf_component_register(
    SRCS "../../firmware/system/ekf_attitude_telemetry_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/estimation/state_estimator"
                 "../../firmware/communication/mavlink"
                 "../../firmware/math"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_state_estimator vegapilot_mavlink vegapilot_math
             vegapilot_flight_modes
)
