idf_component_register(
    SRCS "../../firmware/system/scheduler_diagnostics_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/scheduler"
                 "../../firmware/logging"
                 "../../firmware/failsafe"
                 "../../firmware/flight_modes"
                 "../../firmware/common"
    REQUIRES vegapilot_scheduler vegapilot_logging vegapilot_failsafe
             vegapilot_flight_modes
)
