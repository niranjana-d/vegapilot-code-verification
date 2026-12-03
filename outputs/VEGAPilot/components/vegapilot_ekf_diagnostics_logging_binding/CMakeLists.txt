idf_component_register(
    SRCS "../../firmware/system/ekf_diagnostics_logging_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/estimation/state_estimator"
                 "../../firmware/logging"
                 "../../firmware/common"
    REQUIRES vegapilot_state_estimator vegapilot_logging
)
