idf_component_register(
    SRCS "../../firmware/system/mission_control_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/mission"
                 "../../firmware/navigation"
                 "../../firmware/control/position_controller"
                 "../../firmware/control/velocity_controller"
                 "../../firmware/control/pid"
                 "../../firmware/math"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_mission vegapilot_velocity_controller
)
