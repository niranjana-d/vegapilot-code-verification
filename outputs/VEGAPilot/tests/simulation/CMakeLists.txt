cmake_minimum_required(VERSION 3.16)
project(vegapilot_deterministic_simulation C)

add_executable(vegapilot_simulation
    sim_main.c
    ../../firmware/control/pid/pid.c
    ../../firmware/control/position_controller/position_controller.c
    ../../firmware/control/velocity_controller/velocity_controller.c
    ../../firmware/control/attitude_controller/attitude_controller.c
    ../../firmware/control/rate_controller/rate_controller.c
    ../../firmware/control/motor_mixer/motor_mixer.c
    ../../firmware/mission/mission.c
    ../../firmware/navigation/navigation.c
    ../../firmware/estimation/state_estimator/ekf.c
    ../../firmware/math/math_utils.c
)
target_include_directories(vegapilot_simulation PRIVATE
    ../../firmware/common
    ../../firmware/interfaces
    ../../firmware/math
    ../../firmware/control/pid
    ../../firmware/control/position_controller
    ../../firmware/control/velocity_controller
    ../../firmware/control/attitude_controller
    ../../firmware/control/rate_controller
    ../../firmware/control/motor_mixer
    ../../firmware/mission
    ../../firmware/navigation
    ../../firmware/estimation/state_estimator
)
set_target_properties(vegapilot_simulation PROPERTIES
    C_STANDARD 99
    C_STANDARD_REQUIRED YES
)
if(NOT MSVC)
    target_link_libraries(vegapilot_simulation m)
endif()
