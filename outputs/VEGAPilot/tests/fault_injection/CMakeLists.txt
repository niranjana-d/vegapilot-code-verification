cmake_minimum_required(VERSION 3.16)
project(vegapilot_fault_injection C)

add_executable(vegapilot_fault_injection
    fault_main.c
    ../../firmware/health/sensor_health.c
    ../../firmware/navigation/navigation.c
    ../../firmware/estimation/state_estimator/ekf.c
    ../../firmware/math/math_utils.c
    ../../firmware/flight_modes/flight_modes.c
    ../../firmware/failsafe/failsafe.c
    ../../firmware/scheduler/scheduler.c
    ../../firmware/communication/mavlink/mavlink.c
    ../../firmware/communication/mavlink/mavlink_signing.c
    ../../firmware/mission/mission.c
    ../../firmware/parameters/parameters.c
    ../../firmware/system/actuator_output.c
)
target_include_directories(vegapilot_fault_injection PRIVATE
    ../../firmware/common
    ../../firmware/interfaces
    ../../firmware/health
    ../../firmware/navigation
    ../../firmware/estimation/state_estimator
    ../../firmware/math
    ../../firmware/flight_modes
    ../../firmware/failsafe
    ../../firmware/scheduler
    ../../firmware/communication/mavlink
    ../../firmware/mission
    ../../firmware/parameters
    ../../firmware/system
)
set_target_properties(vegapilot_fault_injection PROPERTIES
    C_STANDARD 99
    C_STANDARD_REQUIRED YES
)
if(NOT MSVC)
    target_link_libraries(vegapilot_fault_injection m)
endif()
