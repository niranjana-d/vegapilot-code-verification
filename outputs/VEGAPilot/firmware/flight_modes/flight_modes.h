#ifndef VEGAPILOT_FLIGHT_MODES_H
#define VEGAPILOT_FLIGHT_MODES_H

#include "../common/types.h"

typedef enum {
    VP_VEHICLE_DISARMED = 0,
    VP_VEHICLE_ARMED
} vp_vehicle_safety_state_t;

typedef enum {
    VP_FLIGHT_MODE_STABILIZE = 0,
    VP_FLIGHT_MODE_ALT_HOLD,
    VP_FLIGHT_MODE_POS_HOLD,
    VP_FLIGHT_MODE_AUTO_MISSION,
    VP_FLIGHT_MODE_RTL,
    VP_FLIGHT_MODE_LAND,
    VP_FLIGHT_MODE_COUNT
} vp_flight_mode_t;

enum {
    VP_PREARM_FAIL_IMU = 1U << 0,
    VP_PREARM_FAIL_ESTIMATOR_INIT = 1U << 1,
    VP_PREARM_FAIL_ATTITUDE = 1U << 2,
    VP_PREARM_FAIL_RECEIVER = 1U << 3,
    VP_PREARM_FAIL_RECEIVER_STALE = 1U << 4,
    VP_PREARM_FAIL_BATTERY = 1U << 5,
    VP_PREARM_FAIL_ACTUATOR = 1U << 6,
    VP_PREARM_FAIL_ESC = 1U << 7,
    VP_PREARM_FAIL_PARAMETERS = 1U << 8,
    VP_PREARM_FAIL_CRITICAL_FAILSAFE = 1U << 9,
    VP_PREARM_FAIL_TIMING = 1U << 10,
    VP_MODE_FAIL_ATTITUDE = 1U << 11,
    VP_MODE_FAIL_CONTROL_INPUT = 1U << 12,
    VP_MODE_FAIL_CONTROLLERS = 1U << 13,
    VP_MODE_FAIL_ACTUATOR = 1U << 14,
    VP_MODE_FAIL_ALTITUDE = 1U << 15,
    VP_MODE_FAIL_VERTICAL_STATE = 1U << 16,
    VP_MODE_FAIL_NAVIGATION = 1U << 17,
    VP_MODE_FAIL_EKF_POSITION = 1U << 18,
    VP_MODE_FAIL_ESTIMATOR = 1U << 19,
    VP_MODE_FAIL_HOME = 1U << 20,
    VP_MODE_FAIL_MISSION = 1U << 21,
    VP_MODE_FAIL_MISSION_EXECUTOR = 1U << 22,
    VP_MODE_FAIL_RTL_GUIDANCE = 1U << 23,
    VP_MODE_FAIL_LAND_GUIDANCE = 1U << 24,
    VP_MODE_FAIL_TIMING = 1U << 25
};

/* All flags are supplied by validated health/state/mission subsystems. */
typedef struct {
    bool imu_healthy;
    bool estimator_initialized;
    bool estimator_valid;
    bool attitude_valid;
    bool receiver_valid;
    bool receiver_fresh;
    bool control_input_valid;
    bool battery_valid;
    bool altitude_valid;
    bool vertical_state_valid;
    bool navigation_valid;
    bool ekf_position_valid;
    bool home_valid;
    bool mission_committed;
    bool mission_executor_ready;
    bool rtl_guidance_ready;
    bool land_guidance_ready;
    bool controllers_healthy;
    bool actuator_healthy;
    bool esc_ready;
    bool parameters_valid;
    bool critical_failsafe_active;
    bool timing_healthy;
} vp_flight_readiness_t;

typedef struct {
    vp_vehicle_safety_state_t safety_state;
    vp_flight_mode_t flight_mode;
} vp_flight_modes_t;

typedef struct {
    vp_flight_mode_t previous_mode;
    vp_flight_mode_t requested_mode;
    vp_flight_mode_t current_mode;
    bool mode_changed;
    bool capture_altitude_on_entry;
    bool capture_position_on_entry;
    bool initialize_position_controller;
    bool initialize_velocity_controller;
    uint32_t not_ready_reasons;
} vp_flight_mode_transition_t;

typedef struct {
    vp_vehicle_safety_state_t safety_state;
    vp_flight_mode_t flight_mode;
    bool armable;
    bool mode_ready;
    bool mode_exit_required;
    bool manual_inputs_allowed;
    uint32_t not_ready_reasons;
} vp_flight_mode_status_t;

vp_result_t vp_flight_modes_initialize(vp_flight_modes_t *out_modes);
vp_result_t vp_flight_modes_select(
    vp_flight_modes_t *modes,
    vp_flight_mode_t requested_mode,
    const vp_flight_readiness_t *readiness,
    vp_flight_mode_transition_t *out_transition);
vp_result_t vp_flight_modes_arm(
    vp_flight_modes_t *modes,
    const vp_flight_readiness_t *readiness,
    uint32_t *out_failure_reasons);
vp_result_t vp_flight_modes_disarm(vp_flight_modes_t *modes);
vp_result_t vp_flight_modes_get_status(
    const vp_flight_modes_t *modes,
    const vp_flight_readiness_t *readiness,
    vp_flight_mode_status_t *out_status);

#endif /* VEGAPILOT_FLIGHT_MODES_H */
