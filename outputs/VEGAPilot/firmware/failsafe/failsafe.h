#ifndef VEGAPILOT_FAILSAFE_H
#define VEGAPILOT_FAILSAFE_H

#include "../flight_modes/flight_modes.h"

typedef enum {
    VP_FAILSAFE_BATTERY_UNKNOWN = 0,
    VP_FAILSAFE_BATTERY_VALID,
    VP_FAILSAFE_BATTERY_WARNING,
    VP_FAILSAFE_BATTERY_CRITICAL
} vp_failsafe_battery_state_t;

typedef enum {
    VP_FAILSAFE_PRIORITY_NONE = 0,
    VP_FAILSAFE_PRIORITY_CRITICAL_CONTROL,
    VP_FAILSAFE_PRIORITY_ESTIMATOR,
    VP_FAILSAFE_PRIORITY_GNSS,
    VP_FAILSAFE_PRIORITY_BATTERY,
    VP_FAILSAFE_PRIORITY_COMMUNICATION,
    VP_FAILSAFE_PRIORITY_MISSION,
    VP_FAILSAFE_PRIORITY_NONCRITICAL
} vp_failsafe_priority_t;

typedef enum {
    VP_FAILSAFE_ACTION_CONTINUE = 0,
    VP_FAILSAFE_ACTION_REQUEST_MODE,
    VP_FAILSAFE_ACTION_ABORT_MISSION_AND_REQUEST_MODE,
    VP_FAILSAFE_ACTION_REPORT_WARNING,
    VP_FAILSAFE_ACTION_INHIBIT_ARM,
    VP_FAILSAFE_ACTION_DISARM_LANDED,
    VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE
} vp_failsafe_action_t;

enum {
    VP_FAILSAFE_REASON_CRITICAL_CONTROL = 1U << 0,
    VP_FAILSAFE_REASON_ESTIMATOR = 1U << 1,
    VP_FAILSAFE_REASON_GNSS = 1U << 2,
    VP_FAILSAFE_REASON_BATTERY_WARNING = 1U << 3,
    VP_FAILSAFE_REASON_BATTERY_CRITICAL = 1U << 4,
    VP_FAILSAFE_REASON_BATTERY_INVALID = 1U << 5,
    VP_FAILSAFE_REASON_COMMUNICATION = 1U << 6,
    VP_FAILSAFE_REASON_RECEIVER = 1U << 7,
    VP_FAILSAFE_REASON_MISSION_ABORT = 1U << 8,
    VP_FAILSAFE_REASON_NONCRITICAL = 1U << 9,
    VP_FAILSAFE_REASON_MODE_NOT_READY = 1U << 10,
    VP_FAILSAFE_REASON_EMERGENCY_LANDING = 1U << 11
};

typedef struct {
    /* Caller-selected timeout and admissible bounds; no default is assumed. */
    uint64_t communication_timeout_min_us;
    uint64_t communication_timeout_us;
    uint64_t communication_timeout_max_us;
    bool continue_auto_mission_until_timeout;
} vp_failsafe_config_t;

typedef struct {
    vp_flight_mode_status_t flight;
    bool critical_control_failure;
    /* Explicit emergency-landing request from a validated application source. */
    bool emergency_landing_requested;
    bool estimator_valid;
    bool attitude_valid;
    bool navigation_valid;
    bool position_valid;
    bool home_valid;
    bool gnss_valid;
    bool altitude_valid;
    bool vertical_state_valid;
    bool receiver_healthy; /* Aggregates frame validity/freshness/range/failsafe. */
    bool control_input_valid;
    bool controllers_healthy;
    bool actuator_healthy;
    bool rtl_guidance_ready;
    bool land_guidance_ready;
    vp_failsafe_battery_state_t battery_state;
    bool communication_heartbeat_valid;
    bool communication_age_valid;
    bool communication_loss_detected; /* From validated heartbeat monitoring. */
    uint64_t communication_age_us;
    bool mission_abort_requested;
    bool noncritical_fault;
    bool landing_confirmation_valid;
    bool landing_confirmed;
} vp_failsafe_input_t;

typedef struct {
    vp_failsafe_action_t action;
    vp_failsafe_priority_t priority;
    uint32_t active_reasons;
    uint32_t selected_reason;
    vp_flight_mode_t target_mode;
    bool has_target_mode;
    bool mission_abort_required;
    bool disarm_required;
    bool block_mode_commands;
    bool critical_latched;
} vp_failsafe_decision_t;

typedef struct {
    bool disarmed;
    bool sensors_healthy;
    bool estimator_healthy;
    bool control_authority_healthy;
    bool safety_conditions_valid;
    bool no_critical_source_active;
} vp_failsafe_recovery_t;

typedef struct {
    vp_failsafe_config_t config;
    bool critical_latched;
    vp_failsafe_decision_t latched_decision;
} vp_failsafe_t;

vp_result_t vp_failsafe_initialize(const vp_failsafe_config_t *config,
                                   vp_failsafe_t *out_failsafe);
vp_result_t vp_failsafe_evaluate(vp_failsafe_t *failsafe,
                                 const vp_failsafe_input_t *input,
                                 vp_failsafe_decision_t *out_decision);
vp_result_t vp_failsafe_clear_critical(
    vp_failsafe_t *failsafe,
    const vp_failsafe_recovery_t *recovery);

#endif /* VEGAPILOT_FAILSAFE_H */
