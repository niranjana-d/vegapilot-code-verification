# Repository tree

```text
VEGAPilot/
├── README.md
├── CMakeLists.txt                 # ESP-IDF project entry
├── sdkconfig.defaults             # ESP32 target selection
├── main/                           # Startup orchestration only
├── components/vegapilot_altitude_controller/ # ESP-IDF registration for altitude control primitive
├── components/vegapilot_altitude_hold/ # ESP-IDF registration for ALT_HOLD reference coordinator
├── components/vegapilot_altitude_setpoint/ # ESP-IDF registration for command/setpoint mapping
├── components/vegapilot_altitude_mode_runtime/ # ESP-IDF registration for mode/control adapter
├── components/vegapilot_receiver_health/ # ESP-IDF registration for receiver health policy
├── components/vegapilot_receiver_health_binding/ # ESP-IDF registration for receiver policy binding
├── components/vegapilot_battery_health/ # ESP-IDF registration for battery sample validation
├── components/vegapilot_battery_health_binding/ # ESP-IDF registration for battery policy binding
├── components/vegapilot_gnss_health_binding/ # ESP-IDF registration for GNSS failsafe binding
├── components/vegapilot_motion_sensor_health_binding/ # ESP-IDF registration for IMU/barometer readiness binding
├── components/vegapilot_estimator_health_binding/ # ESP-IDF registration for EKF output policy binding
├── components/vegapilot_gnss_ekf_binding/ # ESP-IDF registration for GNSS observation conversion/fusion
├── components/vegapilot_compass_yaw_ekf_binding/ # ESP-IDF registration for health-qualified compass yaw fusion
├── components/vegapilot_barometer_ekf_binding/ # ESP-IDF registration for barometer vertical EKF aiding
├── components/vegapilot_zero_velocity_ekf_binding/ # ESP-IDF registration for health-qualified stationary aiding
├── components/vegapilot_ekf_diagnostics_logging_binding/ # ESP-IDF registration for EKF diagnostic events
├── components/vegapilot_failsafe_action_binding/ # ESP-IDF registration for failsafe action adapter
├── components/vegapilot_safety_cycle/ # ESP-IDF registration for portable safety cycle
├── components/vegapilot_actuator_output/ # ESP-IDF registration for safe-output owner
├── components/vegapilot_esp32_platform/ # ESP-IDF registration for ESP32 adapter
├── components/vegapilot_esp32_nvs_store/ # ESP-IDF NVS adapters for parameter/mission/calibration blobs
├── components/vegapilot_device_drivers/ # ESP-IDF registration for portable device cores
├── components/vegapilot_sensor_calibration/ # Versioned sensor/RC calibration and storage contracts
├── components/vegapilot_mission/ # Mission manager, guidance and portable snapshot codec
├── components/vegapilot_parameter_readiness_binding/ # Merge parameter validity into pre-arm readiness
├── components/vegapilot_imu_calibration_binding/ # Apply calibrated IMU profiles to samples
├── components/vegapilot_mavlink_flight_status_binding/ # Map flight/failsafe state to HEARTBEAT
├── components/vegapilot_mavlink_failsafe_status/ # Publish deduplicated failsafe STATUSTEXT
├── components/vegapilot_mavlink_failsafe_status_binding/ # Forward safety-cycle decisions to STATUSTEXT outbox
├── components/vegapilot_failsafe_logging_binding/ # Record changed safety-cycle decisions
├── components/vegapilot_mission_recommendation_binding/ # Route mission completion/abort into guarded mode selection
├── components/vegapilot_mission_recommendation_runtime/ # Retain and retry readiness-blocked terminal recommendations
├── firmware/
│   ├── common/                     # Portable types and shared utilities
│   ├── interfaces/                 # Platform-neutral sensor/receiver/battery/actuator contracts
│   ├── calibration/                # Validated sensor/receiver profiles, codecs and storage callbacks
│   ├── health/                     # Portable sensor, receiver and battery freshness/integrity tracking
│   │   ├── receiver_health.c        # Receiver frame validity/freshness/recovery
│   │   └── battery_health.c         # Battery sample validity/freshness/threshold hysteresis
│   ├── math/                        # Scalar, vector and quaternion utilities
│   ├── estimation/
│   │   └── state_estimator/         # Fixed-size portable EKF
│   │       ├── ekf_stationary_initializer.c # Bounded stationary-window EKF seed generation
│   │       ├── ekf_history.c             # Caller-buffered exact-epoch EKF checkpoints
│   │       ├── imu_stationarity_candidate.c # Bounded IMU-only stationarity candidate
│   ├── control/
│   │   ├── pid/                     # Portable scalar PID primitive
│   │   ├── altitude_controller/     # Altitude/vertical-speed cascade to vertical acceleration
│   │   ├── altitude_hold/            # Captured altitude reference and cascade lifecycle coordinator
│   │   ├── altitude_setpoint/        # Bounded climb/descent command to altitude target
│   │   ├── rate_controller/         # Roll/pitch/yaw body-rate loops
│   │   ├── attitude_controller/     # Quaternion attitude loop
│   │   ├── velocity_controller/    # NED velocity-to-acceleration loop
│   │   ├── position_controller/    # NED position-to-velocity loop
│   │   └── motor_mixer/             # Configured normalized thrust/torque mixer
│   ├── drivers/                     # Portable device protocol/math cores
│   │   ├── barometer/
│   │   └── imu/
│   ├── platform/
│   │   ├── hal/                    # Platform-neutral services
│   │   ├── esp32/                  # ESP-IDF adapters and test-drone drivers
│   │   │   ├── vp_nvs_store.c      # NVS blob callback adapters; no secure-key storage
│   │   └── aries_v3/               # Future verified VEGA backend
│   ├── estimation/                 # State estimator
│   ├── navigation/                 # Home lifecycle and geodetic-to-NED primitives
│   ├── control/                    # PID, cascaded controllers, motor mixer
│   ├── mission/                    # Transactional mission policy, guidance and snapshots
│   │   ├── mission_store.c         # Versioned CRC-protected mission snapshot codec
│   ├── communication/
│   │   └── mavlink/                 # Bounded protocol parser, dispatch, prioritized TX queue and status outboxes
│   │       ├── mavlink_service_runtime.c # Bounded protocol-service and status-outbox polling
│   │       ├── mavlink_failsafe_status.c # Failsafe STATUSTEXT outbox
│   │       ├── mavlink_signing.c # MAVLink 2 signing, signature verification and replay checks
│   │       ├── mavlink_signing_store.c # Secure checkpoint lifecycle callbacks
│   │       └── mavlink_signing_setup.c # Directly targeted, policy-authorized SETUP_SIGNING handler
│   ├── flight_modes/               # Central mode and arming readiness policy
│   ├── failsafe/                   # Centralized prioritized response policy
│   ├── system/                     # Portable startup sequence, altitude-mode adapter and policy bindings
│   │   ├── gnss_ekf_binding.c       # Datum/epoch-checked GNSS position/velocity EKF updates
│   │   ├── compass_yaw_ekf_binding.c # Health/epoch-checked caller-derived compass yaw aiding
│   │   ├── compass_heading.c          # Configured magnetic calibration and tilt-compensated NED heading
│   │   ├── imu_calibration_binding.c  # Apply validated accel/gyro profiles to timestamped samples
│   │   ├── mavlink_flight_status_binding.c # Map current flight/failsafe state to HEARTBEAT
│   │   ├── mavlink_failsafe_status_binding.c # Forward safety-cycle decision to GCS status outbox
│   │   ├── failsafe_logging_binding.c # Record changed safety-cycle decisions
│   │   ├── mission_recommendation_binding.c # Apply readiness-checked mission RTL/LAND recommendation
│   │   ├── mission_recommendation_runtime.c # Retain/retry terminal mission recommendation
│   │   ├── parameter_readiness_binding.c # Feed registry/storage validity into pre-arm readiness
│   │   ├── barometer_ekf_binding.c  # Health/datum/epoch-checked barometer EKF aiding
│   │   ├── zero_velocity_ekf_binding.c # Health/epoch-checked stationary EKF aiding
│   │   ├── ekf_diagnostics_logging_binding.c # Queue EKF rejection-count diagnostics
│   │   ├── receiver_health_binding.c # Map receiver snapshot into readiness and failsafe policy inputs
│   │   ├── battery_health_binding.c # Map battery snapshot into readiness and failsafe policy inputs
│   │   ├── failsafe_action_binding.c # Apply mode requests and fulfill mission abort events
│   │   ├── safety_cycle.c          # Join health, failsafe mode action and safe-output fulfillment
│   │   ├── actuator_output.c       # Armed-state gate and safe-output/fault owner
│   ├── parameters/                 # Typed validation and versioned persistence snapshot
│   ├── logging/                    # Bounded logging interface
│   └── scheduler/                  # Portable task timing and deadline policy
├── tests/
│   ├── unit/                       # Native host unit-test harness
│   ├── simulation/                 # Fixed-step host mission/control simulation
│   └── fault_injection/            # Deterministic policy-boundary fault runner
└── docs/
    ├── architecture/                # Architecture, modules and dependency rules
    │   ├── altitude-controller.md   # Vertical cascade scope and health contract
    │   ├── altitude-hold.md          # ALT_HOLD reference lifecycle and integration boundary
    │   ├── altitude-setpoint.md      # Normalized vertical command mapping contract
    │   ├── altitude-mode-runtime.md  # Mode and ALT_HOLD control adapter boundary
    │   ├── receiver-health.md         # Receiver frame validation/freshness policy
    │   ├── receiver-health-binding.md # Receiver snapshot to policy-input mapping
    │   ├── battery-health.md          # Battery sample validation, thresholds and policy mapping
    │   ├── failsafe-action-binding.md # Failsafe decision to mode/action event boundary
    │   ├── safety-cycle.md           # Portable receiver-to-failsafe policy cycle
    │   ├── actuator-output.md        # Application-level actuator write/safe-output owner
    │   └── aries-v3-toolchain.md     # Official toolchain verification and integration gate
    ├── interfaces/                   # Portable interface contracts
    ├── testing/                      # Test plans, evidence and bench records
    │   ├── esp32-bench-test.md        # ESP32 bench procedure and results template
    │   ├── bench-results-template.md  # ESP32 per-session observations and evidence
    │   ├── aries-v3-validation.md     # Gated ARIES V3 board validation procedure
    │   ├── aries-v3-results-template.md # ARIES V3 per-session results record
    │   └── readiness-audit.md        # Requirement traceability and readiness gaps
    └── hardware/                     # Verified hardware and open items
```

The tree is established incrementally: only directories and modules needed by the current milestone are added. Empty future subsystems are not represented as completed implementations.
