# Deterministic host simulation

Build and run from the repository root with a host C toolchain:

```powershell
cmake -S tests/simulation -B build/simulation
cmake --build build/simulation
.
build\simulation\vegapilot_simulation.exe
```

The scenario uses a fixed 10 ms step, transactionally uploads five sequential waypoints spanning 4 m to 20 m north, and supplies zero-noise mock IMU, GNSS, barometer, receiver, battery, telemetry, and actuator data. It selects each committed mission waypoint as the live controller target, applies the configured horizontal/vertical/speed acceptance gates, and fails unless the mission reports all five waypoints complete. It executes navigation and mission policy, the position → velocity → acceleration controllers, an acceleration-to-pitch/collective bridge, attitude and rate control, motor mixing, actuator-bound checks, and a deterministic rigid-body plant.

Each simulation tick predicts the EKF with the mock body-FRD IMU sample, then applies exact-current-epoch local-NED position/velocity updates from mock GNSS and a positive-down altitude update from the mock barometer. The EKF output drives mission acceptance and the position/velocity controllers. The final gate requires healthy EKF state, zero rejected mock aiding/prediction samples, and bounded position/velocity difference from the synthetic plant. This validates deterministic nominal estimator/control plumbing only: aiding is noise-free with simulation-selected variances, and the scenario does not validate realistic noise, sensor dropouts, delayed replay, calibration, or estimator convergence under flight conditions. The acceleration-to-attitude mapping, motor geometry/contributions, thrust model, rotational inertia, and sensor qualities are simulation-only values. They are not vehicle configuration, verified hardware behavior, or flight evidence. The model does not model environment, actuator/sensor faults, or propeller aerodynamics; those remain separate fault-injection and hardware phases.
