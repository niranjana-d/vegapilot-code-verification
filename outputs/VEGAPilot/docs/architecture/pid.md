# PID primitive

Phase 9 adds one portable scalar PID primitive. Each instance receives gains, output and integrator bounds, derivative-filter time constant, anti-windup gain, and allowed timestep range through configuration; no vehicle gains or loop rates are embedded in the algorithm. Derivative is taken on measurement to avoid a setpoint kick and is low-pass filtered. Output clipping, conditional integration, integrator clamping, and back-calculation are applied in a bounded update.

Controllers start disabled. The caller enables them explicitly, resets them on disarm/mode transitions as required, and may hold the last output without integrating. `vp_pid_track_output` supports bumpless transfer by setting the integrator to the requested achievable output within configured limits. `vp_pid_apply_tracking_feedback` accepts downstream achieved output, applies tracking anti-windup, and records downstream limiting for the next output status. The control/mixer layers must define when and how to provide this feedback.

This is a scalar algorithm only. It does not select gains, set controller rates, provide a three-axis rate controller, define arming behavior, or connect to actuators. Numerical unit-test source is present but has not been built or run in the current environment.
