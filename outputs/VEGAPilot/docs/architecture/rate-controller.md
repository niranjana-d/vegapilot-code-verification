# Body-rate controller

Phase 10 composes three independent Phase 9 PID instances in body FRD order: roll about +X, pitch about +Y, and yaw about +Z. Desired and measured rates are radians per second. Each axis has its own supplied PID configuration, so gains, timing bounds, integrator limits, and output limits remain external configuration values.

The output is a three-axis control-effort vector whose meaning and scale must be agreed with a later mixer/configuration. This controller does not assume torque units, motor order, frame geometry, rate-loop frequency, actuator protocol, or tuned gains. It provides per-axis output/downstream limiting flags, atomic updates across all three axes, hold/reset/enable controls, bumpless output tracking, and mixer-achieved effort feedback.

The module is not wired into a scheduler, attitude controller, mixer, or actuator. It is not flight-tested; host test source exists, but the current environment lacks the compiler/build tools needed to run it.
