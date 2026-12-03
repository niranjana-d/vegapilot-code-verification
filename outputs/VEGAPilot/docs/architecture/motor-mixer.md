# Motor mixer scope

The portable four-motor mixer accepts normalized collective thrust and roll/pitch/yaw control effort. Its configuration supplies the actuator index, motor position, rotation direction, and three per-motor control contribution factors. The mixer does not infer coefficients from position or rotation direction; configuration is explicit so the final motor order and signs are not guessed.

Configuration validates actuator-index uniqueness, finite positions and coefficients, recognized rotation values, and a normalized output range within [0, 1]. A mixing step centers common-mode control contribution, uniformly scales the differential motor demands when their span exceeds the configured output range, and shifts collective thrust only as far as needed to keep all commands in range. The result reports collective limiting, control-authority scale, estimated achieved control effort, and motors at a configured limit.

The caller provides the armed state from the authoritative safety state machine. When disarmed, the mixer returns a disabled actuator command with zero demands. When armed, it only constructs an `vp_actuator_command_t`; it does not call an actuator driver or arm hardware. The actuator/ESC driver remains responsible for verified signal conversion and safe physical output behavior.

No vehicle geometry or M1/M2/M3/M4 rotation pattern is supplied here. The contribution matrix and motor positions require physical verification. Runtime checks do not establish controllability, failure tolerance, thrust calibration, or safe flight behavior. This module is a mixing primitive, not a complete actuator path.
