# ALT_HOLD vertical-command setpoint mapping

`firmware/control/altitude_setpoint` maps a calibrated normalized vertical command in `[-1, +1]` to a bounded change in the absolute altitude target. Positive command means climb. A configured deadband holds the target; outside the deadband, command magnitude scales linearly to the configured climb/descent rate. The target is clamped to configured minimum/maximum altitude, and update intervals above the configured maximum are rejected to avoid large jumps after a delayed control cycle.

The component accepts only a normalized command. Receiver protocol decoding, channel assignment, center calibration, polarity, range checks, frame freshness, and failsafe status remain upstream. Limits and altitude reference must be supplied from reviewed vehicle configuration; this module defines no hardware values or default flight limits.

The ALT_HOLD mode adapter applies target updates only while armed in ALT_HOLD and keeps the mapped target synchronized with the controller reference. This still emits only a vertical-acceleration request and does not provide thrust conversion or actuator output.
