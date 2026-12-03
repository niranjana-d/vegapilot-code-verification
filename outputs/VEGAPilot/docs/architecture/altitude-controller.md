# Altitude controller scope

The altitude controller is a portable two-loop cascade:

```text
altitude target and estimate (m, same vertical reference)
                      ↓
altitude PID
                      ↓
bounded vertical-speed setpoint (m/s, positive up)
                      ↓
vertical-speed PID
                      ↓
bounded desired vertical acceleration (m/s², positive up)
                      ↓
future vehicle-specific thrust mapping
```

The gains, integration/derivative settings, integrator bounds, maximum vertical speed, and maximum vertical acceleration come from caller configuration. The controller has no hardware assumptions and does not estimate altitude, capture a mode-entry setpoint, map stick input, select/exit flight modes, convert acceleration to thrust, or command actuators.

Each step requires caller-provided `altitude_valid` and `vertical_state_valid` flags from validated estimator/health sources. If either is false, the controller returns `VP_RESULT_NOT_READY`, outputs zero setpoints, and leaves controller state unchanged. The centralized mode manager remains responsible for blocking ALT_HOLD entry or selecting a safe exit. The existing mode policy already requires both altitude and vertical-state readiness for ALT_HOLD.

Signals use positive-up SI convention. Desired and measured altitude must share the same reference. For NED estimator state, negate the Down position and velocity before calling the controller; the output is also positive-up acceleration. Do not treat GNSS altitude as barometric altitude or provide an unverified source. A downstream verified thrust mapping must account for vehicle attitude and gravity and feed achieved vertical-speed/acceleration back through the tracking API to prevent outer-loop windup.

Unit-test source covers cascade direction, configured bounds, invalid/stale health gating, disabled state, and tracking-feedback argument handling. These tests have not been executed in an available host build environment. This module is a control primitive only; it does not make ALT_HOLD ready or make the aircraft flight capable.
