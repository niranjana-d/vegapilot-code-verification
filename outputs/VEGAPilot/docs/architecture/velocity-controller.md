# Velocity controller scope

The portable velocity controller closes three independent NED-axis velocity loops. It bounds the requested velocity by vector magnitude, runs one scalar PID per north/east/down axis, and bounds the resulting acceleration setpoint by vector magnitude. Acceleration is returned in m/s² in NED coordinates.

The caller supplies per-axis PID gains and time constants plus positive maximum velocity and acceleration magnitudes. Initialization replaces the PID output bounds with the configured acceleration bound. Magnitude limits preserve the direction of a vector rather than clipping each requested component independently. Outputs report velocity limiting, acceleration magnitude limiting, and axes whose acceleration was changed by the final limit.

The controller supports enable, hold, reset, and tracking feedback. The caller should feed back the acceleration actually achieved after downstream attitude and thrust limits so the PID tracking anti-windup can account for actuator and tilt constraints.

This module does not turn acceleration into roll/pitch or collective thrust. That conversion requires vehicle-specific thrust calibration, gravity/tilt conventions, and configured tilt limits, none of which are established by the project inputs. It also has no position loop, state-estimator connection, runtime scheduling, or hardware integration. This is a portable control primitive and is not evidence of flight readiness.
