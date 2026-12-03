# POS_HOLD control binding

`vp_position_hold_binding_step` consumes a ready armed POS_HOLD mode status and caller-validated local-NED position, velocity, and navigation state. On its first valid armed tick, it captures the current position as the hold target, then runs the configured position and velocity controllers to produce bounded NED velocity and acceleration setpoints. Controller state is staged and committed only when both steps succeed.

Disarmed calls clear the target and reset controller history. The first valid armed call after arming captures a new reference. Leaving POS_HOLD also clears the reference. Invalid/stale navigation or state flags, an unready mode, or a rejected timestep returns without a valid acceleration target; the caller must connect this outcome to mode exit/failsafe handling.

This binding does not poll or freshness-check sensors, estimate state, supply a home datum, convert acceleration to attitude/thrust, command motors, or update the flight-mode manager. The application must provide matching local-NED state, current mode status, and validated controller configuration. It is not yet composed with ALT_HOLD or the full application runtime. Registered regression source is not compiled or run because the host toolchain is unavailable.
