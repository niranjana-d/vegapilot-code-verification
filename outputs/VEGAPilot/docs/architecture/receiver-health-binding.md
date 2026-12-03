# Receiver-health policy binding

`firmware/system/receiver_health_binding` copies receiver validity, freshness, combined health, and control-input readiness from one `vp_receiver_health_snapshot_t` into the existing arming/mode-readiness and failsafe input structures. Its policy-cycle helper carries an existing or newly set critical failsafe latch into arming readiness, derives mode status, and evaluates the failsafe decision from the same values. It stages readiness, failsafe inputs, decision, and failsafe latch state locally, and commits them only when each policy call succeeds. An upstream `critical_failsafe_active` input is preserved.

The snapshot binding changes only receiver-related fields. Neither helper reads a receiver, obtains a snapshot, executes a failsafe decision, disarms, or commands actuators. The application supplies the other health inputs and owns action execution. `app_main` does not call this binding.
