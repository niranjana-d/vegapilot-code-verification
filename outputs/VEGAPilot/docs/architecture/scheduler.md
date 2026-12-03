# Scheduler and timing policy

The portable scheduler module holds explicit task timing metadata, advances absolute periodic releases, and classifies completion-time deadline overruns. It has no ESP-IDF, FreeRTOS, or VEGA SDK dependency. Platform code supplies monotonic microsecond timestamps and owns task creation, wakeups, and priority mapping.

## Configuration

Each registered task must provide a unique ID, nonzero period and relative deadline, explicit priority rank, and criticality. The integration layer supplies the task list and the overrun observation window and thresholds. The brief's EKF/control/navigation/telemetry rates are starting targets only; this module installs no default task list or rate and makes no claim that those rates are achievable on ESP32 or ARIES.

The fixed task registry holds up to 16 task definitions. Each task keeps at most eight overrun timestamps. There is no dynamic allocation. A platform backend should use absolute periodic releases to avoid execution-time drift and ensure the clock is monotonic.

## Completion monitoring

The platform records release, start, and finish timestamps for each task. Response time is finish minus release; execution time is finish minus start. A completion overruns when its response time is strictly greater than the configured relative deadline. Timestamps must be ordered and nondecreasing for each task.

The configured sliding window classifies an overrun as isolated, repeated, or severe. A clean completion resets the consecutive-overrun count. Reports recommend health degradation for repeated or severe overruns, and a failsafe review for severe overruns. The monitor does not arm, disarm, change modes, or execute failsafe actions; one missed deadline therefore cannot disarm by itself. Integrators should forward timing reports to the bounded logging interface and connect health/failsafe policy deliberately.

`vp_scheduler_diagnostics_binding` connects these observations to the existing application contracts. Repeated overruns on flight-critical tasks mark timing readiness unhealthy; a severe flight-critical overrun latches critical-control failure for the central failsafe cycle. It queues compact timing records at warning/safety priority, but logging congestion does not block the task. Critical timing recovery requires a configured run of clean completions and explicit latch clearing while disarmed. Callers must apply the binding to fresh readiness and failsafe input snapshots each cycle so unrelated health state is preserved.

## Release arithmetic and backend status

`vp_scheduler_advance_release` advances from the previous absolute release to the first release strictly after the supplied current time, returning how many releases elapsed and were skipped. Callers decide whether to catch up or skip missed work; the helper does not execute tasks.

The portable policy, timing core, and diagnostics-to-readiness/failsafe/logging binding are implemented. An ESP-IDF FreeRTOS executor still needs explicit task callbacks, measured stack budgets, validated priority mapping, and target profiling before it can safely create flight tasks. ARIES integration remains blocked on verification of the official VEGA SDK/RTOS timing API. No scheduler is started by `main.c` in this phase.
