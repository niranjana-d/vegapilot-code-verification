# Startup integration contract

Phase 23 adds a portable, callback-bound startup sequencer in `firmware/system/startup`. It makes the required order explicit:

1. Platform and configuration initialization.
2. Driver and sensor initialization.
3. Actuator initialization, which must leave physical outputs safe.
4. An explicit actuator-safe command.
5. Scheduler configuration without releasing tasks.
6. Estimator initialization and a health/readiness check.
7. A second actuator-safe command, then scheduler start.
8. Report `READY_DISARMED` only after all preceding steps succeed.

Any failed step blocks readiness. The health callback returns failure-reason bits for reporting. After actuator initialization is attempted, failure handling attempts to force safe output and separately records whether that safety action failed. Before that point, platform and driver callbacks must preserve the hardware's reset-safe output state. A healthy startup still remains disarmed; the flight-mode arming API and its complete live readiness snapshot remain authoritative.

The sequencer has no hardware assumptions and performs no allocation. Platform/application code supplies callbacks, including real driver, sensor, actuator, scheduler, estimator, and health implementations. Scheduler initialization must only configure tasks; tasks are not released until the final start callback. Callbacks must be bounded and preserve the verified safe output state.

This phase does not bind callbacks in `app_main`: the repository still has no verified physical sensor bus configuration, actuator output backend, battery/receiver implementation, scheduler executor, or persistence backend. A separate portable ALT_HOLD mode adapter now demonstrates how validated mode transitions can drive reference capture and cascade lifecycle, but the executable remains a timestamp scaffold and that adapter is not bound to a live flight-control path. The startup contract is therefore integration scaffolding, not a ready-to-fly sequence.
